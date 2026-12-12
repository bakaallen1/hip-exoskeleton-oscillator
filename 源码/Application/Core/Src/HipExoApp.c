/**
  ******************************************************************************
  * @file           : HipExoApp.c
  * @brief          : 髋关节外骨骼应用层控制与外围协调。
  ******************************************************************************
  */

#include "HipExoApp.h"

#include "APP_VOICE.h"
#include "Device_FDCAN.h"
#include "HipExo_BoardTest.h"
#include "Sys.h"
#include "main.h"

#include <math.h>
#include <string.h>

#define HIP_EXO_MOTOR_POWER_NORMAL 1U
#define HIP_EXO_MOTOR_POWER_SLEEP  0U
#define HIP_EXO_ASSIST_DISABLED    0U
#define HIP_EXO_ASSIST_ENABLED     1U
#define HIP_EXO_POWER_EVENT_NONE   0U
#define HIP_EXO_POWER_EVENT_LEFT   1U
#define HIP_EXO_POWER_EVENT_RIGHT  2U
#define HIP_EXO_IMU_AXIS_NUM        3U

__attribute__((used)) static const char s_build_mark[] = "Lcc_made";

static PaperOscillatorController s_aosc_controller;
static DtManager s_aosc_dt_manager;
static HipExoControl_Handle s_hipexo_controller;
static HipExoStartStop_Handle s_start_stop;
static HipExoAssistUi_Handle s_assist_ui;
static uint8_t s_aosc_initialized = 0U;
static uint8_t s_hipexo_initialized = 0U;
static uint8_t s_start_stop_initialized = 0U;
static uint32_t s_start_stop_seen_start_count = 0U;
static uint32_t s_start_stop_seen_stop_count = 0U;
static uint32_t s_release_seen = 0U;
static uint8_t s_aosc_motor_enabled = 0U;
static uint8_t s_aosc_zero_calibrated = 0U;
static uint8_t s_aosc_assist_requested = 0U;

static uint32_t s_aosc_last_enable_try_tick = 0U;
static uint32_t s_aosc_last_power_restore_try_tick = 0U;
static uint32_t s_aosc_last_key_event_tick = 0U;
static uint32_t s_aosc_key_event_count = 0U;
static uint32_t s_aosc_power_restore_error_count = 0U;

static uint8_t s_aosc_last_left_power = HIP_EXO_MOTOR_POWER_NORMAL;
static uint8_t s_aosc_last_right_power = HIP_EXO_MOTOR_POWER_NORMAL;
static uint8_t s_aosc_power_sample_valid = 0U;

/* 软件零点以弧度保存。H5 电驱反馈已经是输出端 rad/rad/s，直接保存即可。 */
static float s_aosc_left_zero_rad = 0.0f;
static float s_aosc_right_zero_rad = 0.0f;
static float s_aosc_imu_roll_zero_deg = 0.0f;
static float s_aosc_imu_pitch_zero_deg = 0.0f;
static float s_aosc_imu_yaw_zero_deg = 0.0f;
static float s_aosc_imu_gyro_zero_dps[HIP_EXO_IMU_AXIS_NUM] = {0.0f, 0.0f, 0.0f};
static uint8_t s_aosc_imu_zero_calibrated = 0U;

static float s_aosc_left_torque_nm = 0.0f;
static float s_aosc_right_torque_nm = 0.0f;
static float s_aosc_sent_left_torque_nm = 0.0f;
static float s_aosc_sent_right_torque_nm = 0.0f;
static float s_aosc_sent_left_human_torque_nm = 0.0f;
static float s_aosc_sent_right_human_torque_nm = 0.0f;
static float s_aosc_left_candidate_human_nm = 0.0f;
static float s_aosc_right_candidate_human_nm = 0.0f;
static float s_aosc_left_sent_torque_prev_nm = 0.0f;
static float s_aosc_right_sent_torque_prev_nm = 0.0f;
static int32_t s_aosc_left_mit_result = 0;
static int32_t s_aosc_right_mit_result = 0;

static void HipExo_AoscFillControlInput(HipExoControl_Input *input,
                                        const AoscMotorData *left_data,
                                        const AoscMotorData *right_data);

/* 返回当前是否选择主用耦合自适应振荡器。 */
static uint8_t HipExo_UseCoupledAosc(void)
{
    return (g_hip_exo_control_config.algorithm ==
            HIP_EXO_ALGO_COUPLED_ADAPTIVE) ? 1U : 0U;
}

/* 同时复位两套独立振荡器，启停状态由调用者单独管理。 */
static void HipExo_AoscResetAlgorithms(void)
{
    if (s_aosc_initialized != 0U)
    {
        AOSC_PaperOsc_Reset(&s_aosc_controller);
        DtManager_Init(&s_aosc_dt_manager,
                       1.0f / g_hip_exo_aosc_config.control_period_s);
    }

    if (s_hipexo_initialized != 0U)
    {
        HipExoControl_Reset(&s_hipexo_controller);
    }

}

/* 将数值限制在 [min_value, max_value] 内。 */
static float HipExo_AoscClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

/* 将目标 MIT 力矩限制为连续变化，避免绑缚间隙被突变力矩瞬间拉紧。 */
static float HipExo_AoscRateLimit(float target,
                                  float previous,
                                  float max_rate_nm_s,
                                  float dt_s)
{
    float max_step;

    if ((max_rate_nm_s <= 0.0f) || (dt_s <= 0.0f))
    {
        return target;
    }

    max_step = max_rate_nm_s * dt_s;
    return HipExo_AoscClamp(target,
                             previous - max_step,
                             previous + max_step);
}

/* 将 yaw 角度包裹到 [-180, 180) deg，避免穿过正负 180 度时出现假跳变。 */
static float HipExo_AoscWrapDeg(float angle_deg)
{
    while (angle_deg >= 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

/* 判断左右电驱的 power 是否都为 1。 */
static uint8_t HipExo_AoscMotorPowerReady(void)
{
    return ((fdcan_get_syspower_flag() == HIP_EXO_MOTOR_POWER_NORMAL) &&
            (fdcan_get_syspower_flag_r() == HIP_EXO_MOTOR_POWER_NORMAL)) ? 1U : 0U;
}

/* 清除本次穿戴相关的零点和 Aosc 运行状态。 */
static void HipExo_AoscClearCalibration(void)
{
    s_aosc_zero_calibrated = 0U;
    s_aosc_imu_zero_calibrated = 0U;
    s_aosc_left_zero_rad = 0.0f;
    s_aosc_right_zero_rad = 0.0f;
    s_aosc_imu_roll_zero_deg = 0.0f;
    s_aosc_imu_pitch_zero_deg = 0.0f;
    s_aosc_imu_yaw_zero_deg = 0.0f;
    s_aosc_imu_gyro_zero_dps[0] = 0.0f;
    s_aosc_imu_gyro_zero_dps[1] = 0.0f;
    s_aosc_imu_gyro_zero_dps[2] = 0.0f;
    s_aosc_left_torque_nm = 0.0f;
    s_aosc_right_torque_nm = 0.0f;
    s_aosc_sent_left_torque_nm = 0.0f;
    s_aosc_sent_right_torque_nm = 0.0f;
    s_aosc_sent_left_human_torque_nm = 0.0f;
    s_aosc_sent_right_human_torque_nm = 0.0f;
    s_aosc_left_candidate_human_nm = 0.0f;
    s_aosc_right_candidate_human_nm = 0.0f;
    s_aosc_left_sent_torque_prev_nm = 0.0f;
    s_aosc_right_sent_torque_prev_nm = 0.0f;
    s_aosc_left_mit_result = 0;
    s_aosc_right_mit_result = 0;

    HipExo_AoscResetAlgorithms();
    if (s_start_stop_initialized != 0U)
    {
        HipExoStartStop_Reset(&s_start_stop);
        s_start_stop_seen_start_count = 0U;
        s_start_stop_seen_stop_count = 0U;
        s_release_seen = 0U;
    }
}

/* 发送 0 Nm，用于校准等待和保护阶段。 */
static void HipExo_AoscSendZeroTorque(void)
{
    s_aosc_left_mit_result = User_Motor_MIT_Set(USER_MOTOR_LEFT,
                                                 0.0f,
                                                 0.0f,
                                                 0.0f,
                                                 0.0f,
                                                 0.0f);
    s_aosc_right_mit_result = User_Motor_MIT_Set(USER_MOTOR_RIGHT,
                                                  0.0f,
                                                  0.0f,
                                                  0.0f,
                                                  0.0f,
                                                  0.0f);
    s_aosc_sent_left_torque_nm = 0.0f;
    s_aosc_sent_right_torque_nm = 0.0f;
    s_aosc_sent_left_human_torque_nm = 0.0f;
    s_aosc_sent_right_human_torque_nm = 0.0f;
    s_aosc_left_sent_torque_prev_nm = 0.0f;
    s_aosc_right_sent_torque_prev_nm = 0.0f;
}

/* 失能左右电机。 */
static void HipExo_AoscDisableMotors(void)
{
    if (s_aosc_motor_enabled != 0U)
    {
        HipExo_AoscSendZeroTorque();
        (void)User_Motor_Disable(USER_MOTOR_LEFT);
        (void)User_Motor_Disable(USER_MOTOR_RIGHT);
    }
    s_aosc_motor_enabled = 0U;
}

/* 反馈超时时间读取。 */
static uint32_t HipExo_AoscFeedbackTimeoutMs(void)
{
    uint32_t timeout_ms = (uint32_t)g_hip_exo_aosc_config.motor_feedback_timeout_ms;
    return (timeout_ms == 0U) ? 50U : timeout_ms;
}

/* 判断电机反馈、故障和反馈年龄是否满足控制要求。 */
static uint8_t HipExo_AoscMotorFeedbackReady(uint32_t now)
{
    const uint32_t timeout_ms = HipExo_AoscFeedbackTimeoutMs();
    const uint32_t left_last_tick = fdcan_get_left_motor_last_tick_ms();
    const uint32_t right_last_tick = fdcan_get_right_motor_last_tick_ms();

    if ((User_Motor_Data.left.fault_code != 0U) ||
        (User_Motor_Data.right.fault_code != 0U))
    {
        return 0U;
    }

    if ((left_last_tick == 0U) ||
        (right_last_tick == 0U) ||
        ((now - left_last_tick) > timeout_ms) ||
        ((now - right_last_tick) > timeout_ms))
    {
        return 0U;
    }

    return 1U;
}

/* 灯光和挡位通信集中在独立UI模块，不参与助力状态判断。 */
static void HipExo_AoscServiceAssistUi(uint32_t now, uint8_t allow_can_send)
{
    HipExoAssistUi_Input input;

    memset(&input, 0, sizeof(input));
    input.now_ms = now;
    input.allow_can_send = allow_can_send;
    input.assist_enabled = s_aosc_assist_requested;
    input.zero_calibrated = s_aosc_zero_calibrated;
    input.motor_enabled = s_aosc_motor_enabled;
    input.motor_feedback_ready =
        ((HipExo_AoscMotorPowerReady() != 0U) &&
         (sys_ready.Left_Motor_Ready != 0U) &&
         (sys_ready.Right_Motor_Ready != 0U) &&
         (HipExo_AoscMotorFeedbackReady(now) != 0U)) ? 1U : 0U;
    HipExoAssistUi_Service(&s_assist_ui, &input);
}

/* 使能命令重试间隔读取。 */
static uint32_t HipExo_AoscEnableRetryMs(void)
{
    return (g_hip_exo_aosc_config.motor_enable_retry_ms == 0U) ?
           1000U : g_hip_exo_aosc_config.motor_enable_retry_ms;
}

/* 左右电机使能命令间隔读取。 */
static uint32_t HipExo_AoscEnableIntervalMs(void)
{
    uint32_t interval_ms =
        g_hip_exo_aosc_config.motor_enable_command_interval_ms;
    return (interval_ms < 20U) ? 20U : interval_ms;
}

/* 电驱 power 恢复重试间隔读取。 */
static uint32_t HipExo_AoscPowerRestoreRetryMs(void)
{
    return (g_hip_exo_assist_switch_config.motor_power_restore_retry_ms == 0U) ?
           300U : g_hip_exo_assist_switch_config.motor_power_restore_retry_ms;
}

/* 在按键事件后把左右电驱 power 恢复为 1。
 * 这只是沿用当前例程的系统电源命令，不修改电驱按键和灯光程序。
 */
static uint8_t HipExo_AoscRestoreMotorPower(uint32_t now, uint8_t force)
{
    if (HipExo_AoscMotorPowerReady() != 0U)
    {
        return 1U;
    }

    if ((force == 0U) &&
        ((now - s_aosc_last_power_restore_try_tick) <
         HipExo_AoscPowerRestoreRetryMs()))
    {
        return 0U;
    }

    s_aosc_last_power_restore_try_tick = now;
    if (User_Motor_SetSysPowerAll(HIP_EXO_MOTOR_POWER_NORMAL) < 0)
    {
        s_aosc_power_restore_error_count++;
        return 0U;
    }
    return 1U;
}

/* 检测电驱任意一侧 power 的 1->0 下降边沿。
 * 当前电驱心跳只公开 power/mode，不公开四个按键的独立电平，
 * 因此主控只能把该下降边沿作为“任意按键长按事件”。
 */
static uint8_t HipExo_AoscDetectKeyEvent(uint32_t now)
{
    const uint8_t left_power = fdcan_get_syspower_flag();
    const uint8_t right_power = fdcan_get_syspower_flag_r();
    uint8_t event = HIP_EXO_POWER_EVENT_NONE;

    if ((g_hip_exo_assist_switch_config.motor_key_switch_enable == 0U) ||
        (sys_ready.Left_Motor_Ready == 0U) ||
        (sys_ready.Right_Motor_Ready == 0U))
    {
        s_aosc_last_left_power = left_power;
        s_aosc_last_right_power = right_power;
        s_aosc_power_sample_valid = 0U;
        return HIP_EXO_POWER_EVENT_NONE;
    }

    if (s_aosc_power_sample_valid == 0U)
    {
        s_aosc_last_left_power = left_power;
        s_aosc_last_right_power = right_power;
        s_aosc_power_sample_valid = 1U;
        return HIP_EXO_POWER_EVENT_NONE;
    }

    if ((s_aosc_last_left_power == HIP_EXO_MOTOR_POWER_NORMAL) &&
        (left_power == HIP_EXO_MOTOR_POWER_SLEEP))
    {
        event |= HIP_EXO_POWER_EVENT_LEFT;
    }
    if ((s_aosc_last_right_power == HIP_EXO_MOTOR_POWER_NORMAL) &&
        (right_power == HIP_EXO_MOTOR_POWER_SLEEP))
    {
        event |= HIP_EXO_POWER_EVENT_RIGHT;
    }

    s_aosc_last_left_power = left_power;
    s_aosc_last_right_power = right_power;

    if ((event != HIP_EXO_POWER_EVENT_NONE) &&
        (s_aosc_key_event_count != 0U) &&
        ((now - s_aosc_last_key_event_tick) <
         g_hip_exo_assist_switch_config.motor_key_event_lockout_ms))
    {
        event = HIP_EXO_POWER_EVENT_NONE;
    }

    return event;
}

/* 更新主控助力开关状态。 */
static void HipExo_AoscUpdateAssistSwitch(uint32_t now)
{
    uint8_t event;

    if (g_hip_exo_assist_switch_config.motor_key_switch_enable == 0U)
    {
        s_aosc_assist_requested =
            (g_hip_exo_assist_switch_config.enable_on_boot != 0U) ?
            HIP_EXO_ASSIST_ENABLED : HIP_EXO_ASSIST_DISABLED;
        return;
    }

    event = HipExo_AoscDetectKeyEvent(now);
    if (event != HIP_EXO_POWER_EVENT_NONE)
    {
        s_aosc_last_key_event_tick = now;
        s_aosc_key_event_count++;
        s_aosc_assist_requested =
            (s_aosc_assist_requested == HIP_EXO_ASSIST_DISABLED) ?
            HIP_EXO_ASSIST_ENABLED : HIP_EXO_ASSIST_DISABLED;

        if (s_aosc_assist_requested == HIP_EXO_ASSIST_DISABLED)
        {
            HipExo_AoscDisableMotors();
            HipExo_AoscClearCalibration();
        }
        else
        {
            APP_Voice_RequestBatteryLevel();
        }

        (void)HipExo_AoscRestoreMotorPower(now, 1U);
    }
}

/* 读取 H5 电驱已经换算到输出轴的 rad、rad/s 反馈，并统一左右人体坐标。 */
static void HipExo_AoscFillMotorData(AoscMotorData *left_data,
                                      AoscMotorData *right_data)
{
    if ((left_data == 0) || (right_data == 0))
    {
        return;
    }

    left_data->angle_rad = User_Motor_Data.left.output_position -
                           s_aosc_left_zero_rad;
    left_data->velocity_rad_s = User_Motor_Data.left.output_velocity;
    left_data->torque_nm = User_Motor_Data.left.torque;

    /* 右电机镜像安装：进入振荡器和外围状态模块前先统一到人体左右坐标。 */
    right_data->angle_rad = -(User_Motor_Data.right.output_position -
                              s_aosc_right_zero_rad);
    right_data->velocity_rad_s = -User_Motor_Data.right.output_velocity;
    right_data->torque_nm = -User_Motor_Data.right.torque;
}

/* 采集上电站立软件零点。
 * 先等待稳定，再采集左右电机 output_position 100 次求平均。
 * 电机位置单位为 deg，最终保存为 rad。
 */
static uint8_t HipExo_AoscCalibrateZero(void)
{
    float left_sum = 0.0f;
    float right_sum = 0.0f;
    float roll_sum = 0.0f;
    float pitch_sum = 0.0f;
    float yaw_sum = 0.0f;
    float gyro_sum[HIP_EXO_IMU_AXIS_NUM] = {0.0f, 0.0f, 0.0f};
    uint16_t sample;
    uint16_t sample_count = g_hip_exo_aosc_config.zero_calibration_sample_count;
    const uint32_t settle_ms =
        g_hip_exo_aosc_config.zero_calibration_settle_ms;
    const uint32_t interval_ms =
        (g_hip_exo_aosc_config.zero_calibration_sample_interval_ms == 0U) ?
        1U : g_hip_exo_aosc_config.zero_calibration_sample_interval_ms;
    const uint32_t settle_start_tick = HAL_GetTick();

    if (sample_count == 0U)
    {
        sample_count = 100U;
    }

    s_aosc_zero_calibrated = 0U;
    s_aosc_imu_zero_calibrated = 0U;
    s_aosc_left_zero_rad = 0.0f;
    s_aosc_right_zero_rad = 0.0f;
    HipExo_AoscSendZeroTorque();

    while ((HAL_GetTick() - settle_start_tick) < settle_ms)
    {
        const uint32_t now = HAL_GetTick();

        if ((HipExo_AoscMotorPowerReady() == 0U) ||
            (sys_ready.Left_Motor_Ready == 0U) ||
            (sys_ready.Right_Motor_Ready == 0U) ||
            (HipExo_AoscMotorFeedbackReady(now) == 0U))
        {
            return 0U;
        }

        HipExo_AoscSendZeroTorque();
        HAL_Delay(interval_ms);
    }

    for (sample = 0U; sample < sample_count; sample++)
    {
        const uint32_t now = HAL_GetTick();

        if ((HipExo_AoscMotorPowerReady() == 0U) ||
            (sys_ready.Left_Motor_Ready == 0U) ||
            (sys_ready.Right_Motor_Ready == 0U) ||
            (HipExo_AoscMotorFeedbackReady(now) == 0U))
        {
            return 0U;
        }

        left_sum += User_Motor_Data.left.output_position;
        right_sum += User_Motor_Data.right.output_position;
        if (g_hip_exo_control_config.imu_zero_calibration_enable != 0U)
        {
            roll_sum += User_IMU_Data.user_euler.roll;
            pitch_sum += User_IMU_Data.user_euler.pitch;
            yaw_sum += User_IMU_Data.user_euler.yaw;
            gyro_sum[0] += User_IMU_Data.user_gyro.x;
            gyro_sum[1] += User_IMU_Data.user_gyro.y;
            gyro_sum[2] += User_IMU_Data.user_gyro.z;
        }
        HipExo_AoscSendZeroTorque();
        HAL_Delay(interval_ms);
    }

    s_aosc_left_zero_rad = left_sum / (float)sample_count;
    s_aosc_right_zero_rad = right_sum / (float)sample_count;
    if (g_hip_exo_control_config.imu_zero_calibration_enable != 0U)
    {
        s_aosc_imu_roll_zero_deg = roll_sum / (float)sample_count;
        s_aosc_imu_pitch_zero_deg = pitch_sum / (float)sample_count;
        s_aosc_imu_yaw_zero_deg = yaw_sum / (float)sample_count;
        s_aosc_imu_gyro_zero_dps[0] = gyro_sum[0] / (float)sample_count;
        s_aosc_imu_gyro_zero_dps[1] = gyro_sum[1] / (float)sample_count;
        s_aosc_imu_gyro_zero_dps[2] = gyro_sum[2] / (float)sample_count;
        s_aosc_imu_zero_calibrated = 1U;
    }
    s_aosc_zero_calibrated = 1U;
    HipExo_AoscResetAlgorithms();
    return 1U;
}

/* 依次使能左右电机，使用当前 H5 例程的 MIT 模式接口。 */
static uint8_t HipExo_AoscEnableMotors(void)
{
    if (User_Motor_Enable(USER_MOTOR_LEFT) < 0)
    {
        return 0U;
    }
    HAL_Delay(HipExo_AoscEnableIntervalMs());

    if (User_Motor_Enable(USER_MOTOR_RIGHT) < 0)
    {
        (void)User_Motor_Disable(USER_MOTOR_LEFT);
        return 0U;
    }
    HAL_Delay(HipExo_AoscEnableIntervalMs());
    return 1U;
}

/* 合成当前算法、挡位和启停状态，发送最终 MIT 力矩。 */
static uint8_t HipExo_AoscSendTorque(const AoscMotorData *left_data,
                                     const AoscMotorData *right_data)
{
    float left_send;
    float right_send;
    float limit;
    float motor_limit;
    HipExoStartStop_Input start_stop_input;
    const HipExoStartStop_Output *start_stop_output;
    const HipExoStartStop_Debug *start_stop_debug;
    const float command_gain = g_hip_exo_aosc_config.mit_command_gain;
    const float slew_rate = g_hip_exo_aosc_config.mit_torque_slew_rate_nm_s;
    const float control_dt_s = g_hip_exo_aosc_config.control_period_s;

    if (HipExo_UseCoupledAosc() != 0U)
    {
        limit = g_hip_exo_aosc_config.torque_limit_nm;
        AOSC_PaperOsc_GetTorque(&s_aosc_controller,
                                &s_aosc_left_torque_nm,
                                &s_aosc_right_torque_nm);

        left_send = s_aosc_left_torque_nm *
                    g_hip_exo_aosc_config.left_torque_sign;
        right_send = s_aosc_right_torque_nm *
                     g_hip_exo_aosc_config.right_torque_sign;
    }
    else
    {
        const HipExoControl_DebugInfo *debug =
            HipExoControl_GetDebugInfo(&s_hipexo_controller);

        limit = g_hip_exo_control_config.torque_limit_nm;
        if (debug == 0)
        {
            left_send = 0.0f;
            right_send = 0.0f;
        }
        else
        {
            /* 独立 PO 只提供候选波形，最终权限仍由 StartStop 管理。 */
            left_send = debug->left_osc_torque_nm *
                        g_hip_exo_control_config.left_torque_sign;
            right_send = debug->right_osc_torque_nm *
                         g_hip_exo_control_config.right_torque_sign;
        }

        if (debug != 0)
        {
            s_aosc_left_torque_nm = debug->left_osc_torque_nm;
            s_aosc_right_torque_nm = debug->right_osc_torque_nm;
        }
        else
        {
            s_aosc_left_torque_nm = 0.0f;
            s_aosc_right_torque_nm = 0.0f;
        }
    }

    if (limit > 0.0f)
    {
        left_send = HipExo_AoscClamp(left_send, -limit, limit);
        right_send = HipExo_AoscClamp(right_send, -limit, limit);
    }

    /* 先应用统一增益，再作最终电机端限幅，避免提前削平候选波形。 */
    left_send *= (command_gain > 0.0f) ? command_gain : 1.0f;
    right_send *= (command_gain > 0.0f) ? command_gain : 1.0f;
    motor_limit = g_hip_exo_aosc_config.mit_motor_torque_limit_nm;
    if (motor_limit > 0.0f)
    {
        left_send = HipExo_AoscClamp(left_send, -motor_limit, motor_limit);
        right_send = HipExo_AoscClamp(right_send, -motor_limit, motor_limit);
    }

    /* 四挡只缩放正常助力候选，四挡满幅上限为 15 Nm。 */
    left_send *= s_assist_ui.level_scale;
    right_send *= s_assist_ui.level_scale;
    /* 候选量记录在 StartStop 接管之前，并统一到与髋角速度相同的人体坐标。 */
    s_aosc_left_candidate_human_nm = -left_send;
    s_aosc_right_candidate_human_nm = right_send;

    memset(&start_stop_input, 0, sizeof(start_stop_input));
    start_stop_input.left_angle_rad = left_data->angle_rad;
    start_stop_input.right_angle_rad = right_data->angle_rad;
    start_stop_input.left_velocity_rad_s = left_data->velocity_rad_s;
    start_stop_input.right_velocity_rad_s = right_data->velocity_rad_s;
    start_stop_input.imu_gyro_energy_dps =
        fabsf(User_IMU_Data.user_gyro.x - s_aosc_imu_gyro_zero_dps[0]) +
        fabsf(User_IMU_Data.user_gyro.y - s_aosc_imu_gyro_zero_dps[1]) +
        fabsf(User_IMU_Data.user_gyro.z - s_aosc_imu_gyro_zero_dps[2]);
    /* 当前安装下，算法发送量换算到统一人体坐标：左侧取负，右侧取正。 */
    start_stop_input.left_human_command_nm =
        -s_aosc_left_sent_torque_prev_nm;
    start_stop_input.right_human_command_nm =
         s_aosc_right_sent_torque_prev_nm;
    start_stop_input.left_candidate_human_nm =
        s_aosc_left_candidate_human_nm;
    start_stop_input.right_candidate_human_nm =
        s_aosc_right_candidate_human_nm;
    start_stop_input.oscillator_valid =
        (HipExo_UseCoupledAosc() != 0U) ?
        AOSC_PaperOsc_OutputValid(&s_aosc_controller) : 1U;
    start_stop_input.phase_motion_valid =
        (HipExo_UseCoupledAosc() != 0U) ?
        ((s_aosc_controller.differential_motion_radius >=
          s_aosc_controller.params.phase_motion_min_rad) ? 1U : 0U) : 1U;
    start_stop_input.phase_frequency_hz =
        (HipExo_UseCoupledAosc() != 0U) ?
        s_aosc_controller.estimated_freq : 0.0f;
    start_stop_input.differential_motion_radius_rad =
        (HipExo_UseCoupledAosc() != 0U) ?
        s_aosc_controller.differential_motion_radius : 0.0f;
    start_stop_input.phase_correction_rad_s =
        (HipExo_UseCoupledAosc() != 0U) ?
        s_aosc_controller.phase_correction_rad_s : 0.0f;
    HipExoStartStop_Update(&s_start_stop, &start_stop_input);
    start_stop_output = HipExoStartStop_GetOutput(&s_start_stop);
    start_stop_debug = HipExoStartStop_GetDebug(&s_start_stop);

    if ((start_stop_debug != 0) &&
        (start_stop_debug->start_count != s_start_stop_seen_start_count))
    {
        s_start_stop_seen_start_count = start_stop_debug->start_count;
        if (HipExo_UseCoupledAosc() != 0U)
        {
            /* 在零力矩恢复点对齐差模相位，下一周期再渐入。 */
            AOSC_PaperOsc_AlignCommandPhase(&s_aosc_controller,
                                            left_data,
                                            right_data);
        }
    }

    if ((start_stop_debug != 0) &&
        (start_stop_debug->release_count != s_release_seen))
    {
        s_release_seen = start_stop_debug->release_count;
        /* 卸力值已锁存，此处清除振荡器历史状态。 */
        HipExo_AoscResetAlgorithms();
    }

    if (start_stop_output == 0)
    {
        left_send = 0.0f;
        right_send = 0.0f;
    }
    else if (start_stop_output->torque_override_active != 0U)
    {
        /* RELEASE使用入口处真实已发送力矩的锁存值。这里从人体坐标还原到
         * 本函数发送记号，保证符号不翻转、绝对值只会单调下降。 */
        left_send = -start_stop_output->left_override_human_nm;
        right_send = start_stop_output->right_override_human_nm;
    }
    else if ((start_stop_output->state == HIP_EXO_START_STOP_ACTIVE) ||
             (start_stop_output->state == HIP_EXO_START_STOP_RESUME_UP))
    {
        /* 助力和恢复阶段只对当前所选振荡器候选乘连续系数。 */
        left_send *= start_stop_output->assist_scale;
        right_send *= start_stop_output->assist_scale;
    }
    else
    {
        left_send = 0.0f;
        right_send = 0.0f;
    }

    if ((start_stop_debug != 0) &&
        (start_stop_debug->stop_count != s_start_stop_seen_stop_count))
    {
        s_start_stop_seen_stop_count = start_stop_debug->stop_count;
        /* 只有零力矩观察窗内确认明确静止才复位振荡器。 */
        s_aosc_left_sent_torque_prev_nm = 0.0f;
        s_aosc_right_sent_torque_prev_nm = 0.0f;
        HipExo_AoscResetAlgorithms();
    }

    left_send = HipExo_AoscRateLimit(left_send,
                                     s_aosc_left_sent_torque_prev_nm,
                                     slew_rate,
                                     control_dt_s);
    right_send = HipExo_AoscRateLimit(right_send,
                                      s_aosc_right_sent_torque_prev_nm,
                                      slew_rate,
                                      control_dt_s);

    s_aosc_sent_left_torque_nm = left_send;
    s_aosc_sent_right_torque_nm = right_send;
    s_aosc_sent_left_human_torque_nm = -left_send;
    s_aosc_sent_right_human_torque_nm = right_send;
    s_aosc_left_sent_torque_prev_nm = left_send;
    s_aosc_right_sent_torque_prev_nm = right_send;
    s_aosc_left_mit_result = User_Motor_MIT_Set(USER_MOTOR_LEFT,
                                                 0.0f,
                                                 0.0f,
                                                 0.0f,
                                                 0.0f,
                                                 -left_send);
    s_aosc_right_mit_result = User_Motor_MIT_Set(USER_MOTOR_RIGHT,
                                                  0.0f,
                                                  0.0f,
                                                  0.0f,
                                                  0.0f,
                                                  -right_send);

    return ((s_aosc_left_mit_result < 0) ||
            (s_aosc_right_mit_result < 0)) ? 0U : 1U;
}

/* 由统一人体坐标的左右髋数据生成 HipExoControl 输入。
 * left_data/right_data 已经完成软件零点扣除和右腿镜像。
 * IMU 反馈保留给解耦振荡器内部监测；整段启停模块另行直接读取校零后的角速度能量。
 */
static void HipExo_AoscFillControlInput(HipExoControl_Input *input,
                                        const AoscMotorData *left_data,
                                        const AoscMotorData *right_data)
{
    if ((input == 0) || (left_data == 0) || (right_data == 0))
    {
        return;
    }

    memset(input, 0, sizeof(*input));
    input->left.angle_rad = left_data->angle_rad;
    input->left.velocity_rad_s = left_data->velocity_rad_s;
    input->left.torque_nm = left_data->torque_nm;
    input->right.angle_rad = right_data->angle_rad;
    input->right.velocity_rad_s = right_data->velocity_rad_s;
    input->right.torque_nm = right_data->torque_nm;

    input->imu.roll_deg = User_IMU_Data.user_euler.roll;
    input->imu.pitch_deg = User_IMU_Data.user_euler.pitch;
    input->imu.yaw_deg = User_IMU_Data.user_euler.yaw;
    input->imu.gyro_dps[0] = User_IMU_Data.user_gyro.x;
    input->imu.gyro_dps[1] = User_IMU_Data.user_gyro.y;
    input->imu.gyro_dps[2] = User_IMU_Data.user_gyro.z;
    if (s_aosc_imu_zero_calibrated != 0U)
    {
        input->imu.roll_deg -= s_aosc_imu_roll_zero_deg;
        input->imu.pitch_deg -= s_aosc_imu_pitch_zero_deg;
        input->imu.yaw_deg = HipExo_AoscWrapDeg(input->imu.yaw_deg -
                                                 s_aosc_imu_yaw_zero_deg);
        input->imu.gyro_dps[0] -= s_aosc_imu_gyro_zero_dps[0];
        input->imu.gyro_dps[1] -= s_aosc_imu_gyro_zero_dps[1];
        input->imu.gyro_dps[2] -= s_aosc_imu_gyro_zero_dps[2];
    }
    input->imu.acc_g[0] = User_IMU_Data.user_acc.x;
    input->imu.acc_g[1] = User_IMU_Data.user_acc.y;
    input->imu.acc_g[2] = User_IMU_Data.user_acc.z;
}

/* 生成兼容测试模块和 VOFA+ 的输入快照。 */
static void HipExo_AoscFillSnapshotInput(HipExoControl_Input *input)
{
    AoscMotorData left_data;
    AoscMotorData right_data;

    HipExo_AoscFillMotorData(&left_data, &right_data);
    HipExo_AoscFillControlInput(input, &left_data, &right_data);
}

/* 提供 VOFA+ 调试快照。 */
void HipExoApp_GetSnapshot(HipExoControl_DebugSnapshot *snapshot)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t left_last_tick = fdcan_get_left_motor_last_tick_ms();
    const uint32_t right_last_tick = fdcan_get_right_motor_last_tick_ms();

    if (snapshot == 0)
    {
        return;
    }

    if (HipExo_BoardTest_GetSnapshot(snapshot) != 0U)
    {
        return;
    }

    memset(snapshot, 0, sizeof(*snapshot));
    HipExo_AoscFillSnapshotInput(&snapshot->input);

    snapshot->left_zero_rad = s_aosc_left_zero_rad;
    snapshot->right_zero_rad = s_aosc_right_zero_rad;
    snapshot->imu_roll_zero_deg = s_aosc_imu_roll_zero_deg;
    snapshot->imu_pitch_zero_deg = s_aosc_imu_pitch_zero_deg;
    snapshot->imu_yaw_zero_deg = s_aosc_imu_yaw_zero_deg;
    snapshot->imu_gyro_zero_dps[0] = s_aosc_imu_gyro_zero_dps[0];
    snapshot->imu_gyro_zero_dps[1] = s_aosc_imu_gyro_zero_dps[1];
    snapshot->imu_gyro_zero_dps[2] = s_aosc_imu_gyro_zero_dps[2];
    snapshot->raw_imu_roll_deg = User_IMU_Data.user_euler.roll;
    snapshot->raw_imu_pitch_deg = User_IMU_Data.user_euler.pitch;
    snapshot->raw_imu_yaw_deg = User_IMU_Data.user_euler.yaw;
    snapshot->raw_imu_gyro_dps[0] = User_IMU_Data.user_gyro.x;
    snapshot->raw_imu_gyro_dps[1] = User_IMU_Data.user_gyro.y;
    snapshot->raw_imu_gyro_dps[2] = User_IMU_Data.user_gyro.z;
    snapshot->left_feedback_age_ms =
        (left_last_tick == 0U) ? 0U : (now - left_last_tick);
    snapshot->right_feedback_age_ms =
        (right_last_tick == 0U) ? 0U : (now - right_last_tick);
    snapshot->zero_calibrated = s_aosc_zero_calibrated;
    snapshot->imu_zero_calibrated = s_aosc_imu_zero_calibrated;
    snapshot->left_motor_power = fdcan_get_syspower_flag();
    snapshot->right_motor_power = fdcan_get_syspower_flag_r();
    snapshot->left_motor_mode = fdcan_get_sysmode();
    snapshot->right_motor_mode = fdcan_get_sysmode_r();
    snapshot->motor_power_ready = HipExo_AoscMotorPowerReady();
    snapshot->motor_enabled = s_aosc_motor_enabled;
    snapshot->motor_feedback_ready = HipExo_AoscMotorFeedbackReady(now);
    snapshot->assist_requested = s_aosc_assist_requested;
    snapshot->motor_key_switch_enable =
        g_hip_exo_assist_switch_config.motor_key_switch_enable;
    snapshot->motor_key_event_count = s_aosc_key_event_count;
    snapshot->motor_power_restore_error_count =
        s_aosc_power_restore_error_count;
    snapshot->assist_level = s_assist_ui.level;
    snapshot->assist_level_scale = s_assist_ui.level_scale;
    snapshot->assist_level_change_count = s_assist_ui.level_change_count;
    snapshot->left_motor_assist_setting =
        fdcan_get_left_motor_sys_torque();
    snapshot->right_motor_assist_setting =
        fdcan_get_right_motor_sys_torque();
    snapshot->assist_ui_state = (uint8_t)s_assist_ui.state;
    snapshot->main_led_state = s_assist_ui.main_led_state;
    snapshot->aosc = s_aosc_controller;
    snapshot->aosc_left_torque_nm = s_aosc_left_torque_nm;
    snapshot->aosc_right_torque_nm = s_aosc_right_torque_nm;
    snapshot->sent_left_torque_nm = s_aosc_sent_left_torque_nm;
    snapshot->sent_right_torque_nm = s_aosc_sent_right_torque_nm;
    snapshot->sent_left_human_torque_nm =
        s_aosc_sent_left_human_torque_nm;
    snapshot->sent_right_human_torque_nm =
        s_aosc_sent_right_human_torque_nm;
    snapshot->left_mit_send_result = s_aosc_left_mit_result;
    snapshot->right_mit_send_result = s_aosc_right_mit_result;
    snapshot->aosc_initialized = s_aosc_initialized;
    snapshot->diagnostic_mode = g_hip_exo_aosc_config.diagnostic_mode;
    snapshot->diagnostic_left_candidate_nm =
        s_aosc_left_candidate_human_nm;
    snapshot->diagnostic_right_candidate_nm =
        s_aosc_right_candidate_human_nm;
    snapshot->aosc_control_active =
        (s_aosc_assist_requested != 0U) &&
        (s_aosc_motor_enabled != 0U) &&
        (s_aosc_zero_calibrated != 0U);

    if (HipExo_UseCoupledAosc() != 0U)
    {
        const HipExoControl_Output *gait_output =
            HipExoControl_GetOutput(&s_hipexo_controller);
        const HipExoControl_DebugInfo *gait_debug =
            HipExoControl_GetDebugInfo(&s_hipexo_controller);

        snapshot->output.left_torque_nm = s_aosc_left_torque_nm;
        snapshot->output.right_torque_nm = s_aosc_right_torque_nm;
        snapshot->output.left_phase = s_aosc_controller.left_osc.phase;
        snapshot->output.right_phase = s_aosc_controller.right_osc.phase;
        snapshot->output.frequency_hz = s_aosc_controller.estimated_freq;
        if (gait_output != 0)
        {
            snapshot->output.walk_confidence = gait_output->walk_confidence;
            snapshot->output.motion_state = gait_output->motion_state;
        }
        if (gait_debug != 0)
        {
            snapshot->debug = *gait_debug;
        }
        snapshot->output.active_algorithm = HIP_EXO_ALGO_COUPLED_ADAPTIVE;
        snapshot->debug.walk_ramp =
            (s_aosc_controller.params.amplitude_ref_nm > 0.0f) ?
            (s_aosc_controller.current_amplitude /
             s_aosc_controller.params.amplitude_ref_nm) : 0.0f;
        snapshot->coupled_output = snapshot->output;
        snapshot->coupled_debug = snapshot->debug;
    }
    else
    {
        const HipExoControl_Output *output =
            HipExoControl_GetOutput(&s_hipexo_controller);
        const HipExoControl_DebugInfo *debug =
            HipExoControl_GetDebugInfo(&s_hipexo_controller);

        if (output != 0)
        {
            snapshot->output = *output;
            snapshot->decoupled_output = *output;
        }
        if (debug != 0)
        {
            snapshot->debug = *debug;
            snapshot->decoupled_debug = *debug;
        }
    }

    if (s_start_stop_initialized != 0U)
    {
        const HipExoStartStop_Debug *start_stop_debug =
            HipExoStartStop_GetDebug(&s_start_stop);
        const HipExoStartStop_Output *start_stop_output =
            HipExoStartStop_GetOutput(&s_start_stop);

        if ((start_stop_debug != 0) && (start_stop_output != 0))
        {
            snapshot->start_stop_output = *start_stop_output;
            snapshot->start_stop_debug = *start_stop_debug;
            snapshot->output.motion_state =
                (start_stop_output->state == HIP_EXO_START_STOP_ACTIVE) ?
                HIP_EXO_MOTION_WALK : HIP_EXO_MOTION_NON_WALK;
            snapshot->output.walk_confidence = start_stop_output->assist_scale;
        }
    }

}

/* 正式双振荡器控制主循环。 */
void HipExoApp_Run(void)
{
    AoscMotorData left_data;
    AoscMotorData right_data;
    HipExoControl_Input hipexo_input;
    uint32_t last_control_tick;
    uint32_t control_period_ms =
        (uint32_t)(g_hip_exo_aosc_config.control_period_s * 1000.0f);

    if (control_period_ms == 0U)
    {
        control_period_ms = 1U;
    }

    AOSC_PaperOsc_Init(&s_aosc_controller,
                       &g_hip_exo_aosc_config.oscillator,
                       1.0f / g_hip_exo_aosc_config.control_period_s);
    DtManager_Init(&s_aosc_dt_manager,
                   1.0f / g_hip_exo_aosc_config.control_period_s);
    s_aosc_initialized = 1U;
    HipExoControl_Init(&s_hipexo_controller, &g_hip_exo_control_config);
    s_hipexo_initialized = 1U;
    HipExoStartStop_Init(&s_start_stop, &g_hip_exo_start_stop_config);
    s_start_stop_initialized = 1U;
    s_start_stop_seen_start_count = 0U;
    s_start_stop_seen_stop_count = 0U;
    s_release_seen = 0U;
    HipExoAssistUi_Init(&s_assist_ui, &g_hip_exo_assist_ui_config);
    s_aosc_assist_requested =
        (g_hip_exo_assist_switch_config.enable_on_boot != 0U) ?
        HIP_EXO_ASSIST_ENABLED : HIP_EXO_ASSIST_DISABLED;
    last_control_tick = HAL_GetTick();

    while (1)
    {
        const uint32_t now = HAL_GetTick();

        if ((now - last_control_tick) < control_period_ms)
        {
            continue;
        }

        last_control_tick += control_period_ms;
        if ((now - last_control_tick) >= control_period_ms)
        {
            last_control_tick = now;
        }

        HipExo_AoscUpdateAssistSwitch(now);
        HipExo_AoscServiceAssistUi(now, 0U);

        if (s_aosc_assist_requested == HIP_EXO_ASSIST_DISABLED)
        {
            HipExo_AoscDisableMotors();
            HipExo_AoscClearCalibration();
            (void)HipExo_AoscRestoreMotorPower(now, 0U);
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            continue;
        }

        if (HipExo_AoscMotorPowerReady() == 0U)
        {
            HipExo_AoscDisableMotors();
            HipExo_AoscClearCalibration();
            (void)HipExo_AoscRestoreMotorPower(now, 0U);
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            continue;
        }

        if ((sys_ready.Left_Motor_Ready == 0U) ||
            (sys_ready.Right_Motor_Ready == 0U) ||
            (HipExo_AoscMotorFeedbackReady(now) == 0U))
        {
            HipExo_AoscDisableMotors();
            HipExo_AoscClearCalibration();
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            continue;
        }

        if (s_aosc_zero_calibrated == 0U)
        {
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            if (s_assist_ui.prepared == 0U)
            {
                HipExo_AoscDisableMotors();
                continue;
            }
            if (HipExo_AoscCalibrateZero() == 0U)
            {
                HipExo_AoscDisableMotors();
                HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
                continue;
            }

            s_aosc_motor_enabled = HipExo_AoscEnableMotors();
            s_aosc_last_enable_try_tick = HAL_GetTick();
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            continue;
        }

        if (s_aosc_motor_enabled == 0U)
        {
            HipExo_AoscSendZeroTorque();
            if ((now - s_aosc_last_enable_try_tick) >=
                HipExo_AoscEnableRetryMs())
            {
                s_aosc_last_enable_try_tick = now;
                s_aosc_motor_enabled = HipExo_AoscEnableMotors();
                HipExo_AoscResetAlgorithms();
            }
            HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
            continue;
        }

        HipExo_AoscFillMotorData(&left_data, &right_data);
        HipExo_AoscFillControlInput(&hipexo_input, &left_data, &right_data);
        /* 两套振荡器只产生候选波形，StartStop 统一管理助力权限。 */
        if (HipExo_UseCoupledAosc() == 0U)
        {
            HipExoControl_UpdateCandidate(&s_hipexo_controller,
                                          &hipexo_input);
        }
        (void)DtManager_Update(&s_aosc_dt_manager);
        if (HipExo_UseCoupledAosc() != 0U)
        {
            /* 恢复左右真实髋轴反馈分别教学振荡器。外围启停层只决定
             * 何时整体撤力，不再改写振荡器的传感器输入。 */
            AOSC_PaperOsc_SetWalkGate(&s_aosc_controller, 1U);
            AOSC_PaperOsc_Update(&s_aosc_controller,
                                 &left_data,
                                 &right_data,
                                 &s_aosc_dt_manager);
        }

        if (HipExo_AoscSendTorque(&left_data, &right_data) == 0U)
        {
            HipExo_AoscDisableMotors();
            HipExo_AoscResetAlgorithms();
        }
        HipExo_AoscServiceAssistUi(HAL_GetTick(), 1U);
    }
}
