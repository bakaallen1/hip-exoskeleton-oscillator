/**
  ******************************************************************************
  * @file           : HipExo_BoardTest.c
  * @brief          : 髋关节外骨骼移植后的上机测试流程。
  ******************************************************************************
  */

#include "HipExo_BoardTest.h"

#include "Device_FDCAN.h"
#include "Sys.h"
#include "main.h"
#include <math.h>
#include <string.h>

#ifndef HIP_EXO_BOARD_TEST_PI
#define HIP_EXO_BOARD_TEST_PI 3.14159265358979323846f
#endif

#define HIP_EXO_BOARD_TEST_TWO_PI (2.0f * HIP_EXO_BOARD_TEST_PI)

#define HIP_EXO_BOARD_TEST_ERR_LEFT_READY       (1UL << 0)
#define HIP_EXO_BOARD_TEST_ERR_RIGHT_READY      (1UL << 1)
#define HIP_EXO_BOARD_TEST_ERR_FEEDBACK_TIMEOUT (1UL << 2)
#define HIP_EXO_BOARD_TEST_ERR_MOTOR_FAULT      (1UL << 3)
#define HIP_EXO_BOARD_TEST_ERR_ENABLE_FAILED    (1UL << 4)
#define HIP_EXO_BOARD_TEST_ERR_MIT_SEND_FAILED  (1UL << 5)
#define HIP_EXO_BOARD_TEST_ERR_ZERO_FAILED      (1UL << 6)

#define HIP_EXO_BOARD_TEST_MOTOR_POWER_NORMAL 1U
#define HIP_EXO_BOARD_TEST_IMU_AXIS_NUM       3U
#define HIP_EXO_BOARD_TEST_DEG_HALF_TURN      180.0f
#define HIP_EXO_BOARD_TEST_DEG_FULL_TURN      360.0f

static HipExoControl_Handle s_board_test_handle;
static HipExoControl_Handle s_board_test_dec_handle;
static HipExoControl_Handle s_board_test_coup_handle;
static PaperOscillatorController s_board_test_aosc_controller;
static DtManager s_board_test_aosc_dt_manager;
static HipExoControl_DebugSnapshot s_board_test_snapshot;
static uint8_t s_board_test_active = 0U;
static uint8_t s_board_test_aosc_initialized = 0U;
static HipExoBoardTest_Stage s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_BOOT;
static uint32_t s_board_test_error_flags = 0U;
static uint8_t s_board_test_zero_calibrated = 0U;
static uint8_t s_board_test_imu_zero_calibrated = 0U;
static uint8_t s_board_test_motor_enabled = 0U;
static float s_board_test_left_zero_rad = 0.0f;
static float s_board_test_right_zero_rad = 0.0f;
static float s_board_test_imu_roll_zero_deg = 0.0f;
static float s_board_test_imu_pitch_zero_deg = 0.0f;
static float s_board_test_imu_yaw_zero_deg = 0.0f;
static float s_board_test_imu_gyro_zero_dps[HIP_EXO_BOARD_TEST_IMU_AXIS_NUM] = {0.0f, 0.0f, 0.0f};
static uint32_t s_board_test_last_enable_try_tick = 0U;
static uint32_t s_board_test_start_tick = 0U;

static float HipExo_BoardTest_AoscControlFreqHz(void);
static void HipExo_BoardTest_ResetAlgorithmHandles(void);
static void HipExo_BoardTest_PublishSnapshot(const HipExoControl_DebugSnapshot *snapshot);
static void HipExo_BoardTest_FillSnapshotBase(HipExoControl_DebugSnapshot *snapshot,
                                              const HipExoControl_Input *input,
                                              const HipExoControl_Output *output,
                                              const HipExoControl_DebugInfo *debug);
static void HipExo_BoardTest_UpdateSnapshot(const HipExoControl_Input *input,
                                            const HipExoControl_Output *output,
                                            const HipExoControl_DebugInfo *debug);
static void HipExo_BoardTest_UpdateDualSnapshot(const HipExoControl_Input *input,
                                                const HipExoControl_Output *active_output,
                                                const HipExoControl_DebugInfo *active_debug,
                                                const HipExoControl_Output *dec_output,
                                                const HipExoControl_DebugInfo *dec_debug,
                                                const HipExoControl_Output *coup_output,
                                                const HipExoControl_DebugInfo *coup_debug);
static void HipExo_BoardTest_UpdateAoscSnapshot(const HipExoControl_Input *input,
                                                const HipExoControl_Output *output,
                                                const HipExoControl_DebugInfo *debug,
                                                float left_torque_nm,
                                                float right_torque_nm);

/* 将数值限制在 [min_value, max_value] 范围内。
 * 输入：
 *   value：待限制的原始值。
 *   min_value/max_value：允许的最小值和最大值。
 * 输出：
 *   返回限幅后的数值。
 * 用途：
 *   测试模式下主要用于限制测试力矩，防止首次上机时输出过大。
 */
static float HipExo_BoardTest_Clamp(float value, float min_value, float max_value)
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

/* 将角度差包裹到 [-180, 180) 范围内。
 * 输入：
 *   angle_deg：待包裹角度，单位 deg。
 * 输出：
 *   返回包裹后的角度，单位 deg。
 * 用途：
 *   避免 yaw 在 +180/-180 附近跳变时产生接近 360 deg 的假变化。
 */
static float HipExo_BoardTest_WrapDeg(float angle_deg)
{
    while (angle_deg >= HIP_EXO_BOARD_TEST_DEG_HALF_TURN)
    {
        angle_deg -= HIP_EXO_BOARD_TEST_DEG_FULL_TURN;
    }
    while (angle_deg < -HIP_EXO_BOARD_TEST_DEG_HALF_TURN)
    {
        angle_deg += HIP_EXO_BOARD_TEST_DEG_FULL_TURN;
    }
    return angle_deg;
}

/* 判断左右电驱是否都处于正常电源状态。
 * 输入：无。
 * 输出：
 *   1 表示左右电驱心跳中的 power 均为 1；0 表示至少一侧未开机或处于休眠。
 */
static uint8_t HipExo_BoardTest_MotorPowerReady(void)
{
    return ((fdcan_get_syspower_flag() == HIP_EXO_BOARD_TEST_MOTOR_POWER_NORMAL) &&
            (fdcan_get_syspower_flag_r() == HIP_EXO_BOARD_TEST_MOTOR_POWER_NORMAL)) ? 1U : 0U;
}

/* 判断是否启用 IMU 站立基准校准。
 * 输入：无。
 * 输出：
 *   1 表示测试零点流程会同步采集 IMU 均值；0 表示测试直接使用原始 IMU。
 */
static uint8_t HipExo_BoardTest_ImuZeroCalibrationEnabled(void)
{
    return (g_hip_exo_control_config.imu_zero_calibration_enable != 0U) ? 1U : 0U;
}

/* 清除测试模式下的电机和 IMU 软件零点。
 * 输入：无。
 * 输出：无。
 */
static void HipExo_BoardTest_ClearZeroCalibration(void)
{
    s_board_test_zero_calibrated = 0U;
    s_board_test_imu_zero_calibrated = 0U;
    s_board_test_left_zero_rad = 0.0f;
    s_board_test_right_zero_rad = 0.0f;
    s_board_test_imu_roll_zero_deg = 0.0f;
    s_board_test_imu_pitch_zero_deg = 0.0f;
    s_board_test_imu_yaw_zero_deg = 0.0f;
    s_board_test_imu_gyro_zero_dps[0] = 0.0f;
    s_board_test_imu_gyro_zero_dps[1] = 0.0f;
    s_board_test_imu_gyro_zero_dps[2] = 0.0f;
}

/* 获取测试循环周期。
 * 输入：无。
 * 输出：
 *   返回测试循环周期，单位 ms。
 * 说明：
 *   优先使用 g_hip_exo_board_test_config.control_period_s；
 *   若测试参数为 0，则退回正式控制参数；
 *   若仍为 0，则使用 1 ms，避免周期为 0。
 */
static uint32_t HipExo_BoardTest_ControlPeriodMs(void)
{
    uint32_t period_ms = (uint32_t)(g_hip_exo_board_test_config.control_period_s * 1000.0f);

    if (period_ms == 0U)
    {
        period_ms = (uint32_t)(g_hip_exo_control_config.control_period_s * 1000.0f);
    }
    if (period_ms == 0U)
    {
        period_ms = 1U;
    }
    return period_ms;
}

/* 获取电机反馈超时时间。
 * 输入：无。
 * 输出：
 *   返回反馈超时时间，单位 ms。
 * 说明：
 *   测试模式优先使用测试配置；未配置时使用正式控制配置；仍为 0 时默认 50 ms。
 */
static uint32_t HipExo_BoardTest_FeedbackTimeoutMs(void)
{
    uint32_t timeout_ms = (uint32_t)g_hip_exo_board_test_config.motor_feedback_timeout_ms;

    if (timeout_ms == 0U)
    {
        timeout_ms = (uint32_t)g_hip_exo_control_config.motor_feedback_timeout_ms;
    }
    if (timeout_ms == 0U)
    {
        timeout_ms = 50U;
    }
    return timeout_ms;
}

/* 获取零点采样前的站立等待时间。
 * 输入：无。
 * 输出：
 *   返回等待时间，单位 ms。
 * 说明：
 *   上电后穿戴者保持站立，等待这段时间后才开始取 100 个位置平均值。
 */
static uint32_t HipExo_BoardTest_ZeroSettleMs(void)
{
    uint32_t settle_ms = (uint32_t)g_hip_exo_board_test_config.zero_calibration_settle_ms;

    if (settle_ms == 0U)
    {
        settle_ms = (uint32_t)g_hip_exo_control_config.zero_calibration_settle_ms;
    }
    return settle_ms;
}

/* 获取零点采样间隔。
 * 输入：无。
 * 输出：
 *   返回相邻两次零点采样间隔，单位 ms。
 * 说明：
 *   为 0 时使用正式控制配置；若仍为 0，则强制为 1 ms。
 */
static uint32_t HipExo_BoardTest_ZeroSampleIntervalMs(void)
{
    uint32_t interval_ms = (uint32_t)g_hip_exo_board_test_config.zero_calibration_sample_interval_ms;

    if (interval_ms == 0U)
    {
        interval_ms = (uint32_t)g_hip_exo_control_config.zero_calibration_sample_interval_ms;
    }
    if (interval_ms == 0U)
    {
        interval_ms = 1U;
    }
    return interval_ms;
}

/* 获取零点采样个数。
 * 输入：无。
 * 输出：
 *   返回零点采样个数。
 * 说明：
 *   为 0 时使用正式控制配置；若仍为 0，则默认 100 个点。
 */
static uint16_t HipExo_BoardTest_ZeroSampleCount(void)
{
    uint16_t sample_count = g_hip_exo_board_test_config.zero_calibration_sample_count;

    if (sample_count == 0U)
    {
        sample_count = g_hip_exo_control_config.zero_calibration_sample_count;
    }
    if (sample_count == 0U)
    {
        sample_count = 100U;
    }
    return sample_count;
}

/* 获取耦合 AFO 干跑测试使用的控制频率。
 * 输入：无。
 * 输出：
 *   返回控制频率，单位 Hz。
 * 说明：
 *   优先使用测试配置中的 control_period_s；没有配置时使用耦合 AFO 控制周期；
 *   若参数异常则回退到 100 Hz，保证 DtManager 和 Aosc 初始化不会除以 0。
 */
static float HipExo_BoardTest_AoscControlFreqHz(void)
{
    float period_s = g_hip_exo_board_test_config.control_period_s;

    if (period_s <= 0.0f)
    {
        period_s = g_hip_exo_aosc_config.control_period_s;
    }
    if (period_s <= 0.0f)
    {
        period_s = 0.01f;
    }

    return 1.0f / period_s;
}

/* 复位测试模式中所有振荡器 handle。
 * 输入：无。
 * 输出：无。
 * 说明：
 *   s_board_test_handle 用于单算法测试；
 *   s_board_test_dec_handle 和 s_board_test_coup_handle 用于“双算法数据记录”测试。
 *   零点校准完成、电机重新使能或重新开始实验后统一复位，避免旧相位和旧频率影响新数据。
 */
static void HipExo_BoardTest_ResetAlgorithmHandles(void)
{
    HipExoControl_Reset(&s_board_test_handle);
    HipExoControl_Reset(&s_board_test_dec_handle);
    HipExoControl_Reset(&s_board_test_coup_handle);
    if (s_board_test_aosc_initialized != 0U)
    {
        AOSC_PaperOsc_Reset(&s_board_test_aosc_controller);
        DtManager_Init(&s_board_test_aosc_dt_manager,
                       HipExo_BoardTest_AoscControlFreqHz());
    }
}

/* 检查左右电机反馈是否有效，并更新测试错误标志。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：
 *   1 表示左右电机 ready、无故障、反馈未超时；0 表示至少一项不满足。
 * 错误标志：
 *   会更新 s_board_test_error_flags，VOFA+ 的 error_flags 通道可看到具体 bit。
 */
static uint8_t HipExo_BoardTest_FeedbackReady(uint32_t now)
{
    const uint32_t timeout_ms = HipExo_BoardTest_FeedbackTimeoutMs();
    const uint32_t left_last_tick = fdcan_get_left_motor_last_tick_ms();
    const uint32_t right_last_tick = fdcan_get_right_motor_last_tick_ms();

    s_board_test_error_flags &= ~(HIP_EXO_BOARD_TEST_ERR_LEFT_READY |
                                  HIP_EXO_BOARD_TEST_ERR_RIGHT_READY |
                                  HIP_EXO_BOARD_TEST_ERR_FEEDBACK_TIMEOUT |
                                  HIP_EXO_BOARD_TEST_ERR_MOTOR_FAULT);

    if (sys_ready.Left_Motor_Ready == 0U)
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_LEFT_READY;
    }
    if (sys_ready.Right_Motor_Ready == 0U)
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_RIGHT_READY;
    }
    if ((User_Motor_Data.left.fault_code != 0U) ||
        (User_Motor_Data.right.fault_code != 0U))
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_MOTOR_FAULT;
    }
    if ((left_last_tick == 0U) ||
        (right_last_tick == 0U) ||
        ((now - left_last_tick) > timeout_ms) ||
        ((now - right_last_tick) > timeout_ms))
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_FEEDBACK_TIMEOUT;
    }

    return ((s_board_test_error_flags &
             (HIP_EXO_BOARD_TEST_ERR_LEFT_READY |
              HIP_EXO_BOARD_TEST_ERR_RIGHT_READY |
              HIP_EXO_BOARD_TEST_ERR_FEEDBACK_TIMEOUT |
              HIP_EXO_BOARD_TEST_ERR_MOTOR_FAULT)) == 0U) ? 1U : 0U;
}

/* 用真实电机反馈和 IMU 数据填充控制器输入。
 * 输入：
 *   input：调用者提供的输入结构体指针。
 * 输出：
 *   input 被写入当前真实传感器数据。
 * 说明：
 *   左右髋角度会减去测试模式自己的软件零点，与正式主功能的零点变量互不影响。
 */
static void HipExo_BoardTest_FillRealInput(HipExoControl_Input *input)
{
    input->left.angle_rad = User_Motor_Data.left.output_position -
                            s_board_test_left_zero_rad;
    input->left.velocity_rad_s = User_Motor_Data.left.output_velocity;
    input->left.torque_nm = User_Motor_Data.left.torque;

    /* 与正式控制保持一致：右腿先镜像到人体统一坐标，再进入算法。 */
    input->right.angle_rad = -(User_Motor_Data.right.output_position -
                               s_board_test_right_zero_rad);
    input->right.velocity_rad_s = -User_Motor_Data.right.output_velocity;
    input->right.torque_nm = -User_Motor_Data.right.torque;

    input->imu.roll_deg = User_IMU_Data.user_euler.roll;
    input->imu.pitch_deg = User_IMU_Data.user_euler.pitch;
    input->imu.yaw_deg = User_IMU_Data.user_euler.yaw;
    input->imu.gyro_dps[0] = User_IMU_Data.user_gyro.x;
    input->imu.gyro_dps[1] = User_IMU_Data.user_gyro.y;
    input->imu.gyro_dps[2] = User_IMU_Data.user_gyro.z;
    if ((HipExo_BoardTest_ImuZeroCalibrationEnabled() != 0U) &&
        (s_board_test_imu_zero_calibrated != 0U))
    {
        input->imu.roll_deg -= s_board_test_imu_roll_zero_deg;
        input->imu.pitch_deg -= s_board_test_imu_pitch_zero_deg;
        input->imu.yaw_deg = HipExo_BoardTest_WrapDeg(input->imu.yaw_deg - s_board_test_imu_yaw_zero_deg);
        input->imu.gyro_dps[0] -= s_board_test_imu_gyro_zero_dps[0];
        input->imu.gyro_dps[1] -= s_board_test_imu_gyro_zero_dps[1];
        input->imu.gyro_dps[2] -= s_board_test_imu_gyro_zero_dps[2];
    }
    input->imu.acc_g[0] = User_IMU_Data.user_acc.x;
    input->imu.acc_g[1] = User_IMU_Data.user_acc.y;
    input->imu.acc_g[2] = User_IMU_Data.user_acc.z;
}

/* 生成软件假步态输入。
 * 输入：
 *   input：调用者提供的输入结构体指针。
 *   now：当前系统时间，单位 ms。
 * 输出：
 *   input 被写入一组左右反相的正弦髋角、髋速度和简单 IMU 数据。
 * 用途：
 *   在不接电机或不依赖真实反馈的情况下，先验证两种振荡器算法和 VOFA+ 曲线是否正常。
 */
static void HipExo_BoardTest_FillSyntheticInput(HipExoControl_Input *input, uint32_t now)
{
    float frequency_hz = g_hip_exo_board_test_config.synthetic_gait_frequency_hz;
    float amplitude_rad = g_hip_exo_board_test_config.synthetic_hip_amplitude_rad;
    float gyro_dps = g_hip_exo_board_test_config.synthetic_imu_gyro_dps;
    const float time_s = (float)(now - s_board_test_start_tick) * 0.001f;
    float phase;
    float omega;

    if (frequency_hz <= 0.0f)
    {
        frequency_hz = 1.0f;
    }
    if (amplitude_rad <= 0.0f)
    {
        amplitude_rad = 0.25f;
    }
    if (gyro_dps <= 0.0f)
    {
        gyro_dps = 30.0f;
    }

    phase = HIP_EXO_BOARD_TEST_TWO_PI * frequency_hz * time_s;
    omega = HIP_EXO_BOARD_TEST_TWO_PI * frequency_hz;

    memset(input, 0, sizeof(*input));
    input->left.angle_rad = amplitude_rad * sinf(phase);
    input->right.angle_rad = amplitude_rad * sinf(phase + HIP_EXO_BOARD_TEST_PI);
    input->left.velocity_rad_s = amplitude_rad * omega * cosf(phase);
    input->right.velocity_rad_s = amplitude_rad * omega * cosf(phase + HIP_EXO_BOARD_TEST_PI);
    input->imu.gyro_dps[2] = gyro_dps;
    input->imu.acc_g[2] = 1.0f;
}

/* 测试模式下发送 0 Nm 力矩。
 * 输入：无。
 * 输出：
 *   1 表示左右 MIT 控制帧发送成功；0 表示至少一侧发送失败。
 * 副作用：
 *   发送失败时置位 HIP_EXO_BOARD_TEST_ERR_MIT_SEND_FAILED。
 */
static uint8_t HipExo_BoardTest_SendZeroTorque(void)
{
    int32_t left_ret;
    int32_t right_ret;

    left_ret = User_Motor_MIT_Set(USER_MOTOR_LEFT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    right_ret = User_Motor_MIT_Set(USER_MOTOR_RIGHT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    if ((left_ret < 0) || (right_ret < 0))
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_MIT_SEND_FAILED;
        return 0U;
    }
    return 1U;
}

/* 测试模式下发送指定左右力矩，并施加测试限幅。
 * 输入：
 *   left_torque_nm/right_torque_nm：希望输出的左右力矩，单位 Nm。
 * 输出：
 *   1 表示发送成功；0 表示发送失败。
 * 说明：
 *   该函数会使用 test_torque_limit_nm 做额外限幅。即使算法输出较大，
 *   测试模式也不会超过该安全上限。
 */
static uint8_t HipExo_BoardTest_SendTorque(float left_torque_nm, float right_torque_nm)
{
    int32_t left_ret;
    int32_t right_ret;
    float limit_nm = g_hip_exo_board_test_config.test_torque_limit_nm;

    if (limit_nm <= 0.0f)
    {
        limit_nm = 0.5f;
    }

    left_torque_nm = HipExo_BoardTest_Clamp(left_torque_nm, -limit_nm, limit_nm);
    right_torque_nm = HipExo_BoardTest_Clamp(right_torque_nm, -limit_nm, limit_nm);

    left_ret = User_Motor_MIT_Set(USER_MOTOR_LEFT,
                                  0.0f,
                                  0.0f,
                                  0.0f,
                                  0.0f,
                                  left_torque_nm);
    right_ret = User_Motor_MIT_Set(USER_MOTOR_RIGHT,
                                   0.0f,
                                   0.0f,
                                   0.0f,
                                   0.0f,
                                   right_torque_nm);

    if ((left_ret < 0) || (right_ret < 0))
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_MIT_SEND_FAILED;
        return 0U;
    }
    return 1U;
}

/* 测试模式下依次使能左右电机。
 * 输入：无。
 * 输出：
 *   1 表示左右电机均使能成功；0 表示使能失败。
 * 保护：
 *   如果右电机使能失败，会立即失能已经使能的左电机，避免单侧进入使能状态。
 */
static uint8_t HipExo_BoardTest_EnableMotors(void)
{
    if (User_Motor_Enable(USER_MOTOR_LEFT) < 0)
    {
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ENABLE_FAILED;
        return 0U;
    }
    HAL_Delay(g_hip_exo_control_config.motor_enable_command_interval_ms);

    if (User_Motor_Enable(USER_MOTOR_RIGHT) < 0)
    {
        (void)User_Motor_Disable(USER_MOTOR_LEFT);
        s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ENABLE_FAILED;
        return 0U;
    }
    HAL_Delay(g_hip_exo_control_config.motor_enable_command_interval_ms);

    return 1U;
}

/* 测试模式下失能左右电机。
 * 输入：无。
 * 输出：无。
 * 副作用：
 *   若电机已使能，则先发送 0 Nm，再 Disable 左右电机，并清除测试使能标志。
 */
static void HipExo_BoardTest_DisableMotors(void)
{
    if (s_board_test_motor_enabled != 0U)
    {
        (void)HipExo_BoardTest_SendZeroTorque();
        (void)User_Motor_Disable(USER_MOTOR_LEFT);
        (void)User_Motor_Disable(USER_MOTOR_RIGHT);
    }
    s_board_test_motor_enabled = 0U;
}

/* 测试模式下执行软件零点校准。
 * 输入：无。
 * 输出：
 *   1 表示校准成功；0 表示反馈无效或采样失败。
 * 流程：
 *   1. 进入 ZERO_CALIBRATION 阶段；
 *   2. 清空旧零点，让穿戴者保持站立；
 *   3. 等待 zero_calibration_settle_ms；
 *   4. 采集左右电机原始位置 sample_count 次；
 *   5. 分别求平均，得到左右软件零点；
 *   6. 复位测试用振荡器 handle。
 * VOFA+ 观察：
 *   zero_calibrated 变为 1 后，站立时左右髋角应接近 0。
 */
static uint8_t HipExo_BoardTest_CalibrateZero(void)
{
    float left_sum = 0.0f;
    float right_sum = 0.0f;
    float roll_sum = 0.0f;
    float pitch_sum = 0.0f;
    float yaw_sum = 0.0f;
    float gyro_sum[HIP_EXO_BOARD_TEST_IMU_AXIS_NUM] = {0.0f, 0.0f, 0.0f};
    uint16_t sample;
    const uint16_t sample_count = HipExo_BoardTest_ZeroSampleCount();
    const uint32_t sample_interval_ms = HipExo_BoardTest_ZeroSampleIntervalMs();
    const uint32_t settle_start_tick = HAL_GetTick();
    HipExoControl_Input input;
    HipExoControl_Output output;

    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_ZERO_CALIBRATION;
    HipExo_BoardTest_ClearZeroCalibration();
    memset(&output, 0, sizeof(output));
    output.active_algorithm = g_hip_exo_board_test_config.algorithm;
    output.motion_state = HIP_EXO_MOTION_NON_WALK;
    HipExo_BoardTest_FillRealInput(&input);
    HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);

    while ((HAL_GetTick() - settle_start_tick) < HipExo_BoardTest_ZeroSettleMs())
    {
        if (HipExo_BoardTest_MotorPowerReady() == 0U)
        {
            s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ZERO_FAILED;
            return 0U;
        }
        if (HipExo_BoardTest_FeedbackReady(HAL_GetTick()) == 0U)
        {
            s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ZERO_FAILED;
            return 0U;
        }
        HipExo_BoardTest_FillRealInput(&input);
        HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
        HAL_Delay(sample_interval_ms);
    }

    for (sample = 0U; sample < sample_count; sample++)
    {
        const uint32_t now = HAL_GetTick();

        if (HipExo_BoardTest_MotorPowerReady() == 0U)
        {
            s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ZERO_FAILED;
            return 0U;
        }
        if (HipExo_BoardTest_FeedbackReady(now) == 0U)
        {
            s_board_test_error_flags |= HIP_EXO_BOARD_TEST_ERR_ZERO_FAILED;
            return 0U;
        }

        left_sum += User_Motor_Data.left.output_position;
        right_sum += User_Motor_Data.right.output_position;
        if (HipExo_BoardTest_ImuZeroCalibrationEnabled() != 0U)
        {
            roll_sum += User_IMU_Data.user_euler.roll;
            pitch_sum += User_IMU_Data.user_euler.pitch;
            yaw_sum += User_IMU_Data.user_euler.yaw;
            gyro_sum[0] += User_IMU_Data.user_gyro.x;
            gyro_sum[1] += User_IMU_Data.user_gyro.y;
            gyro_sum[2] += User_IMU_Data.user_gyro.z;
        }
        HipExo_BoardTest_FillRealInput(&input);
        HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
        HAL_Delay(sample_interval_ms);
    }

    s_board_test_left_zero_rad = left_sum / (float)sample_count;
    s_board_test_right_zero_rad = right_sum / (float)sample_count;
    if (HipExo_BoardTest_ImuZeroCalibrationEnabled() != 0U)
    {
        s_board_test_imu_roll_zero_deg = roll_sum / (float)sample_count;
        s_board_test_imu_pitch_zero_deg = pitch_sum / (float)sample_count;
        s_board_test_imu_yaw_zero_deg = yaw_sum / (float)sample_count;
        s_board_test_imu_gyro_zero_dps[0] = gyro_sum[0] / (float)sample_count;
        s_board_test_imu_gyro_zero_dps[1] = gyro_sum[1] / (float)sample_count;
        s_board_test_imu_gyro_zero_dps[2] = gyro_sum[2] / (float)sample_count;
        s_board_test_imu_zero_calibrated = 1U;
    }
    s_board_test_zero_calibrated = 1U;
    HipExo_BoardTest_ResetAlgorithmHandles();

    return 1U;
}

/* 发布测试模式调试快照。
 * 输入：
 *   snapshot：已经组装好的完整快照。
 * 输出：无返回值。
 * 说明：
 *   VOFA+ 任务在 TIM7 调度中断里读取 s_board_test_snapshot。
 *   这里短暂关中断后再整体复制，避免 VOFA+ 刚好读到一半新数据、一半旧数据。
 */
static void HipExo_BoardTest_PublishSnapshot(const HipExoControl_DebugSnapshot *snapshot)
{
    uint32_t primask;

    if (snapshot == 0)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    s_board_test_snapshot = *snapshot;
    __set_PRIMASK(primask);
}

/* 填充测试模式快照的公共字段。
 * 输入：
 *   snapshot：调用者提供的快照结构体指针。
 *   input：本周期输入，可为空；为空时快照输入保持清零。
 *   output：本周期输出，可为空；为空时快照输出保持清零。
 *   debug：本周期算法调试量，可为空；为空时调试字段保持清零。
 * 输出：
 *   snapshot 被写入基础输入、输出、零点、IMU 基准、电驱 power 状态、反馈年龄、阶段和错误标志。
 * 说明：
 *   该函数只组装局部快照，不直接发布，便于普通测试和双算法测试共用。
 */
static void HipExo_BoardTest_FillSnapshotBase(HipExoControl_DebugSnapshot *snapshot,
                                              const HipExoControl_Input *input,
                                              const HipExoControl_Output *output,
                                              const HipExoControl_DebugInfo *debug)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t left_last_tick = fdcan_get_left_motor_last_tick_ms();
    const uint32_t right_last_tick = fdcan_get_right_motor_last_tick_ms();

    if (snapshot == 0)
    {
        return;
    }

    memset(snapshot, 0, sizeof(*snapshot));
    if (input != 0)
    {
        snapshot->input = *input;
    }
    if (output != 0)
    {
        snapshot->output = *output;
    }
    if (debug != 0)
    {
        snapshot->debug = *debug;
    }
    snapshot->left_zero_rad = s_board_test_left_zero_rad;
    snapshot->right_zero_rad = s_board_test_right_zero_rad;
    snapshot->imu_roll_zero_deg = s_board_test_imu_roll_zero_deg;
    snapshot->imu_pitch_zero_deg = s_board_test_imu_pitch_zero_deg;
    snapshot->imu_yaw_zero_deg = s_board_test_imu_yaw_zero_deg;
    snapshot->imu_gyro_zero_dps[0] = s_board_test_imu_gyro_zero_dps[0];
    snapshot->imu_gyro_zero_dps[1] = s_board_test_imu_gyro_zero_dps[1];
    snapshot->imu_gyro_zero_dps[2] = s_board_test_imu_gyro_zero_dps[2];
    snapshot->raw_imu_roll_deg = User_IMU_Data.user_euler.roll;
    snapshot->raw_imu_pitch_deg = User_IMU_Data.user_euler.pitch;
    snapshot->raw_imu_yaw_deg = User_IMU_Data.user_euler.yaw;
    snapshot->raw_imu_gyro_dps[0] = User_IMU_Data.user_gyro.x;
    snapshot->raw_imu_gyro_dps[1] = User_IMU_Data.user_gyro.y;
    snapshot->raw_imu_gyro_dps[2] = User_IMU_Data.user_gyro.z;
    snapshot->left_feedback_age_ms = (left_last_tick == 0U) ? 0U : (now - left_last_tick);
    snapshot->right_feedback_age_ms = (right_last_tick == 0U) ? 0U : (now - right_last_tick);
    snapshot->zero_calibrated = s_board_test_zero_calibrated;
    snapshot->imu_zero_calibrated = s_board_test_imu_zero_calibrated;
    snapshot->left_motor_power = fdcan_get_syspower_flag();
    snapshot->right_motor_power = fdcan_get_syspower_flag_r();
    snapshot->left_motor_mode = fdcan_get_sysmode();
    snapshot->right_motor_mode = fdcan_get_sysmode_r();
    snapshot->motor_power_ready = HipExo_BoardTest_MotorPowerReady();
    snapshot->motor_enabled = s_board_test_motor_enabled;
    if (g_hip_exo_board_test_config.mode == HIP_EXO_BOARD_TEST_SYNTHETIC_ALGORITHM)
    {
        snapshot->motor_feedback_ready = 1U;
        snapshot->left_feedback_age_ms = 0U;
        snapshot->right_feedback_age_ms = 0U;
    }
    else
    {
        snapshot->motor_feedback_ready = HipExo_BoardTest_FeedbackReady(now);
    }
    snapshot->board_test_active = s_board_test_active;
    snapshot->board_test_mode = (uint8_t)g_hip_exo_board_test_config.mode;
    snapshot->board_test_stage = (uint8_t)s_board_test_stage;
    snapshot->board_test_error_flags = s_board_test_error_flags;
}

/* 更新并发布普通测试模式调试快照。
 * 输入：
 *   input：本周期输入，可为空；为空时快照输入保持清零。
 *   output：本周期输出，可为空；为空时快照输出保持清零。
 *   debug：本周期算法调试量，可为空；为空时调试字段保持清零。
 * 输出：无返回值。
 * 说明：
 *   Vofa_Info.c 最终会通过 HipExo_BoardTest_GetSnapshot() 读取该快照。
 *   即使某些测试模式不输出力矩，也会更新角度、速度、零点、反馈年龄、阶段和错误标志。
 */
static void HipExo_BoardTest_UpdateSnapshot(const HipExoControl_Input *input,
                                            const HipExoControl_Output *output,
                                            const HipExoControl_DebugInfo *debug)
{
    HipExoControl_DebugSnapshot snapshot;

    HipExo_BoardTest_FillSnapshotBase(&snapshot, input, output, debug);
    HipExo_BoardTest_PublishSnapshot(&snapshot);
}

/* 更新并发布“双算法无力矩数据记录”快照。
 * 输入：
 *   input：本周期真实电机反馈和 IMU 输入。
 *   active_output/active_debug：VOFA+ 通道 34-37、50-51 采用的主输出算法数据。
 *   dec_output/dec_debug：解耦式振荡器输出和内部调试量。
 *   coup_output/coup_debug：耦合式自适应振荡器输出和内部调试量。
 * 输出：无返回值。
 * 说明：
 *   先在局部变量中把当前 VOFA+ 通道对应的数据一次性组装好，再发布给 VOFA+。
 *   这样慢走、快走、上下楼等分段数据不会因为中断时序出现明显的新旧混合。
 */
static void HipExo_BoardTest_UpdateDualSnapshot(const HipExoControl_Input *input,
                                                const HipExoControl_Output *active_output,
                                                const HipExoControl_DebugInfo *active_debug,
                                                const HipExoControl_Output *dec_output,
                                                const HipExoControl_DebugInfo *dec_debug,
                                                const HipExoControl_Output *coup_output,
                                                const HipExoControl_DebugInfo *coup_debug)
{
    HipExoControl_DebugSnapshot snapshot;

    HipExo_BoardTest_FillSnapshotBase(&snapshot, input, active_output, active_debug);
    if (dec_output != 0)
    {
        snapshot.decoupled_output = *dec_output;
    }
    if (coup_output != 0)
    {
        snapshot.coupled_output = *coup_output;
    }
    if (dec_debug != 0)
    {
        snapshot.decoupled_debug = *dec_debug;
    }
    if (coup_debug != 0)
    {
        snapshot.coupled_debug = *coup_debug;
    }
    snapshot.dual_algorithm_log_active = 1U;
    snapshot.motor_enabled = 0U;
    HipExo_BoardTest_PublishSnapshot(&snapshot);
}

/* 更新并发布耦合 AFO 干跑快照。
 * 输入：
 *   input：本周期真实电机反馈和 IMU 输入，已完成软件零点和右腿镜像。
 *   output：耦合 AFO 推导出的行走状态、相位、频率和理论力矩。
 *   debug：由真实反馈补充的状态识别观察量，例如髋角差、髋速度差和 IMU 角速度能量。
 *   left_torque_nm/right_torque_nm：耦合 AFO 计算出的左右原始理论力矩，单位 Nm。
 * 输出：无返回值。
 * 安全说明：
 *   该函数只发布 VOFA+ 快照，不会调用电机使能或 MIT 发送函数。
 */
static void HipExo_BoardTest_UpdateAoscSnapshot(const HipExoControl_Input *input,
                                                const HipExoControl_Output *output,
                                                const HipExoControl_DebugInfo *debug,
                                                float left_torque_nm,
                                                float right_torque_nm)
{
    HipExoControl_DebugSnapshot snapshot;

    HipExo_BoardTest_FillSnapshotBase(&snapshot, input, output, debug);
    snapshot.aosc = s_board_test_aosc_controller;
    snapshot.aosc_left_torque_nm = left_torque_nm;
    snapshot.aosc_right_torque_nm = right_torque_nm;
    snapshot.sent_left_torque_nm = 0.0f;
    snapshot.sent_right_torque_nm = 0.0f;
    snapshot.left_mit_send_result = 0;
    snapshot.right_mit_send_result = 0;
    snapshot.aosc_initialized = s_board_test_aosc_initialized;
    snapshot.aosc_control_active = 0U;
    snapshot.motor_enabled = 0U;
    snapshot.dual_algorithm_log_active = 0U;
    HipExo_BoardTest_PublishSnapshot(&snapshot);
}

/* 运行“软件假步态算法测试”。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   生成左右反相的假髋角和髋速度，调用 HipExoControl_Update()，但不使能电机、
 *   不发送任何力矩。该模式用于先确认算法相位、频率、行走置信度曲线是否合理。
 */
static void HipExo_BoardTest_RunSynthetic(uint32_t now)
{
    HipExoControl_Input input;
    const HipExoControl_Output *output;
    const HipExoControl_DebugInfo *debug;

    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
    HipExo_BoardTest_FillSyntheticInput(&input, now);
    HipExoControl_Update(&s_board_test_handle, &input);
    output = HipExoControl_GetOutput(&s_board_test_handle);
    debug = HipExoControl_GetDebugInfo(&s_board_test_handle);
    HipExo_BoardTest_UpdateSnapshot(&input, output, debug);
}

/* 运行“只观察反馈”测试。
 * 输入：
 *   now：当前系统时间，当前函数不使用该参数。
 * 输出：无返回值。
 * 行为：
 *   只读取真实电机反馈和 IMU，更新 VOFA+ 快照，不使能电机、不输出力矩。
 *   这是首次上机最安全的第一步。
 */
static void HipExo_BoardTest_RunObserve(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;

    (void)now;
    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
    HipExo_BoardTest_FillRealInput(&input);
    memset(&output, 0, sizeof(output));
    output.active_algorithm = g_hip_exo_board_test_config.algorithm;
    HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
}

/* 确保电机反馈有效、软件零点完成，并按需要尝试使能电机。
 * 输入：
 *   now：当前系统时间，单位 ms。
 *   enable_motor：0 表示只要求零点完成，不使能电机；1 表示零点后还要尝试使能。
 * 输出：
 *   1 表示“当前测试所需前置条件已满足”；
 *   0 表示还在等待反馈、正在重试使能或已经进入故障。
 * 说明：
 *   多个测试模式都会调用该函数，避免每个模式重复写反馈检查、零点和使能流程。
 */
static uint8_t HipExo_BoardTest_EnsureZeroAndMaybeEnable(uint32_t now, uint8_t enable_motor)
{
    if (HipExo_BoardTest_MotorPowerReady() == 0U)
    {
        HipExo_BoardTest_DisableMotors();
        HipExo_BoardTest_ClearZeroCalibration();
        HipExo_BoardTest_ResetAlgorithmHandles();
        s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_WAIT_FEEDBACK;
        return 0U;
    }

    if (HipExo_BoardTest_FeedbackReady(now) == 0U)
    {
        HipExo_BoardTest_DisableMotors();
        HipExo_BoardTest_ClearZeroCalibration();
        HipExo_BoardTest_ResetAlgorithmHandles();
        s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_WAIT_FEEDBACK;
        return 0U;
    }

    if (s_board_test_zero_calibrated == 0U)
    {
        if (HipExo_BoardTest_CalibrateZero() == 0U)
        {
            HipExo_BoardTest_DisableMotors();
            s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_FAULT;
            return 0U;
        }
        now = HAL_GetTick();
        s_board_test_last_enable_try_tick = now;
    }

    if (enable_motor == 0U)
    {
        return 1U;
    }

    if (s_board_test_motor_enabled == 0U)
    {
        if ((now - s_board_test_last_enable_try_tick) >= g_hip_exo_board_test_config.enable_retry_interval_ms)
        {
            s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_ENABLE_MOTOR;
            s_board_test_last_enable_try_tick = now;
            s_board_test_motor_enabled = HipExo_BoardTest_EnableMotors();
            HipExo_BoardTest_ResetAlgorithmHandles();
        }
        return 0U;
    }

    return 1U;
}

/* 运行“软件零点校准”测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   只完成站立等待和 100 点平均零点采样，不使能电机、不输出力矩。
 *   VOFA+ 中 zero_calibrated 从 0 变 1 表示通过。
 */
static void HipExo_BoardTest_RunZeroCalibration(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;

    (void)HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, 0U);
    HipExo_BoardTest_FillRealInput(&input);
    memset(&output, 0, sizeof(output));
    output.active_algorithm = g_hip_exo_board_test_config.algorithm;
    output.motion_state = HIP_EXO_MOTION_NON_WALK;
    s_board_test_stage = (s_board_test_zero_calibrated != 0U) ?
                         HIP_EXO_BOARD_TEST_STAGE_RUNNING :
                         s_board_test_stage;
    HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
}

/* 运行“使能并发送零力矩”测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   先确保反馈和零点正常，再使能左右电机，并持续发送 0 Nm。
 *   该模式用于验证电机使能流程和 MIT 零力矩控制是否安全。
 */
static void HipExo_BoardTest_RunEnableZeroTorque(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;

    if (HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, 1U) != 0U)
    {
        s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
        if (HipExo_BoardTest_SendZeroTorque() == 0U)
        {
            HipExo_BoardTest_DisableMotors();
            s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_FAULT;
        }
    }

    HipExo_BoardTest_FillRealInput(&input);
    memset(&output, 0, sizeof(output));
    output.active_algorithm = g_hip_exo_board_test_config.algorithm;
    output.motion_state = HIP_EXO_MOTION_NON_WALK;
    HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
}

/* 运行“小固定力矩脉冲”测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   在保证零点和使能完成后，按“左正右负 -> 零 -> 左负右正 -> 零”的顺序
 *   输出很小的固定力矩脉冲。
 * 用途：
 *   检查左右电机助力方向和符号是否符合预期。首次上机必须保持 fixed_torque_nm 很小。
 */
static void HipExo_BoardTest_RunFixedTorquePulse(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;
    float fixed_torque = g_hip_exo_board_test_config.fixed_torque_nm;
    uint32_t on_ms = (uint32_t)g_hip_exo_board_test_config.fixed_torque_on_ms;
    uint32_t off_ms = (uint32_t)g_hip_exo_board_test_config.fixed_torque_off_ms;
    uint32_t cycle_ms;
    uint32_t phase_ms;

    if (fixed_torque <= 0.0f)
    {
        fixed_torque = 0.2f;
    }
    if (on_ms == 0U)
    {
        on_ms = 600U;
    }
    if (off_ms == 0U)
    {
        off_ms = 1400U;
    }

    if (HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, 1U) != 0U)
    {
        cycle_ms = (2U * on_ms) + (2U * off_ms);
        phase_ms = (now - s_board_test_start_tick) % cycle_ms;
        memset(&output, 0, sizeof(output));
        output.active_algorithm = g_hip_exo_board_test_config.algorithm;
        if (phase_ms < on_ms)
        {
            output.left_torque_nm = fixed_torque;
            output.right_torque_nm = -fixed_torque;
        }
        else if (phase_ms < (on_ms + off_ms))
        {
            output.left_torque_nm = 0.0f;
            output.right_torque_nm = 0.0f;
        }
        else if (phase_ms < ((2U * on_ms) + off_ms))
        {
            output.left_torque_nm = -fixed_torque;
            output.right_torque_nm = fixed_torque;
        }
        else
        {
            output.left_torque_nm = 0.0f;
            output.right_torque_nm = 0.0f;
        }

        s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
        if (HipExo_BoardTest_SendTorque(output.left_torque_nm, output.right_torque_nm) == 0U)
        {
            HipExo_BoardTest_DisableMotors();
            s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_FAULT;
        }
    }
    else
    {
        memset(&output, 0, sizeof(output));
        output.active_algorithm = g_hip_exo_board_test_config.algorithm;
    }

    HipExo_BoardTest_FillRealInput(&input);
    HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
}

/* 运行真实反馈下的算法测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 *   send_torque：0 表示只跑算法不发力矩；1 表示按低力矩比例发送算法输出。
 * 输出：无返回值。
 * 行为：
 *   读取真实髋角、髋速度和 IMU，调用 HipExoControl_Update()。
 *   当 send_torque 为 0 时，只把算法曲线送到 VOFA+；
 *   当 send_torque 为 1 时，会先乘 algorithm_output_scale，再通过测试限幅后发给电机。
 */
static void HipExo_BoardTest_RunAlgorithm(uint32_t now, uint8_t send_torque)
{
    HipExoControl_Input input;
    HipExoControl_Output output;
    const HipExoControl_Output *raw_output;
    const HipExoControl_DebugInfo *debug = 0;
    float scale = g_hip_exo_board_test_config.algorithm_output_scale;

    if (HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, send_torque) == 0U)
    {
        HipExo_BoardTest_FillRealInput(&input);
        memset(&output, 0, sizeof(output));
        output.active_algorithm = g_hip_exo_board_test_config.algorithm;
        HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
        return;
    }

    if (scale <= 0.0f)
    {
        scale = 1.0f;
    }

    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
    HipExo_BoardTest_FillRealInput(&input);
    HipExoControl_Update(&s_board_test_handle, &input);
    raw_output = HipExoControl_GetOutput(&s_board_test_handle);
    debug = HipExoControl_GetDebugInfo(&s_board_test_handle);
    if (raw_output != 0)
    {
        output = *raw_output;
    }
    else
    {
        memset(&output, 0, sizeof(output));
    }

    output.left_torque_nm *= scale;
    output.right_torque_nm *= scale;

    if (send_torque != 0U)
    {
        if (HipExo_BoardTest_SendTorque(output.left_torque_nm, output.right_torque_nm) == 0U)
        {
            HipExo_BoardTest_DisableMotors();
            s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_FAULT;
        }
    }

    HipExo_BoardTest_UpdateSnapshot(&input, &output, debug);
}

/* 运行“双算法无力矩数据记录”测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   1. 使用真实电机反馈和 IMU 数据；
 *   2. 若软件零点未完成，则先执行站立 100 点零点校准；
 *   3. 同一个输入同时送入杨巍论文 PO 解耦式相角振荡器和耦合式自适应振荡器；
 *   4. 将两套算法的输出和中间量保存到调试快照，供 VOFA+ 发送；
 *   5. 全程不调用 User_Motor_Enable()，不调用 User_Motor_MIT_Set()，不下发任何力矩。
 * 用途：
 *   这是当前推荐的穿戴数据采集模式，用于快速判断“行走/非行走识别是否正确”
 *   以及两套振荡器在慢走、正常走、快走、上下楼梯时的相位和频率是否稳定。
 */
static void HipExo_BoardTest_RunGaitAlgoLog(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;
    const HipExoControl_Output *dec_output;
    const HipExoControl_Output *coup_output;
    const HipExoControl_DebugInfo *dec_debug;
    const HipExoControl_DebugInfo *coup_debug;

    s_board_test_motor_enabled = 0U;
    if (HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, 0U) == 0U)
    {
        HipExo_BoardTest_FillRealInput(&input);
        memset(&output, 0, sizeof(output));
        output.active_algorithm = g_hip_exo_board_test_config.algorithm;
        output.motion_state = HIP_EXO_MOTION_NON_WALK;
        HipExo_BoardTest_UpdateSnapshot(&input, &output, 0);
        return;
    }

    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
    HipExo_BoardTest_FillRealInput(&input);

    HipExoControl_Update(&s_board_test_dec_handle, &input);
    HipExoControl_Update(&s_board_test_coup_handle, &input);

    dec_output = HipExoControl_GetOutput(&s_board_test_dec_handle);
    coup_output = HipExoControl_GetOutput(&s_board_test_coup_handle);
    dec_debug = HipExoControl_GetDebugInfo(&s_board_test_dec_handle);
    coup_debug = HipExoControl_GetDebugInfo(&s_board_test_coup_handle);

    memset(&output, 0, sizeof(output));
    if (g_hip_exo_board_test_config.algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE)
    {
        if (coup_output != 0)
        {
            output = *coup_output;
        }
        HipExo_BoardTest_UpdateDualSnapshot(&input,
                                            &output,
                                            coup_debug,
                                            dec_output,
                                            dec_debug,
                                            coup_output,
                                            coup_debug);
    }
    else
    {
        if (dec_output != 0)
        {
            output = *dec_output;
        }
        HipExo_BoardTest_UpdateDualSnapshot(&input,
                                            &output,
                                            dec_debug,
                                            dec_output,
                                            dec_debug,
                                            coup_output,
                                            coup_debug);
    }
}

/* 运行耦合 AFO 自适应状态机无力矩记录测试。
 * 输入：
 *   now：当前系统时间，单位 ms。
 * 输出：无返回值。
 * 行为：
 *   1. 等待左右电驱 power=1、反馈有效，并执行站立软件零点/IMU 均值校准；
 *   2. 用真实左右髋角速度驱动 CoupledAosc 中的自适应振荡器和行走状态机；
 *   3. 调用 AOSC_PaperOsc_GetTorque() 只计算“理论力矩”，用于 VOFA+ 观察；
 *   4. 全程不调用 User_Motor_Enable()，不调用 User_Motor_MIT_Set()，不下发 0 Nm 或助力力矩。
 * 用途：
 *   检查耦合 AFO 状态机在站立、慢走、正常走、快走、上下楼梯和停下时是否正确切换，
 *   同时观察 IMU 数据，为后续把 IMU 加入行走识别调参提供依据。
 */
static void HipExo_BoardTest_RunAoscDryRunLog(uint32_t now)
{
    HipExoControl_Input input;
    HipExoControl_Output output;
    HipExoControl_DebugInfo debug;
    AoscMotorData left_data;
    AoscMotorData right_data;
    float left_torque_nm = 0.0f;
    float right_torque_nm = 0.0f;
    float walk_threshold;
    float amplitude_ref;
    float confidence;

    s_board_test_motor_enabled = 0U;
    if (HipExo_BoardTest_EnsureZeroAndMaybeEnable(now, 0U) == 0U)
    {
        HipExo_BoardTest_FillRealInput(&input);
        memset(&output, 0, sizeof(output));
        memset(&debug, 0, sizeof(debug));
        output.active_algorithm = HIP_EXO_ALGO_COUPLED_ADAPTIVE;
        output.motion_state = HIP_EXO_MOTION_NON_WALK;
        HipExo_BoardTest_UpdateAoscSnapshot(&input,
                                            &output,
                                            &debug,
                                            0.0f,
                                            0.0f);
        return;
    }

    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_RUNNING;
    HipExo_BoardTest_FillRealInput(&input);

    left_data.angle_rad = input.left.angle_rad;
    left_data.velocity_rad_s = input.left.velocity_rad_s;
    left_data.torque_nm = input.left.torque_nm;
    right_data.angle_rad = input.right.angle_rad;
    right_data.velocity_rad_s = input.right.velocity_rad_s;
    right_data.torque_nm = input.right.torque_nm;

    (void)DtManager_Update(&s_board_test_aosc_dt_manager);
    AOSC_PaperOsc_Update(&s_board_test_aosc_controller,
                         &left_data,
                         &right_data,
                         &s_board_test_aosc_dt_manager);
    AOSC_PaperOsc_GetTorque(&s_board_test_aosc_controller,
                            &left_torque_nm,
                            &right_torque_nm);

    memset(&debug, 0, sizeof(debug));
    debug.hip_diff_rad = input.left.angle_rad - input.right.angle_rad;
    debug.hip_diff_speed_rad_s =
        input.left.velocity_rad_s - input.right.velocity_rad_s;
    debug.anti_phase_speed_rad_s =
        ((input.left.velocity_rad_s * input.right.velocity_rad_s) < 0.0f) ?
        (fabsf(input.left.velocity_rad_s) +
         fabsf(input.right.velocity_rad_s)) : 0.0f;
    debug.gyro_energy_dps = fabsf(input.imu.gyro_dps[0]) +
                            fabsf(input.imu.gyro_dps[1]) +
                            fabsf(input.imu.gyro_dps[2]);
    debug.left_osc_torque_nm = left_torque_nm;
    debug.right_osc_torque_nm = right_torque_nm;
    debug.left_final_torque_nm = 0.0f;
    debug.right_final_torque_nm = 0.0f;

    walk_threshold = s_board_test_aosc_controller.params.walk_threshold;
    confidence = (walk_threshold > 0.0f) ?
                 (s_board_test_aosc_controller.Lp_Rp / walk_threshold) : 0.0f;
    debug.confidence = HipExo_BoardTest_Clamp(confidence, 0.0f, 1.0f);

    amplitude_ref = s_board_test_aosc_controller.params.amplitude_ref_nm;
    debug.walk_ramp = (amplitude_ref > 0.0f) ?
                      (s_board_test_aosc_controller.current_amplitude /
                       amplitude_ref) : 0.0f;
    debug.walk_ramp = HipExo_BoardTest_Clamp(debug.walk_ramp, 0.0f, 1.0f);

    memset(&output, 0, sizeof(output));
    output.left_torque_nm = left_torque_nm;
    output.right_torque_nm = right_torque_nm;
    output.left_phase = s_board_test_aosc_controller.left_osc.phase;
    output.right_phase = s_board_test_aosc_controller.right_osc.phase;
    output.frequency_hz = s_board_test_aosc_controller.estimated_freq;
    output.walk_confidence = debug.confidence;
    output.motion_state =
        (s_board_test_aosc_controller.walk_state == WALK_STATE_STOPPED) ?
        HIP_EXO_MOTION_NON_WALK : HIP_EXO_MOTION_WALK;
    output.active_algorithm = HIP_EXO_ALGO_COUPLED_ADAPTIVE;

    HipExo_BoardTest_UpdateAoscSnapshot(&input,
                                        &output,
                                        &debug,
                                        left_torque_nm,
                                        right_torque_nm);
}

/* 上机测试主循环入口。
 * 输入：无。
 * 输出：正常情况下不返回。
 * 启动条件：
 *   Core/Src/main.c 中 HIP_EXO_BOARD_TEST_ENABLE == 1U 时，main() 会调用该函数。
 * 主流程：
 *   1. 清空测试状态、零点、错误标志和调试快照；
 *   2. 从正式控制配置复制一份参数，再用测试配置覆盖算法、周期和测试限幅；
 *   3. 初始化测试用 HipExoControl_Handle；
 *   4. 按测试周期循环，根据 g_hip_exo_board_test_config.mode 分发到具体测试函数；
 *   5. 若进入 FAULT 阶段，则立即失能电机。
 */
void HipExo_BoardTest_main(void)
{
    HipExoControl_Config control_config;
    HipExoControl_Config dec_control_config;
    HipExoControl_Config coup_control_config;
    uint32_t last_tick;
    uint32_t control_period_ms;

    memset(&s_board_test_snapshot, 0, sizeof(s_board_test_snapshot));
    s_board_test_active = 1U;
    s_board_test_aosc_initialized = 0U;
    s_board_test_stage = HIP_EXO_BOARD_TEST_STAGE_BOOT;
    s_board_test_error_flags = 0U;
    s_board_test_motor_enabled = 0U;
    HipExo_BoardTest_ClearZeroCalibration();
    s_board_test_start_tick = HAL_GetTick();
    s_board_test_last_enable_try_tick = s_board_test_start_tick;

    control_config = g_hip_exo_control_config;
    control_config.algorithm = g_hip_exo_board_test_config.algorithm;
    if (g_hip_exo_board_test_config.control_period_s > 0.0f)
    {
        control_config.control_period_s = g_hip_exo_board_test_config.control_period_s;
    }
    if (g_hip_exo_board_test_config.test_torque_limit_nm > 0.0f)
    {
        control_config.torque_limit_nm =
            HipExo_BoardTest_Clamp(control_config.torque_limit_nm,
                                   0.0f,
                                   g_hip_exo_board_test_config.test_torque_limit_nm);
    }

    dec_control_config = control_config;
    dec_control_config.algorithm = HIP_EXO_ALGO_DECOUPLED_SIMPLE;
    coup_control_config = control_config;
    coup_control_config.algorithm = HIP_EXO_ALGO_COUPLED_ADAPTIVE;

    HipExoControl_Init(&s_board_test_handle, &control_config);
    HipExoControl_Init(&s_board_test_dec_handle, &dec_control_config);
    HipExoControl_Init(&s_board_test_coup_handle, &coup_control_config);
    AOSC_PaperOsc_Init(&s_board_test_aosc_controller,
                       &g_hip_exo_aosc_config.oscillator,
                       HipExo_BoardTest_AoscControlFreqHz());
    DtManager_Init(&s_board_test_aosc_dt_manager,
                   HipExo_BoardTest_AoscControlFreqHz());
    s_board_test_aosc_initialized = 1U;

    control_period_ms = HipExo_BoardTest_ControlPeriodMs();
    last_tick = HAL_GetTick();

    while (1)
    {
        const uint32_t now = HAL_GetTick();

        if ((now - last_tick) >= control_period_ms)
        {
            last_tick += control_period_ms;
            if ((now - last_tick) >= control_period_ms)
            {
                last_tick = now;
            }

            switch (g_hip_exo_board_test_config.mode)
            {
            case HIP_EXO_BOARD_TEST_OBSERVE_FEEDBACK:
                HipExo_BoardTest_RunObserve(now);
                break;

            case HIP_EXO_BOARD_TEST_SYNTHETIC_ALGORITHM:
                HipExo_BoardTest_RunSynthetic(now);
                break;

            case HIP_EXO_BOARD_TEST_ZERO_CALIBRATION:
                HipExo_BoardTest_RunZeroCalibration(now);
                break;

            case HIP_EXO_BOARD_TEST_ENABLE_ZERO_TORQUE:
                HipExo_BoardTest_RunEnableZeroTorque(now);
                break;

            case HIP_EXO_BOARD_TEST_FIXED_TORQUE_PULSE:
                HipExo_BoardTest_RunFixedTorquePulse(now);
                break;

            case HIP_EXO_BOARD_TEST_ALGORITHM_DRY_RUN:
                HipExo_BoardTest_RunAlgorithm(now, 0U);
                break;

            case HIP_EXO_BOARD_TEST_ALGORITHM_LOW_TORQUE:
                HipExo_BoardTest_RunAlgorithm(now, 1U);
                break;

            case HIP_EXO_BOARD_TEST_GAIT_ALGO_LOG:
                HipExo_BoardTest_RunGaitAlgoLog(now);
                break;

            case HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG:
                HipExo_BoardTest_RunAoscDryRunLog(now);
                break;

            default:
                HipExo_BoardTest_RunObserve(now);
                break;
            }

            if (s_board_test_stage == HIP_EXO_BOARD_TEST_STAGE_FAULT)
            {
                HipExo_BoardTest_DisableMotors();
            }
        }
    }
}

/* 查询上机测试是否处于运行状态。
 * 输入：无。
 * 输出：
 *   1 表示 HipExo_BoardTest_main() 已经启动；0 表示未启动测试主循环。
 */
uint8_t HipExo_BoardTest_IsActive(void)
{
    return s_board_test_active;
}

/* 复制当前测试模式调试快照。
 * 输入：
 *   snapshot：调用者提供的结构体指针。
 * 输出：
 *   1 表示成功复制；0 表示 snapshot 为空或测试模式未启动。
 * 用途：
 *   User_main.c 的 HipExo_Debug_GetSnapshot() 会先调用该函数，
 *   这样 VOFA+ 在测试模式下能看到测试专用状态和错误标志。
 */
uint8_t HipExo_BoardTest_GetSnapshot(HipExoControl_DebugSnapshot *snapshot)
{
    if ((snapshot == 0) || (s_board_test_active == 0U))
    {
        return 0U;
    }

    /* 写侧发布快照时会短暂关中断，因此 VOFA+ 读侧可以直接复制。 */
    *snapshot = s_board_test_snapshot;
    return 1U;
}
