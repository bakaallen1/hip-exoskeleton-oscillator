/**
  ******************************************************************************
  * @file           : Vofa_Info.c
  * @brief          : 振荡器与启停控制的 VOFA+ JustFloat 调试输出。
  ******************************************************************************
  */

#include "Vofa_Info.h"

#include "HipExo_BoardTest.h"
#include "Sys.h"
#include "User_Data.h"
#include "User_main.h"

#include <string.h>

/* 调试帧前段为传感器与电机通道，中段为控制状态与挡位信息，
 * 末段（66 起）为帧计数器和 IMU 六轴，供上位机检查丢帧和做步态预测。 */
#define VOFA_INFO_CH_COUNT 75U
#define VOFA_INFO_COUNTER_MASK 0xFFFFFFU   /* float 在 2^24 以内可精确表示整数 */

static float s_vofa_channel[VOFA_INFO_CH_COUNT];
static uint32_t s_vofa_frame_count = 0U;

/* 周期发送一帧 VOFA+ JustFloat 数据。
 *
 * 通用通道定义：
 *  0 时间_s
 *  1/2 左右髋角_rad（已减软件零点，已统一左右人体坐标）
 *  3/4 左右髋角速度_rad_s（已统一左右人体坐标）
 *  5/6 左右电机反馈力矩_Nm（已统一到人体坐标）
 *  7/8 左右电机反馈电流_A
 *  9/10 左右Aosc低通后的髋角速度教学信号_rad_s
 *  11 软件零点完成，12 左右 power 是否都为1
 *  13/14 左右 power，15/16 左右 mode
 *  17 反馈有效，18 电机已使能，19 主控助力请求
 *  20 按键事件累计次数，21/22 左右软件零点_rad
 *
 * 正常助力模式下，两种振荡器统一使用以下通道：
 *  23 算法(0解耦/1耦合)，24 整段启停状态，25 停止原因，26 整段助力系数
 *  27 双髋速度RMS，28 左右速度相关系数，29 共模/差模比
 *  30/31 左右振荡器相位_rad，32 平均频率_Hz
 *  33/34 StartStop接管前的左右候选力矩_Nm（人体坐标）
 *  35 双侧运动平衡度，36/37 左右速度RMS，38 预卸力进度_0~1
 *  39/40/41 共模/单腿/IMU掉落标志
 *  42/43 实际下发左右力矩_Nm（人体坐标，和3/4速度可直接相乘）
 *  44 IMU角速度包络_dps，45 IMU三轴角速度原始绝对值和_dps
 *  46 固件版本号（固定53.0），47/48 左右原始Hopf相位_rad
 *  49 命令相位误差_rad，50 相位修正速率_rad_s，51 差模运动半径_rad
 *  52 振荡器数值失效累计次数，53 差模运动丢失标志
 *  54 自激振荡组合标志，55 自激振荡确认进度_0~1
 *  56/57 当前挡位/倍率，58 起步动作采集（含停后快速重启）
 *  59 本轮正常步态已建立，60 PLL追赶早停确认进度_0~1
 *  61/62 左右电驱挡位回报，63 换挡计数，64 UI状态，65主板灯状态
 *
 * 所有模式（含板测和干跑）末尾统一追加：
 *  66 帧计数器（本任务每调用一次加1，发送失败也计数，按 2^24 回绕）
 *  67 用户串口发送失败累计次数，68 IMU 数据更新计数器
 *  69/70/71 主IMU加速度 x/y/z_g（机体坐标，已做安装矩阵和比例零偏补偿）
 *  72/73/74 主IMU角速度 x/y/z_dps（机体坐标，已扣动态零偏，未扣站立零点）
 */
void Vofa_Info_Fill(const HipExoControl_DebugSnapshot *debug, float *ch)
{
    memset(ch, 0, 66U * sizeof(float));

    ch[0] = (float)HAL_GetTick() * 0.001f;
    ch[1] = debug->input.left.angle_rad;
    ch[2] = debug->input.right.angle_rad;
    ch[3] = debug->input.left.velocity_rad_s;
    ch[4] = debug->input.right.velocity_rad_s;
    ch[5] = debug->input.left.torque_nm;
    ch[6] = debug->input.right.torque_nm;
    ch[7] = User_Motor_Data.left.current;
    ch[8] = User_Motor_Data.right.current;
    ch[9] = debug->aosc.left_velocity_teaching;
    ch[10] = debug->aosc.right_velocity_teaching;
    ch[11] = (float)debug->zero_calibrated;
    ch[12] = (float)debug->motor_power_ready;
    ch[13] = (float)debug->left_motor_power;
    ch[14] = (float)debug->right_motor_power;
    ch[15] = (float)debug->left_motor_mode;
    ch[16] = (float)debug->right_motor_mode;
    ch[17] = (float)debug->motor_feedback_ready;
    ch[18] = (float)debug->motor_enabled;
    ch[19] = (float)debug->assist_requested;
    ch[20] = (float)debug->motor_key_event_count;
    ch[21] = debug->left_zero_rad;
    ch[22] = debug->right_zero_rad;

    if ((debug->board_test_active != 0U) &&
        (debug->board_test_mode == (uint8_t)HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG))
    {
        /* 耦合振荡器干跑专用通道：不使能电机，只记录理论计算结果。 */
        ch[0] = (float)HAL_GetTick() * 0.001f;
        ch[1] = debug->input.left.angle_rad;
        ch[2] = debug->input.right.angle_rad;
        ch[3] = debug->input.left.velocity_rad_s;
        ch[4] = debug->input.right.velocity_rad_s;
        ch[5] = User_Motor_Data.left.torque;
        ch[6] = User_Motor_Data.right.torque;
        ch[7] = User_Motor_Data.left.current;
        ch[8] = User_Motor_Data.right.current;
        ch[9] = debug->input.imu.roll_deg;
        ch[10] = debug->input.imu.pitch_deg;
        ch[11] = debug->input.imu.yaw_deg;
        ch[12] = debug->input.imu.gyro_dps[0];
        ch[13] = debug->input.imu.gyro_dps[1];
        ch[14] = debug->input.imu.gyro_dps[2];
        ch[15] = debug->input.imu.acc_g[0];
        ch[16] = debug->input.imu.acc_g[1];
        ch[17] = debug->input.imu.acc_g[2];
        ch[18] = (float)debug->zero_calibrated;
        ch[19] = (float)debug->imu_zero_calibrated;
        ch[20] = (float)debug->motor_power_ready;
        ch[21] = (float)debug->left_motor_power;
        ch[22] = (float)debug->right_motor_power;
        ch[23] = (float)debug->left_motor_mode;
        ch[24] = (float)debug->right_motor_mode;
        ch[25] = (float)debug->motor_feedback_ready;
        ch[26] = (float)debug->motor_enabled;
        ch[27] = (float)debug->board_test_error_flags;
        ch[28] = (float)debug->board_test_stage;
        ch[29] = (float)debug->board_test_mode;
        ch[30] = (float)debug->aosc.walk_state;
        ch[31] = debug->aosc.Lp_Rp_raw;
        ch[32] = debug->aosc.Lp_Rp;
        ch[33] = debug->aosc.current_amplitude;
        ch[34] = debug->debug.walk_ramp;
        ch[35] = debug->aosc.statetimer1;
        ch[36] = debug->aosc.statetimer2;
        ch[37] = debug->aosc.left_osc.phase;
        ch[38] = debug->aosc.right_osc.phase;
        ch[39] = debug->aosc.left_osc.frequency / AOSC_TWO_PI;
        ch[40] = debug->aosc.right_osc.frequency / AOSC_TWO_PI;
        ch[41] = debug->aosc.estimated_freq;
        ch[42] = debug->aosc.debug_rL;
        ch[43] = debug->aosc.debug_rR;
        ch[44] = debug->aosc.u_left;
        ch[45] = debug->aosc.u_right;
        ch[46] = debug->aosc_left_torque_nm;
        ch[47] = debug->aosc_right_torque_nm;
        ch[48] = debug->sent_left_torque_nm;
        ch[49] = debug->sent_right_torque_nm;
    }
    else if (debug->board_test_active != 0U)
    {
        /* 测试模式保留现有测试模块的主要输出。 */
        ch[23] = (float)debug->board_test_stage;
        ch[24] = debug->output.walk_confidence;
        ch[25] = debug->debug.confidence;
        ch[26] = debug->output.left_phase;
        ch[27] = debug->output.right_phase;
        ch[39] = debug->debug.walk_ramp;
        ch[40] = debug->output.left_torque_nm;
        ch[41] = debug->output.right_torque_nm;
        ch[42] = debug->output.left_torque_nm;
        ch[43] = debug->output.right_torque_nm;
        ch[46] = (float)debug->board_test_error_flags;
        ch[47] = (float)debug->board_test_mode;
    }
    else
    {
        const uint8_t coupled =
            (debug->output.active_algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE) ?
            1U : 0U;
        const float gyro_energy =
            ((debug->raw_imu_gyro_dps[0] - debug->imu_gyro_zero_dps[0]) >= 0.0f ?
             (debug->raw_imu_gyro_dps[0] - debug->imu_gyro_zero_dps[0]) :
             -(debug->raw_imu_gyro_dps[0] - debug->imu_gyro_zero_dps[0])) +
            ((debug->raw_imu_gyro_dps[1] - debug->imu_gyro_zero_dps[1]) >= 0.0f ?
             (debug->raw_imu_gyro_dps[1] - debug->imu_gyro_zero_dps[1]) :
             -(debug->raw_imu_gyro_dps[1] - debug->imu_gyro_zero_dps[1])) +
            ((debug->raw_imu_gyro_dps[2] - debug->imu_gyro_zero_dps[2]) >= 0.0f ?
             (debug->raw_imu_gyro_dps[2] - debug->imu_gyro_zero_dps[2]) :
             -(debug->raw_imu_gyro_dps[2] - debug->imu_gyro_zero_dps[2]));

        ch[23] = (float)debug->output.active_algorithm;
        ch[24] = (float)debug->start_stop_output.state;
        ch[25] = (float)debug->start_stop_output.stop_reason;
        ch[26] = debug->start_stop_output.assist_scale;
        ch[27] = debug->start_stop_debug.speed_rms_rad_s;
        ch[28] = debug->start_stop_debug.velocity_correlation;
        ch[29] = debug->start_stop_debug.common_diff_ratio;
        ch[30] = (coupled != 0U) ?
                             debug->aosc.left_osc.phase :
                             debug->debug.dec_left_phase_rad;
        ch[31] = (coupled != 0U) ?
                             debug->aosc.right_osc.phase :
                             debug->debug.dec_right_phase_rad;
        ch[32] = (coupled != 0U) ?
                             debug->aosc.estimated_freq :
                             debug->output.frequency_hz;
        ch[33] = debug->diagnostic_left_candidate_nm;
        ch[34] = debug->diagnostic_right_candidate_nm;
        ch[35] = debug->start_stop_debug.bilateral_balance;
        ch[36] = debug->start_stop_debug.left_speed_rms_rad_s;
        ch[37] = debug->start_stop_debug.right_speed_rms_rad_s;
        ch[38] = debug->start_stop_debug.pre_release_progress;
        ch[39] =
            (float)debug->start_stop_debug.common_mode_shape;
        ch[40] =
            (float)debug->start_stop_debug.unilateral_shape;
        ch[41] =
            (float)debug->start_stop_debug.imu_dropout_shape;
        ch[42] = debug->sent_left_human_torque_nm;
        ch[43] = debug->sent_right_human_torque_nm;
        ch[44] = debug->start_stop_debug.imu_envelope_dps;
        ch[45] = gyro_energy;
        ch[46] = 53.0f;
        ch[47] = (coupled != 0U) ?
                             debug->aosc.debug_left_raw_phase : 0.0f;
        ch[48] = (coupled != 0U) ?
                             debug->aosc.debug_right_raw_phase : 0.0f;
        ch[49] = (coupled != 0U) ?
                             debug->aosc.phase_error_rad : 0.0f;
        ch[50] = (coupled != 0U) ?
                             debug->aosc.phase_correction_rad_s : 0.0f;
        ch[51] = (coupled != 0U) ?
                             debug->aosc.differential_motion_radius : 0.0f;
        ch[52] = (coupled != 0U) ?
                             (float)debug->aosc.numeric_fault_count : 0.0f;
        ch[53] =
            (float)debug->start_stop_debug.phase_motion_lost_shape;
        ch[54] =
            (float)debug->start_stop_debug.self_oscillation_shape;
        ch[55] =
            debug->start_stop_debug.self_oscillation_progress;
        ch[56] = (float)debug->assist_level;
        ch[57] = debug->assist_level_scale;
        ch[58] =
            (float)debug->start_stop_debug.start_activity;
        ch[59] =
            (float)debug->start_stop_debug.gait_established;
        ch[60] = debug->start_stop_debug.early_stop_progress;
        ch[61] = (float)debug->left_motor_assist_setting;
        ch[62] = (float)debug->right_motor_assist_setting;
        ch[63] = (float)debug->assist_level_change_count;
        ch[64] = (float)debug->assist_ui_state;
        ch[65] = (float)debug->main_led_state;
    }

    if ((debug->board_test_active != 0U) &&
        (debug->board_test_mode != (uint8_t)HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG))
    {
        ch[48] = (float)debug->left_feedback_age_ms;
        ch[49] = (float)debug->right_feedback_age_ms;
    }
}

void Vofa_Info_Task(uint16_t dT_ms)
{
    HipExoControl_DebugSnapshot debug;

    (void)dT_ms;
    memset(&debug, 0, sizeof(debug));
    HipExo_Debug_GetSnapshot(&debug);
    memset(s_vofa_channel, 0, sizeof(s_vofa_channel));
    Vofa_Info_Fill(&debug, s_vofa_channel);

    s_vofa_frame_count++;
    s_vofa_channel[66] = (float)(s_vofa_frame_count & VOFA_INFO_COUNTER_MASK);
    s_vofa_channel[67] = (float)(sys_err.User_UART_tx_err_cnt & VOFA_INFO_COUNTER_MASK);
    {
        /* IMU 任务优先级较低、可能被本任务打断，短暂关中断以取到同一次更新的三轴值。 */
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        s_vofa_channel[68] = (float)(User_IMU_Update_Count & VOFA_INFO_COUNTER_MASK);
        s_vofa_channel[69] = User_IMU_Data.user_acc.x;
        s_vofa_channel[70] = User_IMU_Data.user_acc.y;
        s_vofa_channel[71] = User_IMU_Data.user_acc.z;
        s_vofa_channel[72] = User_IMU_Data.user_gyro.x;
        s_vofa_channel[73] = User_IMU_Data.user_gyro.y;
        s_vofa_channel[74] = User_IMU_Data.user_gyro.z;
        __set_PRIMASK(primask);
    }

    if (User_UART_Send(s_vofa_channel, VOFA_INFO_CH_COUNT) < 0)
    {
        sys_err.Vofa_Info_tx_err_cnt++;
    }
}
