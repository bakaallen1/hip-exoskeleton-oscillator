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
 *  46 固件版本号（固定52.0），47/48 左右原始Hopf相位_rad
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
void Vofa_Info_Task(uint16_t dT_ms)
{
    HipExoControl_DebugSnapshot debug;

    (void)dT_ms;
    memset(&debug, 0, sizeof(debug));
    HipExo_Debug_GetSnapshot(&debug);
    memset(s_vofa_channel, 0, sizeof(s_vofa_channel));

    s_vofa_channel[0] = (float)HAL_GetTick() * 0.001f;
    s_vofa_channel[1] = debug.input.left.angle_rad;
    s_vofa_channel[2] = debug.input.right.angle_rad;
    s_vofa_channel[3] = debug.input.left.velocity_rad_s;
    s_vofa_channel[4] = debug.input.right.velocity_rad_s;
    s_vofa_channel[5] = debug.input.left.torque_nm;
    s_vofa_channel[6] = debug.input.right.torque_nm;
    s_vofa_channel[7] = User_Motor_Data.left.current;
    s_vofa_channel[8] = User_Motor_Data.right.current;
    s_vofa_channel[9] = debug.aosc.left_velocity_teaching;
    s_vofa_channel[10] = debug.aosc.right_velocity_teaching;
    s_vofa_channel[11] = (float)debug.zero_calibrated;
    s_vofa_channel[12] = (float)debug.motor_power_ready;
    s_vofa_channel[13] = (float)debug.left_motor_power;
    s_vofa_channel[14] = (float)debug.right_motor_power;
    s_vofa_channel[15] = (float)debug.left_motor_mode;
    s_vofa_channel[16] = (float)debug.right_motor_mode;
    s_vofa_channel[17] = (float)debug.motor_feedback_ready;
    s_vofa_channel[18] = (float)debug.motor_enabled;
    s_vofa_channel[19] = (float)debug.assist_requested;
    s_vofa_channel[20] = (float)debug.motor_key_event_count;
    s_vofa_channel[21] = debug.left_zero_rad;
    s_vofa_channel[22] = debug.right_zero_rad;

    if ((debug.board_test_active != 0U) &&
        (debug.board_test_mode == (uint8_t)HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG))
    {
        /* 耦合振荡器干跑专用通道：不使能电机，只记录理论计算结果。 */
        s_vofa_channel[0] = (float)HAL_GetTick() * 0.001f;
        s_vofa_channel[1] = debug.input.left.angle_rad;
        s_vofa_channel[2] = debug.input.right.angle_rad;
        s_vofa_channel[3] = debug.input.left.velocity_rad_s;
        s_vofa_channel[4] = debug.input.right.velocity_rad_s;
        s_vofa_channel[5] = User_Motor_Data.left.torque;
        s_vofa_channel[6] = User_Motor_Data.right.torque;
        s_vofa_channel[7] = User_Motor_Data.left.current;
        s_vofa_channel[8] = User_Motor_Data.right.current;
        s_vofa_channel[9] = debug.input.imu.roll_deg;
        s_vofa_channel[10] = debug.input.imu.pitch_deg;
        s_vofa_channel[11] = debug.input.imu.yaw_deg;
        s_vofa_channel[12] = debug.input.imu.gyro_dps[0];
        s_vofa_channel[13] = debug.input.imu.gyro_dps[1];
        s_vofa_channel[14] = debug.input.imu.gyro_dps[2];
        s_vofa_channel[15] = debug.input.imu.acc_g[0];
        s_vofa_channel[16] = debug.input.imu.acc_g[1];
        s_vofa_channel[17] = debug.input.imu.acc_g[2];
        s_vofa_channel[18] = (float)debug.zero_calibrated;
        s_vofa_channel[19] = (float)debug.imu_zero_calibrated;
        s_vofa_channel[20] = (float)debug.motor_power_ready;
        s_vofa_channel[21] = (float)debug.left_motor_power;
        s_vofa_channel[22] = (float)debug.right_motor_power;
        s_vofa_channel[23] = (float)debug.left_motor_mode;
        s_vofa_channel[24] = (float)debug.right_motor_mode;
        s_vofa_channel[25] = (float)debug.motor_feedback_ready;
        s_vofa_channel[26] = (float)debug.motor_enabled;
        s_vofa_channel[27] = (float)debug.board_test_error_flags;
        s_vofa_channel[28] = (float)debug.board_test_stage;
        s_vofa_channel[29] = (float)debug.board_test_mode;
        s_vofa_channel[30] = (float)debug.aosc.walk_state;
        s_vofa_channel[31] = debug.aosc.Lp_Rp_raw;
        s_vofa_channel[32] = debug.aosc.Lp_Rp;
        s_vofa_channel[33] = debug.aosc.current_amplitude;
        s_vofa_channel[34] = debug.debug.walk_ramp;
        s_vofa_channel[35] = debug.aosc.statetimer1;
        s_vofa_channel[36] = debug.aosc.statetimer2;
        s_vofa_channel[37] = debug.aosc.left_osc.phase;
        s_vofa_channel[38] = debug.aosc.right_osc.phase;
        s_vofa_channel[39] = debug.aosc.left_osc.frequency / AOSC_TWO_PI;
        s_vofa_channel[40] = debug.aosc.right_osc.frequency / AOSC_TWO_PI;
        s_vofa_channel[41] = debug.aosc.estimated_freq;
        s_vofa_channel[42] = debug.aosc.debug_rL;
        s_vofa_channel[43] = debug.aosc.debug_rR;
        s_vofa_channel[44] = debug.aosc.u_left;
        s_vofa_channel[45] = debug.aosc.u_right;
        s_vofa_channel[46] = debug.aosc_left_torque_nm;
        s_vofa_channel[47] = debug.aosc_right_torque_nm;
        s_vofa_channel[48] = debug.sent_left_torque_nm;
        s_vofa_channel[49] = debug.sent_right_torque_nm;
    }
    else if (debug.board_test_active != 0U)
    {
        /* 测试模式保留现有测试模块的主要输出。 */
        s_vofa_channel[23] = (float)debug.board_test_stage;
        s_vofa_channel[24] = debug.output.walk_confidence;
        s_vofa_channel[25] = debug.debug.confidence;
        s_vofa_channel[26] = debug.output.left_phase;
        s_vofa_channel[27] = debug.output.right_phase;
        s_vofa_channel[39] = debug.debug.walk_ramp;
        s_vofa_channel[40] = debug.output.left_torque_nm;
        s_vofa_channel[41] = debug.output.right_torque_nm;
        s_vofa_channel[42] = debug.output.left_torque_nm;
        s_vofa_channel[43] = debug.output.right_torque_nm;
        s_vofa_channel[46] = (float)debug.board_test_error_flags;
        s_vofa_channel[47] = (float)debug.board_test_mode;
    }
    else
    {
        const uint8_t coupled =
            (debug.output.active_algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE) ?
            1U : 0U;
        const float gyro_energy =
            ((debug.raw_imu_gyro_dps[0] - debug.imu_gyro_zero_dps[0]) >= 0.0f ?
             (debug.raw_imu_gyro_dps[0] - debug.imu_gyro_zero_dps[0]) :
             -(debug.raw_imu_gyro_dps[0] - debug.imu_gyro_zero_dps[0])) +
            ((debug.raw_imu_gyro_dps[1] - debug.imu_gyro_zero_dps[1]) >= 0.0f ?
             (debug.raw_imu_gyro_dps[1] - debug.imu_gyro_zero_dps[1]) :
             -(debug.raw_imu_gyro_dps[1] - debug.imu_gyro_zero_dps[1])) +
            ((debug.raw_imu_gyro_dps[2] - debug.imu_gyro_zero_dps[2]) >= 0.0f ?
             (debug.raw_imu_gyro_dps[2] - debug.imu_gyro_zero_dps[2]) :
             -(debug.raw_imu_gyro_dps[2] - debug.imu_gyro_zero_dps[2]));

        s_vofa_channel[23] = (float)debug.output.active_algorithm;
        s_vofa_channel[24] = (float)debug.start_stop_output.state;
        s_vofa_channel[25] = (float)debug.start_stop_output.stop_reason;
        s_vofa_channel[26] = debug.start_stop_output.assist_scale;
        s_vofa_channel[27] = debug.start_stop_debug.speed_rms_rad_s;
        s_vofa_channel[28] = debug.start_stop_debug.velocity_correlation;
        s_vofa_channel[29] = debug.start_stop_debug.common_diff_ratio;
        s_vofa_channel[30] = (coupled != 0U) ?
                             debug.aosc.left_osc.phase :
                             debug.debug.dec_left_phase_rad;
        s_vofa_channel[31] = (coupled != 0U) ?
                             debug.aosc.right_osc.phase :
                             debug.debug.dec_right_phase_rad;
        s_vofa_channel[32] = (coupled != 0U) ?
                             debug.aosc.estimated_freq :
                             debug.output.frequency_hz;
        s_vofa_channel[33] = debug.diagnostic_left_candidate_nm;
        s_vofa_channel[34] = debug.diagnostic_right_candidate_nm;
        s_vofa_channel[35] = debug.start_stop_debug.bilateral_balance;
        s_vofa_channel[36] = debug.start_stop_debug.left_speed_rms_rad_s;
        s_vofa_channel[37] = debug.start_stop_debug.right_speed_rms_rad_s;
        s_vofa_channel[38] = debug.start_stop_debug.pre_release_progress;
        s_vofa_channel[39] =
            (float)debug.start_stop_debug.common_mode_shape;
        s_vofa_channel[40] =
            (float)debug.start_stop_debug.unilateral_shape;
        s_vofa_channel[41] =
            (float)debug.start_stop_debug.imu_dropout_shape;
        s_vofa_channel[42] = debug.sent_left_human_torque_nm;
        s_vofa_channel[43] = debug.sent_right_human_torque_nm;
        s_vofa_channel[44] = debug.start_stop_debug.imu_envelope_dps;
        s_vofa_channel[45] = gyro_energy;
        s_vofa_channel[46] = 52.0f;
        s_vofa_channel[47] = (coupled != 0U) ?
                             debug.aosc.debug_left_raw_phase : 0.0f;
        s_vofa_channel[48] = (coupled != 0U) ?
                             debug.aosc.debug_right_raw_phase : 0.0f;
        s_vofa_channel[49] = (coupled != 0U) ?
                             debug.aosc.phase_error_rad : 0.0f;
        s_vofa_channel[50] = (coupled != 0U) ?
                             debug.aosc.phase_correction_rad_s : 0.0f;
        s_vofa_channel[51] = (coupled != 0U) ?
                             debug.aosc.differential_motion_radius : 0.0f;
        s_vofa_channel[52] = (coupled != 0U) ?
                             (float)debug.aosc.numeric_fault_count : 0.0f;
        s_vofa_channel[53] =
            (float)debug.start_stop_debug.phase_motion_lost_shape;
        s_vofa_channel[54] =
            (float)debug.start_stop_debug.self_oscillation_shape;
        s_vofa_channel[55] =
            debug.start_stop_debug.self_oscillation_progress;
        s_vofa_channel[56] = (float)debug.assist_level;
        s_vofa_channel[57] = debug.assist_level_scale;
        s_vofa_channel[58] =
            (float)debug.start_stop_debug.start_activity;
        s_vofa_channel[59] =
            (float)debug.start_stop_debug.gait_established;
        s_vofa_channel[60] = debug.start_stop_debug.early_stop_progress;
        s_vofa_channel[61] = (float)debug.left_motor_assist_setting;
        s_vofa_channel[62] = (float)debug.right_motor_assist_setting;
        s_vofa_channel[63] = (float)debug.assist_level_change_count;
        s_vofa_channel[64] = (float)debug.assist_ui_state;
        s_vofa_channel[65] = (float)debug.main_led_state;
    }

    if ((debug.board_test_active != 0U) &&
        (debug.board_test_mode != (uint8_t)HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG))
    {
        s_vofa_channel[48] = (float)debug.left_feedback_age_ms;
        s_vofa_channel[49] = (float)debug.right_feedback_age_ms;
    }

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
