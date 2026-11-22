/**
  ******************************************************************************
  * @file    HipExoApp.h
  * @brief   髋关节外骨骼应用层接口与配置。
  ******************************************************************************
  */

#ifndef HIP_EXO_APP_H
#define HIP_EXO_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "Aosc.h"
#include "HipExoAssistUi.h"
#include "HipExoControl.h"
#include "HipExoStartStop.h"
#include "User_Data.h"

/* 主控读取电驱 power 下降边沿后，对助力请求进行翻转。
 * 这里不改电驱程序，只使用当前 H5 例程提供的 FDCAN 电机状态和命令接口。
 */
typedef struct
{
    uint8_t enable_on_boot;
    uint8_t motor_key_switch_enable;
    uint32_t motor_key_event_lockout_ms;
    uint32_t motor_power_restore_retry_ms;
} HipExoAssistSwitch_Config;

/* 耦合自适应振荡器的运行参数。具体值集中在 Core/Src/main.c。 */
typedef struct
{
    PaperOscillatorParams oscillator;

    float control_period_s;                 /* 主循环控制周期，单位 s。 */
    float motor_feedback_timeout_ms;       /* 电机反馈超时保护，单位 ms。 */
    uint32_t motor_enable_retry_ms;        /* 使能失败后的重试周期，单位 ms。 */
    uint32_t motor_enable_command_interval_ms; /* 左右使能命令之间的等待，单位 ms。 */

    uint32_t zero_calibration_settle_ms;   /* 站立稳定等待时间，单位 ms。 */
    uint16_t zero_calibration_sample_count; /* 软件零点平均采样数。 */
    uint32_t zero_calibration_sample_interval_ms; /* 零点样本间隔，单位 ms。 */

    float torque_limit_nm;                  /* 算法原始输出的限幅，单位 Nm。 */
    float mit_command_gain;                 /* 算法力矩到实际 MIT 指令的统一增益。 */
    float mit_motor_torque_limit_nm;        /* 写入 MIT 帧前的最终硬限幅，单位 Nm。 */
    float mit_torque_slew_rate_nm_s;        /* MIT 指令最大变化率，单位 Nm/s；0 表示关闭。 */
    float left_torque_sign;                 /* 左电机发送方向符号。 */
    float right_torque_sign;                /* 右电机发送方向符号，镜像安装通常为 -1。 */
    uint8_t diagnostic_mode;                /* 0正式；1无力矩干跑；2周期卸力；3双模能量熔断。 */
} HipExoAosc_Config;

/* VOFA+ 与板级测试共用的调试快照。 */
typedef struct
{
    /* 兼容现有上机测试模块的字段。 */
    HipExoControl_Input input;
    HipExoControl_Output output;
    HipExoControl_DebugInfo debug;
    HipExoControl_Output decoupled_output;
    HipExoControl_Output coupled_output;
    HipExoControl_DebugInfo decoupled_debug;
    HipExoControl_DebugInfo coupled_debug;

    float left_zero_rad;
    float right_zero_rad;
    float imu_roll_zero_deg;
    float imu_pitch_zero_deg;
    float imu_yaw_zero_deg;
    float imu_gyro_zero_dps[3];
    float raw_imu_roll_deg;
    float raw_imu_pitch_deg;
    float raw_imu_yaw_deg;
    float raw_imu_gyro_dps[3];

    uint32_t left_feedback_age_ms;
    uint32_t right_feedback_age_ms;
    uint8_t zero_calibrated;
    uint8_t imu_zero_calibrated;
    uint8_t left_motor_power;
    uint8_t right_motor_power;
    uint8_t left_motor_mode;
    uint8_t right_motor_mode;
    uint8_t motor_power_ready;
    uint8_t motor_enabled;
    uint8_t motor_feedback_ready;
    uint8_t assist_requested;
    uint8_t motor_key_switch_enable;
    uint32_t motor_key_event_count;
    uint32_t motor_power_restore_error_count;
    uint8_t assist_level;
    float assist_level_scale;
    uint32_t assist_level_change_count;
    uint16_t left_motor_assist_setting;
    uint16_t right_motor_assist_setting;
    uint8_t assist_ui_state;
    uint8_t main_led_state;
    uint8_t board_test_active;
    uint8_t board_test_mode;
    uint8_t board_test_stage;
    uint8_t dual_algorithm_log_active;
    uint32_t board_test_error_flags;

    /* 耦合自适应振荡器控制数据。 */
    PaperOscillatorController aosc;
    float aosc_left_torque_nm;       /* Aosc 原始左力矩，尚未乘安装方向符号。 */
    float aosc_right_torque_nm;      /* Aosc 原始右力矩，尚未乘安装方向符号。 */
    float sent_left_torque_nm;       /* 实际写入左电驱 MIT 前馈字段的电机端力矩，单位 Nm。 */
    float sent_right_torque_nm;      /* 实际写入右电驱 MIT 前馈字段的电机端力矩，单位 Nm。 */
    float sent_left_human_torque_nm; /* 实际下发左力矩，已统一到人体坐标，单位 Nm。 */
    float sent_right_human_torque_nm;/* 实际下发右力矩，已统一到人体坐标，单位 Nm。 */
    int32_t left_mit_send_result;    /* 最近一次左 MIT 命令返回值。 */
    int32_t right_mit_send_result;   /* 最近一次右 MIT 命令返回值。 */
    uint8_t aosc_initialized;
    uint8_t aosc_control_active;
    uint8_t diagnostic_mode;
    float diagnostic_left_candidate_nm;  /* StartStop 接管前的左候选力矩，人体坐标，单位 Nm。 */
    float diagnostic_right_candidate_nm; /* StartStop 接管前的右候选力矩，人体坐标，单位 Nm。 */

    /* 独立启停状态机数据。 */
    HipExoStartStop_Output start_stop_output;
    HipExoStartStop_Debug start_stop_debug;
} HipExoControl_DebugSnapshot;

extern HipExoControl_Config g_hip_exo_control_config;
extern HipExoAssistSwitch_Config g_hip_exo_assist_switch_config;
extern HipExoAssistUi_Config g_hip_exo_assist_ui_config;
extern HipExoAosc_Config g_hip_exo_aosc_config;
extern HipExoStartStop_Config g_hip_exo_start_stop_config;

/* 运行应用层永久主循环。 */
void HipExoApp_Run(void);

/* 获取应用层或板级测试的最新调试快照。 */
void HipExoApp_GetSnapshot(HipExoControl_DebugSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif
