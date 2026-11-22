#ifndef __HIP_EXO_BOARD_TEST_H__
#define __HIP_EXO_BOARD_TEST_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "User_main.h"
#include <stdint.h>

/* 上机测试模式。
 * 使用方法：
 *   在 Core/Src/main.c 顶部把 HIP_EXO_BOARD_TEST_ENABLE 改为 1U，
 *   再修改 g_hip_exo_board_test_config.mode 选择下面某一种测试。
 * 测试原则：
 *   先只观察，再仿真算法，再零点，再使能零力矩，最后才允许小力矩输出。
 */
typedef enum
{
    HIP_EXO_BOARD_TEST_OBSERVE_FEEDBACK = 0,     /* 只观察电机反馈和 IMU，不使能电机、不输出力矩。 */
    HIP_EXO_BOARD_TEST_SYNTHETIC_ALGORITHM = 1,  /* 软件生成假步态输入，只验证振荡器算法曲线。 */
    HIP_EXO_BOARD_TEST_ZERO_CALIBRATION = 2,     /* 测试开机站立软件零点采样流程。 */
    HIP_EXO_BOARD_TEST_ENABLE_ZERO_TORQUE = 3,   /* 使能电机并持续发送 0 Nm，确认电机不会乱动。 */
    HIP_EXO_BOARD_TEST_FIXED_TORQUE_PULSE = 4,   /* 输出很小的固定正负脉冲，用于检查左右力矩方向。 */
    HIP_EXO_BOARD_TEST_ALGORITHM_DRY_RUN = 5,    /* 真实反馈跑算法，但不把算法力矩发给电机。 */
    HIP_EXO_BOARD_TEST_ALGORITHM_LOW_TORQUE = 6, /* 真实反馈跑算法，并按比例输出低力矩。 */
    HIP_EXO_BOARD_TEST_GAIT_ALGO_LOG = 7,        /* 真实反馈同时跑两套算法，只输出串口诊断，不使能电机、不下发力矩。 */
    HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG = 8      /* 真实反馈+IMU跑耦合 AFO 和力矩计算，只记录数据，不使能电机、不下发力矩。 */
} HipExoBoardTest_Mode;

/* 上机测试阶段。
 * 这些值会进入 VOFA+ 的 board_test_stage 通道，用于判断程序卡在哪一步。
 */
typedef enum
{
    HIP_EXO_BOARD_TEST_STAGE_BOOT = 0,             /* 刚进入测试模式，尚未开始具体测试。 */
    HIP_EXO_BOARD_TEST_STAGE_WAIT_FEEDBACK = 1,    /* 正在等待左右电机有效反馈。 */
    HIP_EXO_BOARD_TEST_STAGE_ZERO_CALIBRATION = 2, /* 正在做开机软件零点采样。 */
    HIP_EXO_BOARD_TEST_STAGE_ENABLE_MOTOR = 3,     /* 正在尝试使能左右电机。 */
    HIP_EXO_BOARD_TEST_STAGE_RUNNING = 4,          /* 当前测试正在运行。 */
    HIP_EXO_BOARD_TEST_STAGE_FAULT = 5             /* 测试故障，程序会停止输出或失能电机。 */
} HipExoBoardTest_Stage;

/* 上机测试参数。
 * 具体数值放在 Core/Src/main.c 顶部的 g_hip_exo_board_test_config 中。
 * 这里仅定义参数结构，便于测试代码读取。
 */
typedef struct
{
    HipExoBoardTest_Mode mode;          /* 当前测试模式，见 HipExoBoardTest_Mode。 */
    HipExoControl_Algorithm algorithm;  /* 算法测试使用哪套振荡器：解耦式或耦合式。 */
    float control_period_s;             /* 测试循环周期，单位 s。为 0 时使用正式控制周期。 */
    float motor_feedback_timeout_ms;    /* 电机反馈超时时间，单位 ms。为 0 时使用正式控制参数。 */
    float zero_calibration_settle_ms;   /* 零点采样前站立等待时间，单位 ms。 */
    uint16_t zero_calibration_sample_count; /* 零点采样个数，默认建议 100 个点。 */
    float zero_calibration_sample_interval_ms; /* 零点采样间隔，单位 ms。 */
    float synthetic_gait_frequency_hz;  /* 软件假步态频率，单位 Hz，用于无电机算法曲线测试。 */
    float synthetic_hip_amplitude_rad;  /* 软件假步态髋角幅值，单位 rad。 */
    float synthetic_imu_gyro_dps;       /* 软件假步态 IMU 角速度，单位 deg/s，用于触发行走识别。 */
    float fixed_torque_nm;              /* 固定脉冲测试力矩，单位 Nm，首次上机必须设很小。 */
    float fixed_torque_on_ms;           /* 固定脉冲有力矩持续时间，单位 ms。 */
    float fixed_torque_off_ms;          /* 固定脉冲零力矩间隔时间，单位 ms。 */
    float algorithm_output_scale;       /* 算法低力矩测试比例，例如 0.20 表示输出算法力矩的 20%。 */
    float test_torque_limit_nm;         /* 测试模式额外力矩限幅，单位 Nm，用于保护首次上机。 */
    uint32_t enable_retry_interval_ms;  /* 电机使能失败或未使能时的重试间隔，单位 ms。 */
} HipExoBoardTest_Config;

extern HipExoBoardTest_Config g_hip_exo_board_test_config;

/* 上机测试主入口。
 * main.c 在 HIP_EXO_BOARD_TEST_ENABLE == 1U 时调用该函数。
 * 函数内部包含永久 while(1)，正常情况下不返回。
 */
void HipExo_BoardTest_main(void);

/* 查询当前是否处于上机测试模式。
 * 输出：
 *   1 表示测试模式正在运行；0 表示未运行测试模式。
 */
uint8_t HipExo_BoardTest_IsActive(void);

/* 获取上机测试调试快照。
 * 输入：
 *   snapshot：调用者提供的快照结构体指针。
 * 输出：
 *   1 表示成功复制测试快照；0 表示当前未运行测试模式或参数为空。
 */
uint8_t HipExo_BoardTest_GetSnapshot(HipExoControl_DebugSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif
