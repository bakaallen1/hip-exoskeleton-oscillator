/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body of EXO control.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 DRVEXO.
  * All rights reserved.
	**********************
	* Made by Dr. LiuCC. *
  **********************
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "crc.h"
#include "fdcan.h"
#include "gpdma.h"
#include "icache.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "APP_LPS27HHTW.h"
#include "DRVEXO_IMU.h"
#include "HipExo_BoardTest.h"
#include "HipExoControl.h"
#include "User_main.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 运行模式与算法选择。1 为当前主用耦合 AFO，0 为保留的双侧独立 PO。 */
#define HIP_EXO_BOARD_TEST_ENABLE                    0U      /* 板测入口；改为1进入Tests/Board，正式穿戴保持0。 */
#define HIP_EXO_CONTROL_ALGORITHM_SELECT             1U      /* 算法选择；1用已调耦合AFO，0用尚未深入测试的独立PO。 */

/* 主循环、电机与零点。 */
#define HIP_EXO_CONTROL_PERIOD_S                     0.01f   /* 控制周期；调小刷新更快但总线负载更高，调大则相位更新更粗。 */
#define HIP_EXO_MOTOR_FEEDBACK_TIMEOUT_MS            50.0f   /* 反馈超时；调小更快撤力，调大更容忍短时CAN抖动。 */
#define HIP_EXO_MOTOR_ENABLE_RETRY_MS                1000U   /* 使能重试间隔；调小重试更快，调大可减少重复命令。 */
#define HIP_EXO_MOTOR_ENABLE_COMMAND_INTERVAL_MS     50U     /* 左右使能命令间隔；调小启动更快，过小可能丢命令。 */
#define HIP_EXO_ZERO_CALIBRATION_SETTLE_MS           2000.0f /* 零点采样前等待；调大更易站稳，调小启动更快。 */
#define HIP_EXO_ZERO_CALIBRATION_SAMPLE_COUNT        100U    /* 零点样本数；调大均值更稳但耗时更长，调小相反。 */
#define HIP_EXO_ZERO_CALIBRATION_SAMPLE_INTERVAL_MS  10.0f   /* 零点采样间隔；调大采样历时更长，调小更快。 */
#define HIP_EXO_IMU_ZERO_CALIBRATION_ENABLE          1U      /* IMU同步校零；1扣除站立偏置，0直接使用原始姿态。 */

/* 启停状态机。 */
#define HIP_EXO_START_SPEED_RAD_S                    0.32f   /* 起步速度门限；调大可抑制小晃动，调小更易起步。 */
#define HIP_EXO_START_EXCURSION_RAD                  0.025f  /* 起步角度行程；调大需更完整摆腿，调小响应更早。 */
#define HIP_EXO_STOP_REARM_QUIET_S                   0.25f   /* 卸力后静止确认；调大更稳妥，调小更快重新待命。 */
#define HIP_EXO_RESTART_MOTION_ARM_S                 1.00f   /* 未站稳续走重开时间；调小恢复更快，调大更保守。 */

/* 最终 MIT 力矩链。顺序为增益、限幅、挡位、启停覆盖、斜率限制。 */
#define HIP_EXO_MIT_COMMAND_GAIN                     1.00f   /* 总力矩增益；调大整体助力增强，调小整体减弱。 */
#define HIP_EXO_MIT_MOTOR_TORQUE_LIMIT_NM            15.00f  /* 最终峰值；调大允许更强助力，调小直接收窄峰值。 */
#define HIP_EXO_MIT_TORQUE_SLEW_RATE_NM_S            80.0f   /* 力矩变化率；调大更激进，调小更柔和。 */

/* 主用耦合自适应振荡器：Xue等，IEEE RA-L 2019，DOI 10.1109/LRA.2019.2926678；当前为工程增强实现。 */
#define HIP_EXO_AOSC_ETA                             150.0f  /* 极限环收敛；调大收敛更快，过大易数值发硬。 */
#define HIP_EXO_AOSC_EPSILON                         8.0f    /* 速度教学增益；调大跟随更强，过大易受尖峰牵引。 */
#define HIP_EXO_AOSC_NU                              1.0f    /* 左右耦合强度；调大反相关系更紧，过大易相互拉扯。 */
#define HIP_EXO_AOSC_LAMBDA                          1.0f    /* 自适应速率；调大幅频跟随更快，调小更平稳。 */
#define HIP_EXO_AOSC_U0_LEFT                         1.0f    /* 左侧名义半径；调大提高内部振幅基准，调小相反。 */
#define HIP_EXO_AOSC_U0_RIGHT                        1.0f    /* 右侧名义半径；调大提高内部振幅基准，调小相反。 */
#define HIP_EXO_AOSC_U_LEAK                          2.0f    /* 半径回归速度；调大更快忘记强输入，调小保留更久。 */
#define HIP_EXO_AOSC_U_MIN                           0.1f    /* 自适应半径下限；调大不易坍缩，过大保留振荡更强。 */
#define HIP_EXO_AOSC_U_MAX                           2.5f    /* 自适应半径上限；调大容许更强响应，调小限制内部幅值。 */
#define HIP_EXO_AOSC_TORQUE_GAIN                     6.0f    /* 模板基础增益；调大助力增强，调小助力减弱。 */

#define HIP_EXO_AOSC_PHASE_OFFSET                    0.331612558f /* 力矩相位提前量；当前19°，调大峰值更早，调小峰值更晚。 */

#define HIP_EXO_AOSC_MIN_FREQ                        0.5f    /* 观察频率下限；调大排除更慢节律，调小覆盖更慢步频。 */
#define HIP_EXO_AOSC_MAX_FREQ                        2.0f    /* 观察频率上限；调大覆盖更快节律，调小限制快步。 */
#define HIP_EXO_AOSC_F_DEADZONE                      0.02f   /* 速度输入死区；调大抗微振更强，调小对小步更敏感。 */
#define HIP_EXO_AOSC_WALK_THRESHOLD                  0.8f    /* 内部兼容门限；调大进入更严，调小更易进入。 */
#define HIP_EXO_AOSC_WALK_TRANSITION_S               1.0f    /* 内部兼容过渡；调大更缓，调小更快。 */
#define HIP_EXO_AOSC_INPUT_LPF_ALPHA                 0.20f   /* 速度低通系数；调大响应更快，调小曲线更平滑。 */
#define HIP_EXO_AOSC_INTEGRATION_STEP_S              0.001f  /* 积分子步；调小精度更高但计算更多，调大相反。 */
#define HIP_EXO_AOSC_PHASE_NOMINAL_FREQ_HZ           0.95f   /* 待机名义步频；调大相位时钟更快，调小更慢。 */
#define HIP_EXO_AOSC_PHASE_FEEDBACK_GAIN_S           9.00f   /* 相位校正增益；调大追踪更快，过大易追赶抖动。 */
#define HIP_EXO_AOSC_PHASE_CORRECTION_LIMIT_RAD_S    2.25f   /* 相位修正限速；调大纠偏更快，调小更柔和。 */
#define HIP_EXO_AOSC_PHASE_FREQUENCY_GAIN            4.00f   /* 步频学习增益；调大变速适应更快，调小更稳。 */
#define HIP_EXO_AOSC_PHASE_FREQUENCY_LEAK            0.80f   /* 静止频率回归；调大回名义值更快，调小更慢。 */
#define HIP_EXO_AOSC_PHASE_MOTION_MIN_RAD            0.025f  /* 相位观测最小行程；调大抗小晃动，调小覆盖碎步。 */
#define HIP_EXO_AOSC_TORQUE_SHAPE_EXPONENT           1.80f   /* 助力波形指数；调大峰更集中，调小更接近正弦。 */
#define HIP_EXO_AOSC_TORQUE_SLOW_SPEED_SCALE         0.55f   /* 慢步助力保留比例；调大慢步更有力，调小更轻。 */
#define HIP_EXO_AOSC_TORQUE_FULL_SCALE_FREQ_HZ       0.95f   /* 满助力步频；调大慢步缩放更明显，调小更早满幅。 */
#define HIP_EXO_AOSC_WALK_ENTER_TRANSITION_S         0.60f   /* 助力渐入时间；调大更柔和，调小起力更快。 */
#define HIP_EXO_AOSC_WALK_EXIT_TRANSITION_S          0.25f   /* 算法内部渐出时间；调大更缓，调小撤力更快。 */
#define HIP_EXO_AOSC_AMPLITUDE_REF_NM                15.0f   /* 满幅参考；调大提高模板幅值，最终仍受15Nm限幅。 */
#define HIP_EXO_AOSC_PHASE_AVG_LEN                   100U    /* 相位统计窗；调大更稳但滞后增加，调小相反。 */
#define HIP_EXO_AOSC_OUTPUT_TORQUE_LIMIT_NM          15.00f  /* 耦合候选限幅；调大放宽候选，调小提前削峰。 */
#define HIP_EXO_AOSC_LEFT_TORQUE_SIGN                1.0f    /* 左侧安装方向；仅力矩方向反向时改符号。 */
#define HIP_EXO_AOSC_RIGHT_TORQUE_SIGN              -1.0f    /* 右侧镜像方向；仅力矩方向反向时改符号。 */
#define HIP_EXO_DIAGNOSTIC_MODE                      5U      /* 串口诊断布局；改值会切换历史测试输出，不影响算法参数。 */

/* 双侧独立相角 PO：杨巍等，2019，《基于振荡器的助行外骨骼跟随助力控制研究》。 */
#define HIP_EXO_FORMAL_TORQUE_LIMIT_NM               15.00f  /* 独立PO候选限幅；调大放宽输出，调小提前削峰。 */
#define HIP_EXO_DECOUPLED_PO_ANGLE_LPF_ALPHA         0.20f   /* 髋角低通；调大响应更快，调小更平滑但滞后更大。 */
#define HIP_EXO_DECOUPLED_PO_CENTER_LPF_ALPHA        0.00f   /* 相平面中心跟随；调大更快消除偏置，0使用校准零点。 */
#define HIP_EXO_DECOUPLED_PO_PREDICTION_TIME_S       0.00f   /* 工程相位提前；调大峰值更早，0保持PO原式。 */
#define HIP_EXO_DECOUPLED_PO_VELOCITY_SCALE_S        1.00f   /* 相平面速度比例；调大速度轴权重更高，调小相反。 */
#define HIP_EXO_DECOUPLED_PO_LEFT_INPUT_SIGN         1.00f   /* 左侧相角方向；仅相位反转时改符号。 */
#define HIP_EXO_DECOUPLED_PO_RIGHT_INPUT_SIGN        1.00f   /* 右侧相角方向；仅相位反转时改符号。 */
#define HIP_EXO_DECOUPLED_PO_LEFT_TORQUE_SCALE       1.00f   /* 左侧补偿；调大左助力增强，调小减弱。 */
#define HIP_EXO_DECOUPLED_PO_RIGHT_TORQUE_SCALE      1.00f   /* 右侧补偿；调大右助力增强，调小减弱。 */
#define HIP_EXO_DECOUPLED_PO_TORQUE_GAIN_NM          15.00f  /* 独立PO满幅；调大助力增强，调小助力减弱。 */
#define HIP_EXO_DECOUPLED_PO_PHASE_OFFSET_RAD        0.00f   /* 公共相位偏置；调大峰值更早，调小峰值更晚。 */
#define HIP_EXO_DECOUPLED_PO_LEFT_PHASE_BIAS_RAD     0.00f   /* 左侧相位微调；正值提前，负值延后。 */
#define HIP_EXO_DECOUPLED_PO_RIGHT_PHASE_BIAS_RAD    0.00f   /* 右侧相位微调；正值提前，负值延后。 */
#define HIP_EXO_TORQUE_RATE_LIMIT_NM_S               240.0f  /* 独立PO变化率；调大更跟手，调小更柔和。 */
#define HIP_EXO_TORQUE_OUTPUT_LPF_ALPHA              0.60f   /* 独立PO力矩低通；调大更直接，调小更平滑。 */
#define HIP_EXO_LEFT_TORQUE_SIGN                     1.0f    /* 独立PO左发送方向；仅方向错误时改符号。 */
#define HIP_EXO_RIGHT_TORQUE_SIGN                   -1.0f    /* 独立PO右发送方向；仅方向错误时改符号。 */

/* IndependentPhase库中的实验性步态识别和基线Hopf；仅供板测与算法对照，当前主用路径不读取。 */
#define HIP_EXO_HIP_DIFF_AMP_MIN_RAD                 0.10f   /* 髋差幅门限；调大更严，调小更易识别。 */
#define HIP_EXO_HIP_SPEED_MIN_RAD_S                  0.35f   /* 髋差速度门限；调大更严，调小更敏感。 */
#define HIP_EXO_ANTIPHASE_SPEED_MIN_RAD_S            0.30f   /* 反相速度门限；调大排除同向动作，调小覆盖慢步。 */
#define HIP_EXO_IMU_GYRO_WALK_MIN_DPS                8.0f    /* IMU运动下限；调大抑制站立误判，调小覆盖轻微运动。 */
#define HIP_EXO_IMU_GYRO_WALK_MAX_DPS                260.0f  /* IMU运动上限；调小更早排除冲击，调大更宽容。 */
#define HIP_EXO_IMU_ROLL_MAX_DEG                     35.0f   /* Roll范围；调大放宽姿态，调小更严格。 */
#define HIP_EXO_IMU_PITCH_MAX_DEG                    45.0f   /* Pitch范围；调大放宽姿态，调小更严格。 */
#define HIP_EXO_WALK_CONF_ENTER                      0.55f   /* 进入置信门限；调大更严，调小更易进入。 */
#define HIP_EXO_WALK_CONF_EXIT                       0.35f   /* 退出置信门限；调大更快退出，调小保留更久。 */
#define HIP_EXO_WALK_ENTER_CONFIRM_S                 0.25f   /* 进入确认；调大更稳，调小更快。 */
#define HIP_EXO_WALK_EXIT_CONFIRM_S                  0.12f   /* 退出确认；调大更慢退出，调小更快。 */
#define HIP_EXO_STOP_TORQUE_RAMP_S                   0.20f   /* 力矩过渡；调大更柔，调小更快。 */
#define HIP_EXO_GAIT_EVENT_SPEED_RAD_S               0.45f   /* 交替事件速度；调大更严，调小覆盖慢步。 */
#define HIP_EXO_GAIT_EVENT_MIN_INTERVAL_S            0.18f   /* 事件最小间隔；调大抑制重复，调小适配快步。 */
#define HIP_EXO_GAIT_EVENT_TIMEOUT_S                 1.20f   /* 事件超时；调大保留更久，调小更快退出。 */
#define HIP_EXO_GAIT_EVENT_MIN_COUNT                 2U      /* 起步事件数；调大更严，调小更快。 */
#define HIP_EXO_GAIT_QUIET_SPEED_RAD_S               0.20f   /* 静止速度；调大更易判静止，调小更严格。 */
#define HIP_EXO_GAIT_QUIET_TIMEOUT_S                 0.15f   /* 静止确认；调大更慢退出，调小更快。 */
#define HIP_EXO_TURN_SUPPRESSION_ENABLE              1U      /* 转身抑制；1启用实验判据，0关闭。 */
#define HIP_EXO_TURN_GYRO_AXIS                       1U      /* 转身主轴；0/1/2对应x/y/z，只按安装方向选。 */
#define HIP_EXO_TURN_GYRO_AXIS_MIN_DPS               55.0f   /* 转身角速度；调大更难触发，调小更敏感。 */
#define HIP_EXO_TURN_GYRO_AXIS_RATIO                 2.20f   /* 主轴占比；调大更挑主导转动，调小更宽松。 */
#define HIP_EXO_TURN_SUPPRESSION_HOLD_S              0.80f   /* 抑制保持；调大保持更久，调小恢复更快。 */
#define HIP_EXO_TURN_CONFIDENCE_CAP                  0.25f   /* 转身时置信上限；调大限制变弱，调小更强。 */
#define HIP_EXO_COUPLED_ETA                          20.0f   /* 基线Hopf收敛；调大更快，过大易数值抖动。 */
#define HIP_EXO_COUPLED_EPSILON                      8.0f    /* 基线Hopf输入增益；调大跟随更强。 */
#define HIP_EXO_COUPLED_LAMBDA                       0.80f   /* 基线Hopf学习率；调大适应更快。 */
#define HIP_EXO_COUPLED_NU                           2.00f   /* 基线Hopf耦合；调大同步更强。 */
#define HIP_EXO_COUPLED_U0                           1.00f   /* 基线Hopf名义半径；调大内部振幅更高。 */
#define HIP_EXO_COUPLED_U_MIN                        0.20f   /* 基线Hopf半径下限；调大保留振荡更强。 */
#define HIP_EXO_COUPLED_U_MAX                        2.00f   /* 基线Hopf半径上限；调大容许更强响应。 */
#define HIP_EXO_COUPLED_U_LEAK                       1.50f   /* 基线Hopf半径回归；调大回归更快。 */
#define HIP_EXO_COUPLED_INIT_FREQ_HZ                 1.00f   /* 基线Hopf初频；调大起始节律更快。 */
#define HIP_EXO_COUPLED_MIN_FREQ_HZ                  0.45f   /* 基线Hopf最低频；调小覆盖更慢步频。 */
#define HIP_EXO_COUPLED_MAX_FREQ_HZ                  2.20f   /* 基线Hopf最高频；调大覆盖更快步频。 */
#define HIP_EXO_COUPLED_INPUT_DEADZONE_RAD_S         0.04f   /* 基线Hopf死区；调大抗微振，调小更敏感。 */
#define HIP_EXO_COUPLED_TORQUE_GAIN_NM               15.00f  /* 基线Hopf力矩增益；调大助力增强。 */
#define HIP_EXO_COUPLED_PHASE_OFFSET_RAD             1.309f  /* 基线Hopf相位偏置；调大峰值更早。 */
#define HIP_EXO_COUPLED_RIGHT_PHASE_BIAS_RAD         0.00f   /* 基线Hopf右相位微调；正值提前，负值延后。 */

/* 按键、挡位和蓝灯。 */
#define HIP_EXO_ASSIST_ENABLE_ON_BOOT                0U      /* 上电助力；1自动启动，0需长按电驱按键。 */
#define HIP_EXO_MOTOR_KEY_SWITCH_ENABLE              1U      /* 长按开关；1启用，0忽略电驱power下降沿。 */
#define HIP_EXO_MOTOR_KEY_EVENT_LOCKOUT_MS           1200U   /* 长按锁定；调大防重复更强，调小连续操作更快。 */
#define HIP_EXO_MOTOR_POWER_RESTORE_RETRY_MS         300U    /* power恢复重试；调小重试更快，调大命令更疏。 */
#define HIP_EXO_ASSIST_DEFAULT_LEVEL                 1U      /* 默认挡位；1~4对应25%~100%，调大上电助力更强。 */
#define HIP_EXO_ASSIST_LEVEL_1_SCALE                 0.25f   /* 一挡比例；调大提高一挡助力，调小相反。 */
#define HIP_EXO_ASSIST_LEVEL_2_SCALE                 0.50f   /* 二挡比例；调大提高二挡助力，调小相反。 */
#define HIP_EXO_ASSIST_LEVEL_3_SCALE                 0.75f   /* 三挡比例；调大提高三挡助力，调小相反。 */
#define HIP_EXO_ASSIST_LEVEL_4_SCALE                 1.00f   /* 四挡比例；调大可超过基准，通常保持1。 */
#define HIP_EXO_MOTOR_LED_BRIGHTNESS                 100U    /* 蓝灯亮度；调大更亮，调小更暗。 */
#define HIP_EXO_FIRST_LIGHT_READY_DELAY_MS           4700U   /* 首次灯光准备等待；调大更稳，调小更早进入校准。 */

/* 板级测试。仅 HIP_EXO_BOARD_TEST_ENABLE=1 时生效。 */
#define HIP_EXO_BOARD_TEST_MODE                      HIP_EXO_BOARD_TEST_AOSC_DRY_RUN_LOG /* 测试项；按Tests/Board枚举切换。 */
#define HIP_EXO_TEST_SYNTHETIC_GAIT_FREQUENCY_HZ     1.00f   /* 假步频；调大节律更快，调小更慢。 */
#define HIP_EXO_TEST_SYNTHETIC_HIP_AMPLITUDE_RAD     0.25f   /* 假髋幅；调大步幅更大，调小更小。 */
#define HIP_EXO_TEST_SYNTHETIC_IMU_GYRO_DPS          30.0f   /* 假IMU角速度；调大运动证据更强。 */
#define HIP_EXO_TEST_FIXED_TORQUE_NM                 0.20f   /* 固定脉冲；调大测试力矩更强，调小更弱。 */
#define HIP_EXO_TEST_FIXED_TORQUE_ON_MS              600.0f  /* 脉冲时长；调大持续更久，调小更短。 */
#define HIP_EXO_TEST_FIXED_TORQUE_OFF_MS             1400.0f /* 脉冲间隔；调大间歇更久，调小更密。 */
#define HIP_EXO_TEST_ALGORITHM_OUTPUT_SCALE          0.20f   /* 测试缩放；调大更接近正式力矩，调小更保守。 */
#define HIP_EXO_TEST_TORQUE_LIMIT_NM                 0.50f   /* 测试限幅；调大放宽测试力矩，调小收窄。 */
#define HIP_EXO_TEST_ENABLE_RETRY_INTERVAL_MS        1000U   /* 测试使能重试；调小更快，调大更疏。 */

#define HIP_EXO_SELECTED_ALGORITHM ((HIP_EXO_CONTROL_ALGORITHM_SELECT == 0U) ? \
                                    HIP_EXO_ALGO_DECOUPLED_SIMPLE : \
                                    HIP_EXO_ALGO_COUPLED_ADAPTIVE)

HipExoAssistSwitch_Config g_hip_exo_assist_switch_config = {
    .enable_on_boot = HIP_EXO_ASSIST_ENABLE_ON_BOOT,                 /* 0: 上电待机，需长按任意电驱按键启动；1: 上电自动进入助力流程。 */
    .motor_key_switch_enable = HIP_EXO_MOTOR_KEY_SWITCH_ENABLE,      /* 1: 左右电驱四个按键任意长按都可开/关主控助力；0: 禁用该逻辑。 */
    .motor_key_event_lockout_ms = HIP_EXO_MOTOR_KEY_EVENT_LOCKOUT_MS, /* 按键长按事件锁定时间，单位 ms，防止一次长按被重复识别。 */
    .motor_power_restore_retry_ms = HIP_EXO_MOTOR_POWER_RESTORE_RETRY_MS, /* 电驱 power 恢复到 1 的重试间隔，单位 ms。 */
};

HipExoAssistUi_Config g_hip_exo_assist_ui_config = {
    .default_level = HIP_EXO_ASSIST_DEFAULT_LEVEL,
    .motor_led_brightness = HIP_EXO_MOTOR_LED_BRIGHTNESS,
    .first_light_ready_delay_ms = HIP_EXO_FIRST_LIGHT_READY_DELAY_MS,
    .level_scale = {
        HIP_EXO_ASSIST_LEVEL_1_SCALE,
        HIP_EXO_ASSIST_LEVEL_2_SCALE,
        HIP_EXO_ASSIST_LEVEL_3_SCALE,
        HIP_EXO_ASSIST_LEVEL_4_SCALE
    },
};

HipExoStartStop_Config g_hip_exo_start_stop_config = {
    .control_period_s = HIP_EXO_CONTROL_PERIOD_S,
    .start_speed_rad_s = HIP_EXO_START_SPEED_RAD_S,
    .start_excursion_rad = HIP_EXO_START_EXCURSION_RAD,
    .rearm_quiet_s = HIP_EXO_STOP_REARM_QUIET_S,
    .restart_motion_arm_s = HIP_EXO_RESTART_MOTION_ARM_S,
};

HipExoControl_Config g_hip_exo_control_config = {
    .algorithm = HIP_EXO_SELECTED_ALGORITHM,            /* 正式算法选择: 0 杨巍论文 PO 解耦式相角振荡器, 1 耦合式自适应振荡器。 */
    .control_period_s = HIP_EXO_CONTROL_PERIOD_S,
    .motor_feedback_timeout_ms = HIP_EXO_MOTOR_FEEDBACK_TIMEOUT_MS,
    .motor_enable_retry_ms = HIP_EXO_MOTOR_ENABLE_RETRY_MS,
    .motor_enable_command_interval_ms = HIP_EXO_MOTOR_ENABLE_COMMAND_INTERVAL_MS,
    .zero_calibration_settle_ms = HIP_EXO_ZERO_CALIBRATION_SETTLE_MS,
    .zero_calibration_sample_count = HIP_EXO_ZERO_CALIBRATION_SAMPLE_COUNT,
    .zero_calibration_sample_interval_ms = HIP_EXO_ZERO_CALIBRATION_SAMPLE_INTERVAL_MS,
    .imu_zero_calibration_enable = HIP_EXO_IMU_ZERO_CALIBRATION_ENABLE,

    .hip_diff_amp_min_rad = HIP_EXO_HIP_DIFF_AMP_MIN_RAD,
    .hip_speed_min_rad_s = HIP_EXO_HIP_SPEED_MIN_RAD_S,
    .antiphase_speed_min_rad_s = HIP_EXO_ANTIPHASE_SPEED_MIN_RAD_S,
    .imu_gyro_walk_min_dps = HIP_EXO_IMU_GYRO_WALK_MIN_DPS,
    .imu_gyro_walk_max_dps = HIP_EXO_IMU_GYRO_WALK_MAX_DPS,
    .imu_roll_max_deg = HIP_EXO_IMU_ROLL_MAX_DEG,
    .imu_pitch_max_deg = HIP_EXO_IMU_PITCH_MAX_DEG,
    .walk_conf_enter = HIP_EXO_WALK_CONF_ENTER,
    .walk_conf_exit = HIP_EXO_WALK_CONF_EXIT,
    .walk_enter_confirm_s = HIP_EXO_WALK_ENTER_CONFIRM_S,
    .walk_exit_confirm_s = HIP_EXO_WALK_EXIT_CONFIRM_S,
    .stop_torque_ramp_s = HIP_EXO_STOP_TORQUE_RAMP_S,
    .gait_event_speed_rad_s = HIP_EXO_GAIT_EVENT_SPEED_RAD_S,
    .gait_event_min_interval_s = HIP_EXO_GAIT_EVENT_MIN_INTERVAL_S,
    .gait_event_timeout_s = HIP_EXO_GAIT_EVENT_TIMEOUT_S,
    .gait_event_min_count = HIP_EXO_GAIT_EVENT_MIN_COUNT,
    .gait_quiet_speed_rad_s = HIP_EXO_GAIT_QUIET_SPEED_RAD_S,
    .gait_quiet_timeout_s = HIP_EXO_GAIT_QUIET_TIMEOUT_S,
    .turn_suppression_enable = HIP_EXO_TURN_SUPPRESSION_ENABLE,
    .turn_gyro_axis = HIP_EXO_TURN_GYRO_AXIS,
    .turn_gyro_axis_min_dps = HIP_EXO_TURN_GYRO_AXIS_MIN_DPS,
    .turn_gyro_axis_ratio = HIP_EXO_TURN_GYRO_AXIS_RATIO,
    .turn_suppression_hold_s = HIP_EXO_TURN_SUPPRESSION_HOLD_S,
    .turn_confidence_cap = HIP_EXO_TURN_CONFIDENCE_CAP,

    .torque_limit_nm = HIP_EXO_FORMAL_TORQUE_LIMIT_NM, /* 最终力矩限幅, 单位 Nm。首次正式上身从 main.c 顶部宏统一调整。 */
    .torque_rate_limit_nm_s = HIP_EXO_TORQUE_RATE_LIMIT_NM_S,
    .torque_output_lpf_alpha = HIP_EXO_TORQUE_OUTPUT_LPF_ALPHA,
    .left_torque_sign = HIP_EXO_LEFT_TORQUE_SIGN,
    .right_torque_sign = HIP_EXO_RIGHT_TORQUE_SIGN,

    .decoupled_po_angle_lpf_alpha = HIP_EXO_DECOUPLED_PO_ANGLE_LPF_ALPHA,
    .decoupled_po_center_lpf_alpha = HIP_EXO_DECOUPLED_PO_CENTER_LPF_ALPHA,
    .decoupled_po_prediction_time_s = HIP_EXO_DECOUPLED_PO_PREDICTION_TIME_S,
    .decoupled_po_velocity_scale_s = HIP_EXO_DECOUPLED_PO_VELOCITY_SCALE_S,
    .decoupled_po_left_input_sign = HIP_EXO_DECOUPLED_PO_LEFT_INPUT_SIGN,
    .decoupled_po_right_input_sign = HIP_EXO_DECOUPLED_PO_RIGHT_INPUT_SIGN,
    .decoupled_po_left_torque_scale = HIP_EXO_DECOUPLED_PO_LEFT_TORQUE_SCALE,
    .decoupled_po_right_torque_scale = HIP_EXO_DECOUPLED_PO_RIGHT_TORQUE_SCALE,
    .decoupled_po_torque_gain_nm = HIP_EXO_DECOUPLED_PO_TORQUE_GAIN_NM,
    .decoupled_po_phase_offset_rad = HIP_EXO_DECOUPLED_PO_PHASE_OFFSET_RAD,
    .decoupled_po_left_phase_bias_rad = HIP_EXO_DECOUPLED_PO_LEFT_PHASE_BIAS_RAD,
    .decoupled_po_right_phase_bias_rad = HIP_EXO_DECOUPLED_PO_RIGHT_PHASE_BIAS_RAD,

    .coupled_eta = HIP_EXO_COUPLED_ETA,
    .coupled_epsilon = HIP_EXO_COUPLED_EPSILON,
    .coupled_lambda = HIP_EXO_COUPLED_LAMBDA,
    .coupled_nu = HIP_EXO_COUPLED_NU,
    .coupled_u0 = HIP_EXO_COUPLED_U0,
    .coupled_u_min = HIP_EXO_COUPLED_U_MIN,
    .coupled_u_max = HIP_EXO_COUPLED_U_MAX,
    .coupled_u_leak = HIP_EXO_COUPLED_U_LEAK,
    .coupled_init_freq_hz = HIP_EXO_COUPLED_INIT_FREQ_HZ,
    .coupled_min_freq_hz = HIP_EXO_COUPLED_MIN_FREQ_HZ,
    .coupled_max_freq_hz = HIP_EXO_COUPLED_MAX_FREQ_HZ,
    .coupled_input_deadzone_rad_s = HIP_EXO_COUPLED_INPUT_DEADZONE_RAD_S,
    .coupled_torque_gain_nm = HIP_EXO_COUPLED_TORQUE_GAIN_NM,
    .coupled_phase_offset_rad = HIP_EXO_COUPLED_PHASE_OFFSET_RAD,
    .coupled_right_phase_bias_rad = HIP_EXO_COUPLED_RIGHT_PHASE_BIAS_RAD,
};

/* 主用耦合自适应振荡器配置。 */
HipExoAosc_Config g_hip_exo_aosc_config = {
    .oscillator = {
        .eta = HIP_EXO_AOSC_ETA,
        .epsilon = HIP_EXO_AOSC_EPSILON,
        .nu = HIP_EXO_AOSC_NU,
        .lambda = HIP_EXO_AOSC_LAMBDA,
        .u0_left = HIP_EXO_AOSC_U0_LEFT,
        .u0_right = HIP_EXO_AOSC_U0_RIGHT,
        .u_leak = HIP_EXO_AOSC_U_LEAK,
        .u_min = HIP_EXO_AOSC_U_MIN,
        .u_max = HIP_EXO_AOSC_U_MAX,
        .torque_gain = HIP_EXO_AOSC_TORQUE_GAIN,
        .phase_offset = HIP_EXO_AOSC_PHASE_OFFSET,
        .min_freq = HIP_EXO_AOSC_MIN_FREQ,
        .max_freq = HIP_EXO_AOSC_MAX_FREQ,
        .F_deadzone = HIP_EXO_AOSC_F_DEADZONE,
        .input_lpf_alpha = HIP_EXO_AOSC_INPUT_LPF_ALPHA,
        .integration_step_s = HIP_EXO_AOSC_INTEGRATION_STEP_S,
        .phase_nominal_freq_hz = HIP_EXO_AOSC_PHASE_NOMINAL_FREQ_HZ,
        .phase_feedback_gain_s = HIP_EXO_AOSC_PHASE_FEEDBACK_GAIN_S,
        .phase_correction_limit_rad_s =
            HIP_EXO_AOSC_PHASE_CORRECTION_LIMIT_RAD_S,
        .phase_frequency_gain = HIP_EXO_AOSC_PHASE_FREQUENCY_GAIN,
        .phase_frequency_leak = HIP_EXO_AOSC_PHASE_FREQUENCY_LEAK,
        .phase_motion_min_rad = HIP_EXO_AOSC_PHASE_MOTION_MIN_RAD,
        .torque_shape_exponent = HIP_EXO_AOSC_TORQUE_SHAPE_EXPONENT,
        .torque_slow_speed_scale = HIP_EXO_AOSC_TORQUE_SLOW_SPEED_SCALE,
        .torque_full_scale_freq_hz =
            HIP_EXO_AOSC_TORQUE_FULL_SCALE_FREQ_HZ,
        .walk_threshold = HIP_EXO_AOSC_WALK_THRESHOLD,
        .walk_transition_s = HIP_EXO_AOSC_WALK_TRANSITION_S,
        .walk_enter_transition_s = HIP_EXO_AOSC_WALK_ENTER_TRANSITION_S,
        .walk_exit_transition_s = HIP_EXO_AOSC_WALK_EXIT_TRANSITION_S,
        .amplitude_ref_nm = HIP_EXO_AOSC_AMPLITUDE_REF_NM,
        .phase_avg_len = HIP_EXO_AOSC_PHASE_AVG_LEN,
    },
    .control_period_s = HIP_EXO_CONTROL_PERIOD_S,
    .motor_feedback_timeout_ms = HIP_EXO_MOTOR_FEEDBACK_TIMEOUT_MS,
    .motor_enable_retry_ms = HIP_EXO_MOTOR_ENABLE_RETRY_MS,
    .motor_enable_command_interval_ms = HIP_EXO_MOTOR_ENABLE_COMMAND_INTERVAL_MS,
    .zero_calibration_settle_ms = (uint32_t)HIP_EXO_ZERO_CALIBRATION_SETTLE_MS,
    .zero_calibration_sample_count = HIP_EXO_ZERO_CALIBRATION_SAMPLE_COUNT,
    .zero_calibration_sample_interval_ms =
        (uint32_t)HIP_EXO_ZERO_CALIBRATION_SAMPLE_INTERVAL_MS,
    .torque_limit_nm = HIP_EXO_AOSC_OUTPUT_TORQUE_LIMIT_NM,
    .mit_command_gain = HIP_EXO_MIT_COMMAND_GAIN,
    .mit_motor_torque_limit_nm = HIP_EXO_MIT_MOTOR_TORQUE_LIMIT_NM,
    .mit_torque_slew_rate_nm_s = HIP_EXO_MIT_TORQUE_SLEW_RATE_NM_S,
    .left_torque_sign = HIP_EXO_AOSC_LEFT_TORQUE_SIGN,
    .right_torque_sign = HIP_EXO_AOSC_RIGHT_TORQUE_SIGN,
    .diagnostic_mode = HIP_EXO_DIAGNOSTIC_MODE,
};

HipExoBoardTest_Config g_hip_exo_board_test_config = {
    .mode = HIP_EXO_BOARD_TEST_MODE,
    .algorithm = HIP_EXO_SELECTED_ALGORITHM,            /* 测试主输出算法。双算法记录模式仍会同时输出两套算法；本参数决定通道 34-37、50-51 的主输出显示哪套。 */
    .control_period_s = HIP_EXO_CONTROL_PERIOD_S,
    .motor_feedback_timeout_ms = HIP_EXO_MOTOR_FEEDBACK_TIMEOUT_MS,
    .zero_calibration_settle_ms = HIP_EXO_ZERO_CALIBRATION_SETTLE_MS,
    .zero_calibration_sample_count = HIP_EXO_ZERO_CALIBRATION_SAMPLE_COUNT,
    .zero_calibration_sample_interval_ms = HIP_EXO_ZERO_CALIBRATION_SAMPLE_INTERVAL_MS,
    .synthetic_gait_frequency_hz = HIP_EXO_TEST_SYNTHETIC_GAIT_FREQUENCY_HZ,
    .synthetic_hip_amplitude_rad = HIP_EXO_TEST_SYNTHETIC_HIP_AMPLITUDE_RAD,
    .synthetic_imu_gyro_dps = HIP_EXO_TEST_SYNTHETIC_IMU_GYRO_DPS,
    .fixed_torque_nm = HIP_EXO_TEST_FIXED_TORQUE_NM,
    .fixed_torque_on_ms = HIP_EXO_TEST_FIXED_TORQUE_ON_MS,
    .fixed_torque_off_ms = HIP_EXO_TEST_FIXED_TORQUE_OFF_MS,
    .algorithm_output_scale = HIP_EXO_TEST_ALGORITHM_OUTPUT_SCALE,
    .test_torque_limit_nm = HIP_EXO_TEST_TORQUE_LIMIT_NM,
    .enable_retry_interval_ms = HIP_EXO_TEST_ENABLE_RETRY_INTERVAL_MS,
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_SPI3_Init();
  MX_CRC_Init();
  MX_SPI2_Init();
  MX_ICACHE_Init();
  MX_FDCAN1_Init();
  MX_TIM7_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_FDCAN2_Init();
  MX_SPI4_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */


    if(Sys_Init()!=LY_OK)
    {
        sys_err.Sys_Init_err_cnt++;
    }
    else
    {
#if (HIP_EXO_BOARD_TEST_ENABLE == 1U)
        HipExo_BoardTest_main();
#else
        User_main();
#endif
    }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADCDAC|RCC_PERIPHCLK_FDCAN
                              |RCC_PERIPHCLK_SPI4;
  PeriphClkInitStruct.PLL2.PLL2Source = RCC_PLL2_SOURCE_HSE;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 16;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2_VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2_VCORANGE_WIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.PLL2.PLL2ClockOut = RCC_PLL2_DIVQ;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2Q;
  PeriphClkInitStruct.Spi4ClockSelection = RCC_SPI4CLKSOURCE_PLL2Q;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
