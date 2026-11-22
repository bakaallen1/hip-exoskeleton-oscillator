#ifndef __HIP_EXO_CONTROL_H__
#define __HIP_EXO_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    HIP_EXO_ALGO_DECOUPLED_SIMPLE = 0, /* 杨巍等 2019 年相角振荡器，左右独立。 */
    HIP_EXO_ALGO_COUPLED_ADAPTIVE = 1  /* 本库的实验性基线 Hopf，仅用于板测对照。 */
} HipExoControl_Algorithm;

typedef enum
{
    HIP_EXO_MOTION_NON_WALK = 0, /* 非行走状态：站立、坐下或其他不应输出行走助力的状态。 */
    HIP_EXO_MOTION_WALK = 1      /* 行走状态：允许振荡器助力力矩按 ramp 平滑进入。 */
} HipExoControl_MotionState;

/* 单侧髋关节反馈快照。用户层在填充该结构体前，应先减去软件零点。
 * angle_rad：髋关节屈伸角度，单位 rad。正方向由电机安装方向和反馈方向决定。
 * velocity_rad_s：髋关节屈伸角速度，单位 rad/s。
 * torque_nm：电机或关节实测力矩，单位 Nm。目前主要用于 VOFA+ 曲线观察和调试。
 */
typedef struct
{
    float angle_rad;
    float velocity_rad_s;
    float torque_nm;
} HipExoControl_HipFeedback;

/* IMU 反馈快照。
 * roll/pitch/yaw_deg：姿态角，单位 deg。当前主要用于姿态安全门限判断。
 * gyro_dps：IMU 三轴角速度，单位 deg/s，用于辅助判断人体是否正在行走。
 * acc_g：IMU 三轴加速度，单位 g。当前作为预留量，后续可用于更复杂的步态识别。
 */
typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float gyro_dps[3];
    float acc_g[3];
} HipExoControl_ImuFeedback;

/* 控制器单次更新所需输入。
 * 用户层从电机反馈和 IMU 数据中填充该结构体，然后调用 HipExoControl_Update()。
 */
typedef struct
{
    HipExoControl_HipFeedback left;
    HipExoControl_HipFeedback right;
    HipExoControl_ImuFeedback imu;
} HipExoControl_Input;

/* 控制器单次更新后的输出。
 * left/right_torque_nm：最终左右电机力矩命令，单位 Nm。该值已经经过行走 ramp、
 *                       左右方向符号、限幅、斜率限制和低通滤波。
 * left/right_phase：左右振荡器相位，归一化到 0..1，方便在 VOFA+ 中画曲线。
 * frequency_hz：左右振荡器平均频率，单位 Hz。
 * walk_confidence：行走置信度，范围 0..1，是进入滞回判断前的连续评分。
 * motion_state：经过滞回判断后的行走/非行走状态。
 * active_algorithm：本次更新实际使用的算法。
 */
typedef struct
{
    float left_torque_nm;
    float right_torque_nm;
    float left_phase;
    float right_phase;
    float frequency_hz;
    float walk_confidence;
    HipExoControl_MotionState motion_state;
    HipExoControl_Algorithm active_algorithm;
} HipExoControl_Output;

/* 控制器内部调试量。
 * 这组数据不是电机命令，而是给 VOFA+ 和上机调参使用的“算法观察窗口”。
 * 学生通过这些字段可以看到行走识别由哪些证据组成、振荡器相位/频率是否稳定、
 * Hopf 振荡器半径和自适应幅值是否跑飞。
 */
typedef struct
{
    float hip_diff_rad;                 /* 左右髋角差，单位 rad。行走时通常呈周期变化。 */
    float hip_diff_speed_rad_s;         /* 左右髋速度差，单位 rad/s。用于判断摆腿强度。 */
    float anti_phase_speed_rad_s;       /* 左右腿速度绝对值之和，单位 rad/s。仅在两腿反向运动时有效。 */
    float gyro_energy_dps;              /* IMU 三轴角速度绝对值之和，单位 deg/s。用于辅助识别人体运动。 */
    float hip_amp_score;                /* 髋角差评分，范围 0..1。越大说明左右腿角度差越像行走。 */
    float hip_speed_score;              /* 髋速度差评分，范围 0..1。越大说明摆腿速度越像行走。 */
    float anti_phase_score;             /* 反相摆腿评分，0 或 1。1 表示左右腿速度方向相反且幅值足够。 */
    float imu_angle_score;              /* 姿态安全评分，0 或 1。0 表示 roll/pitch 超过安全门限。 */
    float imu_gyro_score;               /* IMU 角速度评分，0 或 1。1 表示身体角速度处在行走范围内。 */
    float confidence;                   /* 行走置信度，范围 0..1，是五项评分加权后的结果。 */
    float walk_ramp;                    /* 力矩渐入渐出系数，范围 0..1。非行走时会慢慢退到 0。 */

    float dec_left_phase_rad;           /* 解耦式左腿振荡器相位，单位 rad。 */
    float dec_right_phase_rad;          /* 解耦式右腿振荡器相位，单位 rad。 */
    float dec_left_freq_hz;             /* PO 左腿相角瞬时变化率，单位 Hz；仅用于 VOFA+ 观察，不参与论文 PO 力矩计算。 */
    float dec_right_freq_hz;            /* PO 右腿相角瞬时变化率，单位 Hz；仅用于 VOFA+ 观察，不参与论文 PO 力矩计算。 */
    float dec_left_input_rad_s;         /* PO 左腿相角输入 theta_dot，单位 rad/s；已完成左侧方向和速度比例变换。 */
    float dec_right_input_rad_s;        /* PO 右腿相角输入 theta_dot，单位 rad/s；已完成右侧方向和速度比例变换。 */

    float coup_left_x;                  /* 耦合式左腿 Hopf 振荡器 x 状态。 */
    float coup_left_y;                  /* 耦合式左腿 Hopf 振荡器 y 状态。 */
    float coup_right_x;                 /* 耦合式右腿 Hopf 振荡器 x 状态。 */
    float coup_right_y;                 /* 耦合式右腿 Hopf 振荡器 y 状态。 */
    float coup_left_radius;             /* 耦合式左腿振荡器半径。接近 u 时说明极限环稳定。 */
    float coup_right_radius;            /* 耦合式右腿振荡器半径。接近 u 时说明极限环稳定。 */
    float coup_left_u;                  /* 耦合式左腿自适应目标幅值。 */
    float coup_right_u;                 /* 耦合式右腿自适应目标幅值。 */
    float coup_left_freq_hz;            /* 耦合式左腿自适应频率，单位 Hz。 */
    float coup_right_freq_hz;           /* 耦合式右腿自适应频率，单位 Hz。 */
    float coup_left_input_rad_s;        /* 耦合式左腿进入振荡器的速度输入，单位 rad/s，已过死区。 */
    float coup_right_input_rad_s;       /* 耦合式右腿进入振荡器的速度输入，单位 rad/s，已过死区。 */

    float left_osc_torque_nm;           /* 振荡器原始左腿力矩，单位 Nm，尚未乘 walk_ramp 和方向符号。 */
    float right_osc_torque_nm;          /* 振荡器原始右腿力矩，单位 Nm，尚未乘 walk_ramp 和方向符号。 */
    float left_final_torque_nm;         /* 最终左腿力矩，单位 Nm，已完成 ramp、符号、限幅、斜率和低通处理。 */
    float right_final_torque_nm;        /* 最终右腿力矩，单位 Nm，已完成 ramp、符号、限幅、斜率和低通处理。 */
} HipExoControl_DebugInfo;

/* 髋关节外骨骼控制器的全部可调参数。
 * 具体数值集中放在 Core/Src/main.c，学生调参时只改 main.c 顶部参数，
 * 不需要进入算法文件修改公式实现。
 */
typedef struct
{
    /* 公共时序、安全保护、零点校准参数。 */
    HipExoControl_Algorithm algorithm;
    float control_period_s;
    float motor_feedback_timeout_ms;
    uint32_t motor_enable_retry_ms;
    uint32_t motor_enable_command_interval_ms;
    float zero_calibration_settle_ms;
    uint16_t zero_calibration_sample_count;
    float zero_calibration_sample_interval_ms;
    uint8_t imu_zero_calibration_enable;

    /* 两种振荡器共用的人体行走识别参数。 */
    float hip_diff_amp_min_rad;
    float hip_speed_min_rad_s;
    float antiphase_speed_min_rad_s;
    float imu_gyro_walk_min_dps;
    float imu_gyro_walk_max_dps;
    float imu_roll_max_deg;
    float imu_pitch_max_deg;
    float walk_conf_enter;
    float walk_conf_exit;
    float walk_enter_confirm_s;
    float walk_exit_confirm_s;
    float stop_torque_ramp_s;
    float gait_event_speed_rad_s;
    float gait_event_min_interval_s;
    float gait_event_timeout_s;
    uint8_t gait_event_min_count;
    float gait_quiet_speed_rad_s;
    float gait_quiet_timeout_s;
    uint8_t turn_suppression_enable;
    uint8_t turn_gyro_axis;
    float turn_gyro_axis_min_dps;
    float turn_gyro_axis_ratio;
    float turn_suppression_hold_s;
    float turn_confidence_cap;

    /* 两种振荡器共用的最终力矩后处理参数。 */
    float torque_limit_nm;
    float torque_rate_limit_nm_s;
    float torque_output_lpf_alpha;
    float left_torque_sign;
    float right_torque_sign;

    /*
 * 双侧独立相角 PO 参数。
     * 每侧相角按论文 arctan(theta_dot/theta) 分象限计算，
     * 助力按 tau = lambda * kappa * sin(phi + phase_offset) 计算。
     */
    float decoupled_po_angle_lpf_alpha;
    float decoupled_po_center_lpf_alpha;
    float decoupled_po_prediction_time_s;
    float decoupled_po_velocity_scale_s;
    float decoupled_po_left_input_sign;
    float decoupled_po_right_input_sign;
    float decoupled_po_left_torque_scale;
    float decoupled_po_right_torque_scale;
    float decoupled_po_torque_gain_nm;
    float decoupled_po_phase_offset_rad;
    float decoupled_po_left_phase_bias_rad;
    float decoupled_po_right_phase_bias_rad;

    /* 耦合式自适应 Hopf 振荡器参数。 */
    float coupled_eta;
    float coupled_epsilon;
    float coupled_lambda;
    float coupled_nu;
    float coupled_u0;
    float coupled_u_min;
    float coupled_u_max;
    float coupled_u_leak;
    float coupled_init_freq_hz;
    float coupled_min_freq_hz;
    float coupled_max_freq_hz;
    float coupled_input_deadzone_rad_s;
    float coupled_torque_gain_nm;
    float coupled_phase_offset_rad;
    float coupled_right_phase_bias_rad;
} HipExoControl_Config;

/*
 * 单侧独立相角 PO 的内部状态。
 * phase_rad：由 atan2(theta_dot, theta) 直接得到的当前相角，单位 rad。
 * phase_prev_rad：上一控制周期相角，用于计算仅供 VOFA+ 观察的瞬时步频。
 * omega_rad_s：相角变化率的绝对值，不参与 PO 力矩计算。
 * theta_filtered_rad：论文式(1)低通后的髋角 theta。
 * velocity_input_rad_s：参与相角计算、已经过方向和比例变换的 theta_dot。
 */
typedef struct
{
    float phase_rad;
    float phase_prev_rad;
    float omega_rad_s;
    float theta_filtered_rad;
    float theta_center_rad;
    float theta_phase_rad;
    float theta_predict_rad;
    float velocity_input_rad_s;
    uint8_t input_initialized;
} HipExoControl_DecoupledOsc;

/* 单侧耦合自适应 Hopf 振荡器内部状态。
 * x/y：振荡器在相平面上的状态，atan2(y, x) 可得到当前相位。
 * phase_rad：当前相位，单位 rad。
 * radius：当前半径 sqrt(x*x + y*y)，用于观察极限环是否稳定。
 * omega_rad_s：自适应角频率，单位 rad/s。
 * u：自适应目标幅值，用于决定 Hopf 极限环半径。
 */
typedef struct
{
    float x;
    float y;
    float phase_rad;
    float radius;
    float omega_rad_s;
    float u;
} HipExoControl_CoupledOsc;

/* 控制器运行时对象。
 * 正式控制和上机测试代码应各自使用独立 handle。外部用户代码不要直接修改这些字段，
 * 而应通过 Init/Reset/Update/GetOutput 这组函数访问。
 */
typedef struct
{
    HipExoControl_Config config;
    HipExoControl_Output output;
    HipExoControl_DebugInfo debug;
    HipExoControl_DecoupledOsc dec_left;
    HipExoControl_DecoupledOsc dec_right;
    HipExoControl_CoupledOsc coup_left;
    HipExoControl_CoupledOsc coup_right;
    float left_torque_prev;
    float right_torque_prev;
    float walk_ramp;
    float turn_suppression_timer_s;
    float walk_enter_timer_s;
    float walk_exit_timer_s;
    float gait_event_timer_s;
    float gait_quiet_timer_s;
    uint32_t gait_event_count;
    uint8_t gait_candidate_side;
    uint8_t gait_last_event_side;
    uint8_t initialized;
} HipExoControl_Handle;

/* 初始化控制器。
 * 输入：
 *   handle：调用者提供的运行时存储空间。
 *   config：控制器参数配置。函数内部会复制一份到 handle 中保存。
 * 输出：
 *   handle 被清零并初始化；PO 解耦算法首帧直接由传感器求相角，Hopf 耦合算法保留左右初始相位差 pi。
 */
void HipExoControl_Init(HipExoControl_Handle *handle, const HipExoControl_Config *config);

/* 复位控制器运行状态。
 * 会重置相位、频率、历史力矩、行走 ramp 和输出，但保留已经复制进 handle 的 config。
 * 反馈丢失、电机重新使能、重新零点校准或重新开始实验后，应调用该函数。
 */
void HipExoControl_Reset(HipExoControl_Handle *handle);

/* 执行一次控制器更新。
 * 输入：
 *   handle：已经初始化的控制器状态。
 *   input：减去软件零点后的电机角度、电机速度、实测力矩和 IMU 数据。
 * 输出：
 *   更新 handle->output，外部通过 HipExoControl_GetOutput() 读取。
 */
void HipExoControl_Update(HipExoControl_Handle *handle, const HipExoControl_Input *input);

/*
 * 只更新候选相位和力矩，不运行本库的实验性步态判断。
 */
void HipExoControl_UpdateCandidate(HipExoControl_Handle *handle,
                                   const HipExoControl_Input *input);

/* 返回 handle 内部最新输出的指针。
 * 该指针在同一个 handle 下一次 Reset/Update/Init 调用前有效。
 */
const HipExoControl_Output *HipExoControl_GetOutput(const HipExoControl_Handle *handle);

/* 返回 handle 内部最新调试信息的指针。
 * 该指针在同一个 handle 下一次 Reset/Update/Init 调用前有效。
 * VOFA+ 输出和上机测试代码通过它读取行走识别评分、振荡器中间状态等数据。
 */
const HipExoControl_DebugInfo *HipExoControl_GetDebugInfo(const HipExoControl_Handle *handle);

#ifdef __cplusplus
}
#endif

#endif
