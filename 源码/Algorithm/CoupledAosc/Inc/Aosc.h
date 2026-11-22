#ifndef __AOSC_H__
#define __AOSC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#ifndef AOSC_PI
#define AOSC_PI 3.14159265358979323846f
#endif

#define AOSC_TWO_PI (2.0f * AOSC_PI)

/* 振荡器内部幅值过渡状态。最终助力权限由 StartStop 模块决定。 */
typedef enum
{
    WALK_STATE_STOPPED = 0,
    WALK_STATE_STOP2WALK = 1,
    WALK_STATE_WALKING = 2,
    WALK_STATE_WALK2STOP = 3
} WalkState;

/* 单侧髋关节反馈，依次为相对零点角度、角速度和反馈力矩。 */
typedef struct
{
    float angle_rad;
    float velocity_rad_s;
    float torque_nm;
} AoscMotorData;

/*
 * 耦合自适应振荡器参数。
 * 基于 Xue 等 2019 年 IEEE RA-L 论文式(1)(2)，并加入差模相位闭环和工程力矩模板。
 * 参数由 Core/Src/main.c 统一配置。
 */
typedef struct
{
    float eta;
    float epsilon;
    float nu;

    float lambda;
    float u0_left;
    float u0_right;
    float u_leak;
    float u_min;
    float u_max;

    float torque_gain;
    float phase_offset;
    float min_freq;
    float max_freq;
    float F_deadzone;
    float input_lpf_alpha;
    float integration_step_s;

    /* 差模运动学相位对连续命令时钟做有限带宽校正。 */
    float phase_nominal_freq_hz;
    float phase_feedback_gain_s;
    float phase_correction_limit_rad_s;
    float phase_frequency_gain;
    float phase_frequency_leak;
    float phase_motion_min_rad;
    float torque_shape_exponent;
    float torque_slow_speed_scale;
    float torque_full_scale_freq_hz;

    float walk_threshold;
    float walk_transition_s;
    float walk_enter_transition_s;
    float walk_exit_transition_s;
    float amplitude_ref_nm;
    uint16_t phase_avg_len;
} PaperOscillatorParams;

/* 单侧 Hopf 状态。 */
typedef struct
{
    float x;
    float y;
    float phase;
    float frequency;
} PaperOscillatorState;

/* 双侧耦合振荡器状态和可观测量。 */
typedef struct
{
    PaperOscillatorParams params;
    PaperOscillatorState left_osc;
    PaperOscillatorState right_osc;

    float u_left;
    float u_right;
    float estimated_freq;
    float dt;

    float debug_rL;
    float debug_rR;
    float debug_left_raw_phase;
    float debug_right_raw_phase;
    float command_phase_unwrapped;
    float command_frequency_rad_s;
    float phase_observation_rad;
    float phase_error_rad;
    float phase_correction_rad_s;
    float differential_motion_radius;
    uint32_t numeric_fault_count;
    uint8_t output_valid;
    float left_velocity_teaching;
    float right_velocity_teaching;

    float Lp_Rp;
    float Lp_Rp_raw;

    WalkState walk_state;
    uint8_t walk_gate_allowed;
    float statetimer1;
    float statetimer2;
    float current_amplitude;
    float saved_amplitude;
} PaperOscillatorController;

/* 控制周期观测器。 */
typedef struct
{
    float target_dt;
    float actual_dt;
    float min_dt;
    float max_dt;
    uint32_t last_tick;
} DtManager;

/* 初始化耦合振荡器。 */
void AOSC_PaperOsc_Init(PaperOscillatorController *posc,
                        const PaperOscillatorParams *params,
                        float control_freq_hz);

/* 保留配置并清除运行状态。 */
void AOSC_PaperOsc_Reset(PaperOscillatorController *posc);

/* 用左右髋反馈更新一次振荡器。 */
void AOSC_PaperOsc_Update(PaperOscillatorController *posc,
                          const AoscMotorData *left_data,
                          const AoscMotorData *right_data,
                          DtManager *mandt);

/* 设置内部幅值过渡许可；StartStop 仍拥有最终力矩权限。 */
void AOSC_PaperOsc_SetWalkGate(PaperOscillatorController *posc, uint8_t allowed);

/* 在启动渐入的零力矩端点用当前差模运动对齐共享命令相位。 */
void AOSC_PaperOsc_AlignCommandPhase(PaperOscillatorController *posc,
                                     const AoscMotorData *left_data,
                                     const AoscMotorData *right_data);

/* 返回最近一次更新是否产生可用的相位和力矩参考。 */
uint8_t AOSC_PaperOsc_OutputValid(const PaperOscillatorController *posc);

/* 返回最新左右候选力矩。 */
void AOSC_PaperOsc_GetTorque(PaperOscillatorController *posc,
                             float *left_torque,
                             float *right_torque);

/* 初始化并更新控制周期观测器。 */
void DtManager_Init(DtManager *manager, float control_freq_hz);
float DtManager_Update(DtManager *manager);

#ifdef __cplusplus
}
#endif

#endif
