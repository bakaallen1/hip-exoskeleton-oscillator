#ifndef HIP_EXO_START_STOP_H
#define HIP_EXO_START_STOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    HIP_EXO_START_STOP_WAIT_START = 0,
    HIP_EXO_START_STOP_ACTIVE = 1,
    HIP_EXO_START_STOP_RELEASE_DOWN = 2,
    HIP_EXO_START_STOP_WAIT_QUIET = 3,
    HIP_EXO_START_STOP_RESUME_UP = 4
} HipExoStartStop_State;

typedef enum
{
    HIP_EXO_STOP_REASON_NONE = 0,
    HIP_EXO_STOP_REASON_QUIET = 1,
    HIP_EXO_STOP_REASON_COMMON_MOTION = 2,
    HIP_EXO_STOP_REASON_UNILATERAL_MOTION = 3,
    HIP_EXO_STOP_REASON_IMU_DROPOUT = 4,
    HIP_EXO_STOP_REASON_OSCILLATOR_INVALID = 5,
    HIP_EXO_STOP_REASON_PHASE_MOTION_LOST = 6,
    HIP_EXO_STOP_REASON_SELF_OSCILLATION = 7,
    HIP_EXO_STOP_REASON_PHASE_CHASE = 8
} HipExoStartStop_StopReason;

/* 只保留需要集中设置的物理量；相关性和持续时间常数是框架内部固定值，
 * 不要求穿戴者逐项调参。 */
typedef struct
{
    float control_period_s;
    float start_speed_rad_s;
    float start_excursion_rad;
    float rearm_quiet_s;
    float restart_motion_arm_s;
} HipExoStartStop_Config;

typedef struct
{
    float left_angle_rad;
    float right_angle_rad;
    float left_velocity_rad_s;
    float right_velocity_rad_s;
    float imu_gyro_energy_dps;
    float left_human_command_nm;
    float right_human_command_nm;
    float left_candidate_human_nm;
    float right_candidate_human_nm;
    float phase_frequency_hz;
    float differential_motion_radius_rad;
    float phase_correction_rad_s;
    uint8_t oscillator_valid;
    uint8_t phase_motion_valid;
} HipExoStartStop_Input;

typedef struct
{
    HipExoStartStop_State state;
    HipExoStartStop_StopReason stop_reason;
    float assist_scale;
    uint8_t pre_release_active;
    uint8_t torque_override_active;
    float left_override_human_nm;
    float right_override_human_nm;
} HipExoStartStop_Output;

typedef struct
{
    float speed_rms_rad_s;
    float left_speed_rms_rad_s;
    float right_speed_rms_rad_s;
    float bilateral_balance;
    float velocity_correlation;
    float common_diff_ratio;
    float left_torque_velocity_correlation;
    float right_torque_velocity_correlation;
    float torque_velocity_correlation;
    float instantaneous_power_w;
    float motor_drive_ratio;
    float positive_work_j;
    float absolute_work_j;
    float start_excursion_rad;
    float start_left_excursion_rad;
    float start_right_excursion_rad;
    float start_confirm_s;
    float stop_confirm_s;
    float exclusion_confirm_s;
    float pre_release_progress;
    float self_oscillation_progress;
    float early_stop_progress;
    float imu_envelope_dps;
    float state_time_s;
    uint8_t common_mode_shape;
    uint8_t unilateral_shape;
    uint8_t imu_dropout_shape;
    uint8_t phase_motion_lost_shape;
    uint8_t self_oscillation_shape;
    uint8_t start_activity;
    uint8_t gait_established;
    uint32_t start_count;
    uint32_t stop_count;
    uint32_t release_count;
} HipExoStartStop_Debug;

typedef struct
{
    HipExoStartStop_Config config;
    HipExoStartStop_Output output;
    HipExoStartStop_Debug debug;

    float left_energy;
    float right_energy;
    float cross_energy;
    float common_energy;
    float differential_energy;
    float left_command_energy;
    float right_command_energy;
    float left_command_velocity;
    float right_command_velocity;
    float positive_work_j;
    float absolute_work_j;
    float start_angle_min[2];
    float start_angle_max[2];
    float start_diff_angle_min;
    float start_diff_angle_max;
    float start_window_s;
    float start_confirm_s;
    float stop_confirm_s;
    float common_confirm_s;
    float unilateral_confirm_s;
    float imu_dropout_confirm_s;
    float phase_motion_lost_confirm_s;
    float self_oscillation_confirm_s;
    float early_stop_confirm_s;
    float quiet_confirm_s;
    float ordinary_gait_score_s;
    float imu_raw_history[3];
    float imu_envelope_dps;
    uint8_t imu_history_count;
    uint8_t imu_history_index;
    float release_left_human_nm;
    float release_right_human_nm;
    float release_entry_assist_scale;
    float pre_release_left_human_nm;
    float pre_release_right_human_nm;
    float pre_release_recover_left_human_nm;
    float pre_release_recover_right_human_nm;
    float pre_release_recover_s;
    float pre_release_recover_start_scale;
    float pre_release_floor_scale;
    uint8_t pre_release_latched;
    uint8_t pre_release_recovering;
    uint8_t start_collecting;
    uint8_t gait_established;
} HipExoStartStop_Handle;

void HipExoStartStop_Init(HipExoStartStop_Handle *handle,
                          const HipExoStartStop_Config *config);
void HipExoStartStop_Reset(HipExoStartStop_Handle *handle);
void HipExoStartStop_Update(HipExoStartStop_Handle *handle,
                            const HipExoStartStop_Input *input);
const HipExoStartStop_Output *HipExoStartStop_GetOutput(
    const HipExoStartStop_Handle *handle);
const HipExoStartStop_Debug *HipExoStartStop_GetDebug(
    const HipExoStartStop_Handle *handle);

#ifdef __cplusplus
}
#endif

#endif
