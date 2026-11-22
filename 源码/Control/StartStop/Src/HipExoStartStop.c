#include "HipExoStartStop.h"

#include <math.h>
#include <string.h>

#define START_STOP_EPS                         1.0e-6f
#define START_STOP_FEATURE_TIME_S              0.20f
#define START_STOP_START_ARM_SPEED_RAD_S       0.18f
#define START_STOP_START_WINDOW_S              0.70f
#define START_STOP_START_CONFIRM_S             0.10f
#define START_STOP_START_COMMON_DIFF_MAX       3.0f
#define START_STOP_START_BALANCE_MIN           0.18f
#define START_STOP_IMU_MOTION_DPS              8.0f
#define START_STOP_QUIET_SPEED_RAD_S           0.14f
#define START_STOP_QUIET_CONFIRM_S             0.14f
#define START_STOP_EXCLUSION_ARM_S             0.35f
#define START_STOP_NON_GAIT_SPEED_RAD_S        0.30f
#define START_STOP_COMMON_CORRELATION           0.85f
#define START_STOP_COMMON_DIFF_RATIO            5.0f
#define START_STOP_COMMON_CONFIRM_S             0.13f
#define START_STOP_UNILATERAL_BALANCE_MAX       0.22f
#define START_STOP_UNILATERAL_CONFIRM_S         0.18f
#define START_STOP_DROPOUT_SPEED_RAD_S           0.35f
#define START_STOP_DROPOUT_IMU_DPS              12.0f
#define START_STOP_DROPOUT_CONFIRM_S             0.10f
#define START_STOP_PHASE_MOTION_LOST_CONFIRM_S   0.05f
#define START_STOP_SELF_OSC_FREQ_MIN_HZ            1.35f
#define START_STOP_SELF_OSC_SPEED_MAX_RAD_S        1.35f
#define START_STOP_SELF_OSC_CORRELATION_MAX       -0.80f
#define START_STOP_SELF_OSC_RADIUS_MAX_RAD         0.20f

#define START_STOP_SELF_OSC_CONFIRM_S              0.25f      //自激确认时间

#define START_STOP_ORDINARY_FREQ_MAX_HZ             1.35f
#define START_STOP_ORDINARY_SPEED_MIN_RAD_S         1.35f
#define START_STOP_ORDINARY_RADIUS_MIN_RAD          0.18f
#define START_STOP_ORDINARY_SCORE_CONFIRM_S         1.00f
#define START_STOP_ORDINARY_SCORE_DECAY             0.50f
#define START_STOP_PHASE_CHASE_SPEED_MAX_RAD_S      1.50f
#define START_STOP_PHASE_CHASE_CORRELATION_MAX     -0.10f
#define START_STOP_PHASE_CHASE_CORRECTION_MIN_RAD_S 2.00f
#define START_STOP_PHASE_CHASE_RADIUS_MAX_RAD       0.22f
#define START_STOP_PHASE_CHASE_CONFIRM_S            0.10f
#define START_STOP_IMU_ATTACK_S                  0.05f
#define START_STOP_IMU_RELEASE_S                 0.25f
#define START_STOP_RELEASE_DOWN_S              0.18f
#define START_STOP_PRE_RELEASE_RECOVER_S        0.12f
#define START_STOP_RESUME_UP_S                 0.12f
#define START_STOP_REARM_SPEED_RAD_S           0.12f

static float start_stop_clampf(float value, float min_value, float max_value)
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

static float start_stop_smoothstep01(float value)
{
    const float x = start_stop_clampf(value, 0.0f, 1.0f);
    /* 五次 minimum-jerk 曲线：两端速度、加速度均为零。 */
    return x * x * x * (x * (x * 6.0f - 15.0f) + 10.0f);
}

static float start_stop_median3(float a, float b, float c)
{
    if (a > b)
    {
        const float tmp = a;
        a = b;
        b = tmp;
    }
    if (b > c)
    {
        const float tmp = b;
        b = c;
        c = tmp;
    }
    return (a > b) ? a : b;
}

static void start_stop_enter(HipExoStartStop_Handle *handle,
                             HipExoStartStop_State state)
{
    handle->output.state = state;
    handle->debug.state_time_s = 0.0f;
    handle->start_confirm_s = 0.0f;
    handle->stop_confirm_s = 0.0f;
    handle->common_confirm_s = 0.0f;
    handle->unilateral_confirm_s = 0.0f;
    handle->imu_dropout_confirm_s = 0.0f;
    handle->phase_motion_lost_confirm_s = 0.0f;
    handle->self_oscillation_confirm_s = 0.0f;
    handle->early_stop_confirm_s = 0.0f;
    handle->quiet_confirm_s = 0.0f;
    handle->debug.pre_release_progress = 0.0f;
    /* 进入RELEASE后把已确认的1.0保留到卸力结束，串口能明确看到触发点。 */
    if (state != HIP_EXO_START_STOP_RELEASE_DOWN)
    {
        handle->debug.self_oscillation_progress = 0.0f;
        handle->debug.early_stop_progress = 0.0f;
        handle->ordinary_gait_score_s = 0.0f;
        handle->gait_established = 0U;
        handle->debug.gait_established = 0U;
    }
    handle->pre_release_latched = 0U;
    handle->pre_release_recovering = 0U;
    handle->pre_release_recover_s = 0.0f;

    if ((state == HIP_EXO_START_STOP_WAIT_START) ||
        (state == HIP_EXO_START_STOP_WAIT_QUIET))
    {
        /* 两条起步入口都必须从当前零力矩阶段重新采集，不能沿用上一轮极值。 */
        handle->start_collecting = 0U;
        handle->start_window_s = 0.0f;
        handle->debug.exclusion_confirm_s = 0.0f;
    }
    else if (state == HIP_EXO_START_STOP_ACTIVE)
    {
        handle->positive_work_j = 0.0f;
        handle->absolute_work_j = 0.0f;
        handle->debug.motor_drive_ratio = 0.0f;
        handle->debug.positive_work_j = 0.0f;
        handle->debug.absolute_work_j = 0.0f;
        handle->debug.exclusion_confirm_s = 0.0f;
    }
}

static void start_stop_begin_collection(HipExoStartStop_Handle *handle,
                                        const HipExoStartStop_Input *input)
{
    handle->start_collecting = 1U;
    handle->start_window_s = 0.0f;
    handle->start_confirm_s = 0.0f;
    handle->start_angle_min[0] = input->left_angle_rad;
    handle->start_angle_max[0] = input->left_angle_rad;
    handle->start_angle_min[1] = input->right_angle_rad;
    handle->start_angle_max[1] = input->right_angle_rad;
    handle->start_diff_angle_min = input->left_angle_rad -
                                   input->right_angle_rad;
    handle->start_diff_angle_max = handle->start_diff_angle_min;
}

static void start_stop_update_features(HipExoStartStop_Handle *handle,
                                       const HipExoStartStop_Input *input,
                                       float dt)
{
    const float alpha = dt / (START_STOP_FEATURE_TIME_S + dt);
    const float left_v = input->left_velocity_rad_s;
    const float right_v = input->right_velocity_rad_s;
    const float common_v = 0.5f * (left_v + right_v);
    const float differential_v = 0.5f * (left_v - right_v);
    const float left_command = input->left_human_command_nm;
    const float right_command = input->right_human_command_nm;
    float left_torque_velocity_correlation;
    float right_torque_velocity_correlation;
    float imu_sample;
    float imu_filtered;
    float imu_tau_s;

    handle->left_energy += alpha * (left_v * left_v - handle->left_energy);
    handle->right_energy += alpha * (right_v * right_v - handle->right_energy);
    handle->cross_energy += alpha *
                            (left_v * right_v - handle->cross_energy);
    handle->common_energy += alpha *
                             (common_v * common_v - handle->common_energy);
    handle->differential_energy += alpha *
        (differential_v * differential_v - handle->differential_energy);
    handle->left_command_energy += alpha *
        (left_command * left_command - handle->left_command_energy);
    handle->right_command_energy += alpha *
        (right_command * right_command - handle->right_command_energy);
    handle->left_command_velocity += alpha *
        (left_command * left_v - handle->left_command_velocity);
    handle->right_command_velocity += alpha *
        (right_command * right_v - handle->right_command_velocity);

    handle->debug.speed_rms_rad_s =
        sqrtf(0.5f * (handle->left_energy + handle->right_energy));
    handle->debug.left_speed_rms_rad_s =
        sqrtf(handle->left_energy + START_STOP_EPS);
    handle->debug.right_speed_rms_rad_s =
        sqrtf(handle->right_energy + START_STOP_EPS);
    handle->debug.bilateral_balance =
        fminf(handle->debug.left_speed_rms_rad_s,
              handle->debug.right_speed_rms_rad_s) /
        (fmaxf(handle->debug.left_speed_rms_rad_s,
               handle->debug.right_speed_rms_rad_s) + START_STOP_EPS);
    handle->debug.velocity_correlation = handle->cross_energy /
        sqrtf(handle->left_energy * handle->right_energy + START_STOP_EPS);
    handle->debug.common_diff_ratio = handle->common_energy /
        (handle->differential_energy + 0.02f);
    left_torque_velocity_correlation = handle->left_command_velocity /
        sqrtf(handle->left_command_energy * handle->left_energy +
              START_STOP_EPS);
    right_torque_velocity_correlation = handle->right_command_velocity /
        sqrtf(handle->right_command_energy * handle->right_energy +
              START_STOP_EPS);
    handle->debug.left_torque_velocity_correlation =
        left_torque_velocity_correlation;
    handle->debug.right_torque_velocity_correlation =
        right_torque_velocity_correlation;
    handle->debug.torque_velocity_correlation = fminf(
        left_torque_velocity_correlation,
        right_torque_velocity_correlation);

    /* I45 的三轴绝对值和有单点尖峰。先取最近三点中值，再做快升慢降
     * 包络：动作一来立即跟上，动作结束后平滑回落，供启停判定使用。 */
    imu_sample = fmaxf(input->imu_gyro_energy_dps, 0.0f);
    handle->imu_raw_history[handle->imu_history_index] = imu_sample;
    handle->imu_history_index = (uint8_t)((handle->imu_history_index + 1U) % 3U);
    if (handle->imu_history_count < 3U)
    {
        handle->imu_history_count++;
        imu_filtered = imu_sample;
    }
    else
    {
        imu_filtered = start_stop_median3(handle->imu_raw_history[0],
                                           handle->imu_raw_history[1],
                                           handle->imu_raw_history[2]);
    }
    if (handle->imu_history_count <= 1U)
    {
        handle->imu_envelope_dps = imu_filtered;
    }
    else
    {
        imu_tau_s = (imu_filtered > handle->imu_envelope_dps) ?
                    START_STOP_IMU_ATTACK_S : START_STOP_IMU_RELEASE_S;
        handle->imu_envelope_dps += dt / (imu_tau_s + dt) *
                                    (imu_filtered - handle->imu_envelope_dps);
    }
    handle->debug.imu_envelope_dps = handle->imu_envelope_dps;

    /* 动作拓扑标志始终可见：待机时也能在串口上直接区分
     * 双侧同向动作、单侧动作和腿动/躯干IMU掉落。确认计时仅在ACTIVE中累加。 */
    handle->debug.common_mode_shape =
        ((handle->debug.speed_rms_rad_s >= START_STOP_NON_GAIT_SPEED_RAD_S) &&
         (handle->debug.velocity_correlation >= START_STOP_COMMON_CORRELATION) &&
         (handle->debug.common_diff_ratio >= START_STOP_COMMON_DIFF_RATIO)) ? 1U : 0U;
    handle->debug.unilateral_shape =
        ((handle->debug.speed_rms_rad_s >= START_STOP_NON_GAIT_SPEED_RAD_S) &&
         (handle->debug.bilateral_balance <=
          START_STOP_UNILATERAL_BALANCE_MAX)) ? 1U : 0U;
    handle->debug.imu_dropout_shape =
        ((handle->debug.speed_rms_rad_s >= START_STOP_DROPOUT_SPEED_RAD_S) &&
         (handle->debug.imu_envelope_dps < START_STOP_DROPOUT_IMU_DPS)) ? 1U : 0U;

    /* 数据33的停不下不是普通余摆：人停步后PLL频率被推到高位，电机又
     * 维持小幅、低速、近乎完美反相的双腿运动。四个量同时出现才标记，
     * 用来识别控制器把自身输出重新当作步态输入的因果闭环。 */
    handle->debug.self_oscillation_shape =
        ((input->phase_frequency_hz >= START_STOP_SELF_OSC_FREQ_MIN_HZ) &&
         (handle->debug.speed_rms_rad_s <=
          START_STOP_SELF_OSC_SPEED_MAX_RAD_S) &&
         (handle->debug.velocity_correlation <=
          START_STOP_SELF_OSC_CORRELATION_MAX) &&
         (input->differential_motion_radius_rad <=
          START_STOP_SELF_OSC_RADIUS_MAX_RAD)) ? 1U : 0U;
}

static uint8_t start_stop_is_quiet(const HipExoStartStop_Handle *handle)
{
    return ((handle->debug.speed_rms_rad_s <= START_STOP_QUIET_SPEED_RAD_S) &&
            (handle->debug.imu_envelope_dps < START_STOP_IMU_MOTION_DPS)) ? 1U : 0U;
}

static void start_stop_update_wait_start(HipExoStartStop_Handle *handle,
                                         const HipExoStartStop_Input *input,
                                         float dt)
{
    const float speed_max = fmaxf(fabsf(input->left_velocity_rad_s),
                                  fabsf(input->right_velocity_rad_s));
    const float diff_angle = input->left_angle_rad - input->right_angle_rad;
    float left_excursion;
    float right_excursion;
    float excursion;
    float excursion_balance;
    float diff_excursion;
    uint8_t start_valid;

    if ((handle->start_collecting == 0U) &&
        (speed_max >= START_STOP_START_ARM_SPEED_RAD_S))
    {
        start_stop_begin_collection(handle, input);
    }
    if (handle->start_collecting == 0U)
    {
        return;
    }

    handle->start_window_s += dt;
    handle->start_angle_min[0] = fminf(handle->start_angle_min[0],
                                      input->left_angle_rad);
    handle->start_angle_max[0] = fmaxf(handle->start_angle_max[0],
                                      input->left_angle_rad);
    handle->start_angle_min[1] = fminf(handle->start_angle_min[1],
                                      input->right_angle_rad);
    handle->start_angle_max[1] = fmaxf(handle->start_angle_max[1],
                                      input->right_angle_rad);
    handle->start_diff_angle_min = fminf(handle->start_diff_angle_min,
                                         diff_angle);
    handle->start_diff_angle_max = fmaxf(handle->start_diff_angle_max,
                                         diff_angle);
    left_excursion = handle->start_angle_max[0] - handle->start_angle_min[0];
    right_excursion = handle->start_angle_max[1] - handle->start_angle_min[1];
    excursion = fmaxf(left_excursion, right_excursion);
    excursion_balance = fminf(left_excursion, right_excursion) /
                        (excursion + START_STOP_EPS);
    diff_excursion = handle->start_diff_angle_max -
                     handle->start_diff_angle_min;
    handle->debug.start_excursion_rad = excursion;
    handle->debug.start_left_excursion_rad = left_excursion;
    handle->debug.start_right_excursion_rad = right_excursion;

    start_valid = ((speed_max >= handle->config.start_speed_rad_s) &&
                   (excursion >= handle->config.start_excursion_rad) &&
                   (left_excursion >= handle->config.start_excursion_rad) &&
                   (right_excursion >= handle->config.start_excursion_rad) &&
                   (excursion_balance >= START_STOP_START_BALANCE_MIN) &&
                   (diff_excursion >= handle->config.start_excursion_rad) &&
                   (handle->debug.common_diff_ratio <=
                    START_STOP_START_COMMON_DIFF_MAX) &&
                   (handle->debug.imu_envelope_dps >= START_STOP_IMU_MOTION_DPS)) ?
                  1U : 0U;
    handle->start_confirm_s = (start_valid != 0U) ?
                              (handle->start_confirm_s + dt) :
                              fmaxf(handle->start_confirm_s - dt, 0.0f);

    if (handle->start_confirm_s >= START_STOP_START_CONFIRM_S)
    {
        handle->debug.start_count++;
        handle->output.stop_reason = HIP_EXO_STOP_REASON_NONE;
        start_stop_enter(handle, HIP_EXO_START_STOP_RESUME_UP);
    }
    else if (handle->start_window_s >= START_STOP_START_WINDOW_S)
    {
        handle->start_collecting = 0U;
        handle->start_window_s = 0.0f;
        handle->start_confirm_s = 0.0f;
    }
}

static void start_stop_begin_release(HipExoStartStop_Handle *handle,
                                     const HipExoStartStop_Input *input)
{
    /* 锁存上一周期真实已发送的人体坐标力矩。RELEASE期间不再读取
     * 继续演化的振荡器候选，防止卸力途中翻向或重新增大。 */
    handle->release_left_human_nm = input->left_human_command_nm;
    handle->release_right_human_nm = input->right_human_command_nm;
    handle->release_entry_assist_scale =
        (handle->pre_release_latched != 0U) ?
        (handle->pre_release_floor_scale +
         (1.0f - handle->pre_release_floor_scale) *
            (1.0f - start_stop_smoothstep01(
                handle->debug.pre_release_progress))) : 1.0f;
    handle->debug.release_count++;
    start_stop_enter(handle, HIP_EXO_START_STOP_RELEASE_DOWN);
}

static void start_stop_update_active(HipExoStartStop_Handle *handle,
                                     const HipExoStartStop_Input *input,
                                     float dt)
{
    const float power =
        input->left_human_command_nm * input->left_velocity_rad_s +
        input->right_human_command_nm * input->right_velocity_rad_s;
    const float absolute_power =
        fabsf(input->left_human_command_nm * input->left_velocity_rad_s) +
        fabsf(input->right_human_command_nm * input->right_velocity_rad_s);
    const uint8_t armed =
        (handle->debug.state_time_s >= START_STOP_EXCLUSION_ARM_S) ? 1U : 0U;
    const uint8_t common_mode_shape =
        ((armed != 0U) && (handle->debug.common_mode_shape != 0U)) ? 1U : 0U;
    const uint8_t unilateral_shape =
        ((armed != 0U) && (handle->debug.unilateral_shape != 0U)) ? 1U : 0U;
    const uint8_t imu_dropout_shape =
        ((armed != 0U) && (handle->debug.imu_dropout_shape != 0U)) ? 1U : 0U;
    const uint8_t phase_motion_lost_shape =
        ((armed != 0U) && (input->phase_motion_valid == 0U)) ? 1U : 0U;
    const uint8_t self_oscillation_shape =
        ((armed != 0U) &&
         (handle->debug.self_oscillation_shape != 0U)) ? 1U : 0U;
    const uint8_t ordinary_gait_shape =
        ((input->phase_frequency_hz <= START_STOP_ORDINARY_FREQ_MAX_HZ) &&
         (handle->debug.speed_rms_rad_s >=
          START_STOP_ORDINARY_SPEED_MIN_RAD_S) &&
         (input->differential_motion_radius_rad >=
          START_STOP_ORDINARY_RADIUS_MIN_RAD)) ? 1U : 0U;
    uint8_t phase_chase_shape;
    float pre_release_progress;
    float pre_release_floor_scale;

    /* 数据32已经出现过振荡器数值失效：立即锁存上一周期真实力矩，
     * 交给现有S形卸力，不再让无效相位参与候选力矩。 */
    if (input->oscillator_valid == 0U)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_OSCILLATOR_INVALID;
        start_stop_begin_release(handle, input);
        return;
    }

    handle->debug.instantaneous_power_w = power;

    /* 先记住本轮已经出现过稳定、足幅的普通行走，再允许使用快速停步分支。
     * 该记忆只在本轮ACTIVE有效，小幅原地抖腿不会继承上一轮的资格。 */
    if (handle->gait_established == 0U)
    {
        handle->ordinary_gait_score_s = (ordinary_gait_shape != 0U) ?
            fminf(handle->ordinary_gait_score_s + dt,
                  START_STOP_ORDINARY_SCORE_CONFIRM_S) :
            fmaxf(handle->ordinary_gait_score_s -
                  START_STOP_ORDINARY_SCORE_DECAY * dt, 0.0f);
        if (handle->ordinary_gait_score_s >=
            START_STOP_ORDINARY_SCORE_CONFIRM_S)
        {
            handle->gait_established = 1U;
        }
    }
    handle->debug.gait_established = handle->gait_established;
    phase_chase_shape =
        ((armed != 0U) &&
         (handle->gait_established != 0U) &&
         (handle->debug.speed_rms_rad_s <=
          START_STOP_PHASE_CHASE_SPEED_MAX_RAD_S) &&
         (handle->debug.velocity_correlation <=
          START_STOP_PHASE_CHASE_CORRELATION_MAX) &&
         (input->phase_correction_rad_s >=
          START_STOP_PHASE_CHASE_CORRECTION_MIN_RAD_S) &&
         (input->differential_motion_radius_rad <=
          START_STOP_PHASE_CHASE_RADIUS_MAX_RAD)) ? 1U : 0U;

    handle->quiet_confirm_s = (start_stop_is_quiet(handle) != 0U) ?
                              (handle->quiet_confirm_s + dt) : 0.0f;
    handle->positive_work_j += fmaxf(power, 0.0f) * dt;
    handle->absolute_work_j += absolute_power * dt;
    handle->debug.motor_drive_ratio = handle->positive_work_j /
        (handle->absolute_work_j + 0.03f);
    handle->debug.positive_work_j = handle->positive_work_j;
    handle->debug.absolute_work_j = handle->absolute_work_j;
    handle->common_confirm_s = (common_mode_shape != 0U) ?
        handle->common_confirm_s + dt : 0.0f;
    handle->unilateral_confirm_s = (unilateral_shape != 0U) ?
        handle->unilateral_confirm_s + dt : 0.0f;
    handle->imu_dropout_confirm_s = (imu_dropout_shape != 0U) ?
        handle->imu_dropout_confirm_s + dt : 0.0f;
    handle->phase_motion_lost_confirm_s = (phase_motion_lost_shape != 0U) ?
        handle->phase_motion_lost_confirm_s + dt : 0.0f;
    handle->self_oscillation_confirm_s = (self_oscillation_shape != 0U) ?
        handle->self_oscillation_confirm_s + dt : 0.0f;
    handle->early_stop_confirm_s = (phase_chase_shape != 0U) ?
        handle->early_stop_confirm_s + dt : 0.0f;
    handle->debug.self_oscillation_progress = start_stop_clampf(
        handle->self_oscillation_confirm_s /
        START_STOP_SELF_OSC_CONFIRM_S, 0.0f, 1.0f);
    handle->debug.early_stop_progress = start_stop_clampf(
        handle->early_stop_confirm_s /
        START_STOP_PHASE_CHASE_CONFIRM_S, 0.0f, 1.0f);
    handle->debug.phase_motion_lost_shape = phase_motion_lost_shape;
    handle->stop_confirm_s = fmaxf(handle->common_confirm_s,
        fmaxf(handle->unilateral_confirm_s,
              fmaxf(handle->imu_dropout_confirm_s,
                    fmaxf(handle->phase_motion_lost_confirm_s,
                          fmaxf(handle->self_oscillation_confirm_s,
                                handle->early_stop_confirm_s)))));
    handle->debug.exclusion_confirm_s = handle->stop_confirm_s;

    /* 不等到0.10~0.18 s确认完才开始撤力。从第一个“正在停步/非步态”
     * 证据开始，锁住上一个已发送力矩，按同一条S形曲线单调降到0。 */
    pre_release_progress = fmaxf(
        handle->quiet_confirm_s / START_STOP_QUIET_CONFIRM_S,
        fmaxf(handle->common_confirm_s / START_STOP_COMMON_CONFIRM_S,
              fmaxf(handle->unilateral_confirm_s /
                        START_STOP_UNILATERAL_CONFIRM_S,
                    fmaxf(handle->imu_dropout_confirm_s /
                            START_STOP_DROPOUT_CONFIRM_S,
                          handle->phase_motion_lost_confirm_s /
                            START_STOP_PHASE_MOTION_LOST_CONFIRM_S))));
    pre_release_progress = start_stop_clampf(pre_release_progress, 0.0f, 1.0f);
    /* 静止或差模消失是直接停步证据，预段可降到0；共模/单腿/IMU形态
     * 在正常行走中偶有短脉冲，确认前最低保留30%，确认后仍会完整降零。 */
    pre_release_floor_scale =
        ((handle->quiet_confirm_s > 0.0f) ||
         (handle->phase_motion_lost_confirm_s > 0.0f)) ? 0.0f : 0.30f;
    if (pre_release_progress > 0.0f)
    {
        handle->pre_release_recovering = 0U;
        handle->pre_release_recover_s = 0.0f;
        if (handle->pre_release_latched == 0U)
        {
            handle->pre_release_left_human_nm = input->left_human_command_nm;
            handle->pre_release_right_human_nm = input->right_human_command_nm;
            handle->pre_release_floor_scale = pre_release_floor_scale;
            handle->pre_release_latched = 1U;
        }
        else
        {
            handle->pre_release_floor_scale = fminf(
                handle->pre_release_floor_scale,
                pre_release_floor_scale);
        }
        handle->debug.pre_release_progress = fmaxf(
            handle->debug.pre_release_progress,
            pre_release_progress);
    }
    else if (handle->pre_release_latched != 0U)
    {
        /* 排除证据只是短暂出现时，从当前真实力矩平滑融回当前候选，
         * 不在下一拍直接恢复满幅助力。 */
        handle->pre_release_recover_left_human_nm =
            input->left_human_command_nm;
        handle->pre_release_recover_right_human_nm =
            input->right_human_command_nm;
        handle->pre_release_recover_start_scale =
            handle->pre_release_floor_scale +
            (1.0f - handle->pre_release_floor_scale) *
                (1.0f - start_stop_smoothstep01(
                    handle->debug.pre_release_progress));
        handle->pre_release_latched = 0U;
        handle->pre_release_recovering = 1U;
        handle->pre_release_recover_s = 0.0f;
        handle->debug.pre_release_progress = 0.0f;
    }
    else if (handle->pre_release_recovering != 0U)
    {
        handle->pre_release_recover_s += dt;
        if (handle->pre_release_recover_s >= START_STOP_PRE_RELEASE_RECOVER_S)
        {
            handle->pre_release_recovering = 0U;
            handle->pre_release_recover_s = START_STOP_PRE_RELEASE_RECOVER_S;
        }
    }

    /* 已经建立过正常步态后，若速度和运动半径开始衰减，同时PLL以正向上限
     * 追赶余摆，先于成熟自激签名进入同一条不可取消S形卸力。确认过程不参与
     * 预卸力，所以正常行走里的短脉冲不会改变当前助力手感。 */
    if (handle->early_stop_confirm_s >= START_STOP_PHASE_CHASE_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_PHASE_CHASE;
        start_stop_begin_release(handle, input);
    }
    /* 自激签名必须在当前助力不变时连续观察满0.25 s；若从首个样本就预卸力，
     * 检测器会改变自己的证据并可能反复恢复。确认后直接进入不可取消的S形
     * 卸力，再由WAIT_QUIET要求零力矩下真实静止，切断退出后自动重燃。 */
    else if (handle->self_oscillation_confirm_s >=
        START_STOP_SELF_OSC_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_SELF_OSCILLATION;
        start_stop_begin_release(handle, input);
    }
    else if (handle->quiet_confirm_s >= START_STOP_QUIET_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_QUIET;
        start_stop_begin_release(handle, input);
    }
    else if (handle->unilateral_confirm_s >= START_STOP_UNILATERAL_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_UNILATERAL_MOTION;
        start_stop_begin_release(handle, input);
    }
    else if (handle->common_confirm_s >= START_STOP_COMMON_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_COMMON_MOTION;
        start_stop_begin_release(handle, input);
    }
    else if (handle->imu_dropout_confirm_s >= START_STOP_DROPOUT_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_IMU_DROPOUT;
        start_stop_begin_release(handle, input);
    }
    else if (handle->phase_motion_lost_confirm_s >=
             START_STOP_PHASE_MOTION_LOST_CONFIRM_S)
    {
        handle->output.stop_reason = HIP_EXO_STOP_REASON_PHASE_MOTION_LOST;
        start_stop_begin_release(handle, input);
    }
}

static void start_stop_update_release(HipExoStartStop_Handle *handle)
{
    if (handle->debug.state_time_s >= START_STOP_RELEASE_DOWN_S)
    {
        handle->debug.stop_count++;
        start_stop_enter(handle, HIP_EXO_START_STOP_WAIT_QUIET);
    }
}

static void start_stop_update_wait_quiet(HipExoStartStop_Handle *handle,
                                         const HipExoStartStop_Input *input,
                                         float dt)
{
    const float speed_max = fmaxf(fabsf(input->left_velocity_rad_s),
                                  fabsf(input->right_velocity_rad_s));
    const uint8_t quiet =
        ((speed_max <= START_STOP_REARM_SPEED_RAD_S) &&
         (handle->debug.imu_envelope_dps < START_STOP_IMU_MOTION_DPS)) ? 1U : 0U;

    /* 正常停步仍通过连续静止回到WAIT_START。若人没有站住而是马上继续走，
     * 零力矩观察满一段时间后复用原起步判据；这样动作不会永久清零静止计时，
     * 同时不给刚卸力后的短余摆直接重新点燃助力。 */
    handle->quiet_confirm_s = (quiet != 0U) ?
                              (handle->quiet_confirm_s + dt) : 0.0f;
    if (handle->quiet_confirm_s >= handle->config.rearm_quiet_s)
    {
        start_stop_enter(handle, HIP_EXO_START_STOP_WAIT_START);
        return;
    }
    if (handle->debug.state_time_s >= handle->config.restart_motion_arm_s)
    {
        start_stop_update_wait_start(handle, input, dt);
    }
}

void HipExoStartStop_Init(HipExoStartStop_Handle *handle,
                          const HipExoStartStop_Config *config)
{
    if ((handle == 0) || (config == 0))
    {
        return;
    }
    memset(handle, 0, sizeof(*handle));
    handle->config = *config;
    handle->output.state = HIP_EXO_START_STOP_WAIT_START;
}

void HipExoStartStop_Reset(HipExoStartStop_Handle *handle)
{
    HipExoStartStop_Config config;
    if (handle == 0)
    {
        return;
    }
    config = handle->config;
    HipExoStartStop_Init(handle, &config);
}

void HipExoStartStop_Update(HipExoStartStop_Handle *handle,
                            const HipExoStartStop_Input *input)
{
    float dt;
    float release_scale;
    float recover_blend;

    if ((handle == 0) || (input == 0))
    {
        return;
    }
    dt = start_stop_clampf(handle->config.control_period_s, 0.001f, 0.05f);
    handle->debug.state_time_s += dt;
    start_stop_update_features(handle, input, dt);
    handle->debug.instantaneous_power_w =
        input->left_human_command_nm * input->left_velocity_rad_s +
        input->right_human_command_nm * input->right_velocity_rad_s;

    switch (handle->output.state)
    {
        case HIP_EXO_START_STOP_WAIT_START:
            start_stop_update_wait_start(handle, input, dt);
            break;
        case HIP_EXO_START_STOP_ACTIVE:
            start_stop_update_active(handle, input, dt);
            break;
        case HIP_EXO_START_STOP_RELEASE_DOWN:
            start_stop_update_release(handle);
            break;
        case HIP_EXO_START_STOP_RESUME_UP:
            if (handle->debug.state_time_s >= START_STOP_RESUME_UP_S)
            {
                start_stop_enter(handle, HIP_EXO_START_STOP_ACTIVE);
            }
            break;
        case HIP_EXO_START_STOP_WAIT_QUIET:
            start_stop_update_wait_quiet(handle, input, dt);
            break;
        default:
            start_stop_enter(handle, HIP_EXO_START_STOP_WAIT_START);
            break;
    }

    handle->output.assist_scale = 0.0f;
    handle->output.pre_release_active = 0U;
    handle->output.torque_override_active = 0U;
    handle->output.left_override_human_nm = 0.0f;
    handle->output.right_override_human_nm = 0.0f;
    if (handle->output.state == HIP_EXO_START_STOP_ACTIVE)
    {
        handle->output.assist_scale = handle->pre_release_floor_scale +
            (1.0f - handle->pre_release_floor_scale) *
                (1.0f - start_stop_smoothstep01(
                    handle->debug.pre_release_progress));
        if (handle->pre_release_latched != 0U)
        {
            handle->output.pre_release_active = 1U;
            handle->output.torque_override_active = 1U;
            handle->output.left_override_human_nm =
                handle->pre_release_left_human_nm * handle->output.assist_scale;
            handle->output.right_override_human_nm =
                handle->pre_release_right_human_nm * handle->output.assist_scale;
        }
        else if (handle->pre_release_recovering != 0U)
        {
            recover_blend = start_stop_smoothstep01(
                handle->pre_release_recover_s /
                START_STOP_PRE_RELEASE_RECOVER_S);
            handle->output.pre_release_active = 1U;
            handle->output.assist_scale =
                handle->pre_release_recover_start_scale +
                (1.0f - handle->pre_release_recover_start_scale) *
                    recover_blend;
            handle->output.torque_override_active = 1U;
            handle->output.left_override_human_nm =
                handle->pre_release_recover_left_human_nm *
                    (1.0f - recover_blend) +
                input->left_candidate_human_nm * recover_blend;
            handle->output.right_override_human_nm =
                handle->pre_release_recover_right_human_nm *
                    (1.0f - recover_blend) +
                input->right_candidate_human_nm * recover_blend;
        }
    }
    else if (handle->output.state == HIP_EXO_START_STOP_RELEASE_DOWN)
    {
        release_scale = 1.0f - start_stop_smoothstep01(
            handle->debug.state_time_s / START_STOP_RELEASE_DOWN_S);
        handle->output.assist_scale =
            handle->release_entry_assist_scale * release_scale;
        handle->output.torque_override_active = 1U;
        handle->output.left_override_human_nm =
            handle->release_left_human_nm * release_scale;
        handle->output.right_override_human_nm =
            handle->release_right_human_nm * release_scale;
    }
    else if (handle->output.state == HIP_EXO_START_STOP_RESUME_UP)
    {
        handle->output.assist_scale = start_stop_smoothstep01(
            handle->debug.state_time_s / START_STOP_RESUME_UP_S);
    }

    handle->debug.start_confirm_s = handle->start_confirm_s;
    handle->debug.stop_confirm_s = handle->stop_confirm_s;
    handle->debug.start_activity =
        (((handle->output.state == HIP_EXO_START_STOP_WAIT_START) ||
          (handle->output.state == HIP_EXO_START_STOP_WAIT_QUIET)) &&
         (handle->start_collecting != 0U)) ? 1U : 0U;
}

const HipExoStartStop_Output *HipExoStartStop_GetOutput(
    const HipExoStartStop_Handle *handle)
{
    return (handle != 0) ? &handle->output : 0;
}

const HipExoStartStop_Debug *HipExoStartStop_GetDebug(
    const HipExoStartStop_Handle *handle)
{
    return (handle != 0) ? &handle->debug : 0;
}
