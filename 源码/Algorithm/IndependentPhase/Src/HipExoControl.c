#include "HipExoControl.h"

#include <math.h>
#include <string.h>

#ifndef HIP_EXO_PI
#define HIP_EXO_PI 3.14159265358979323846f
#endif

#define HIP_EXO_TWO_PI (2.0f * HIP_EXO_PI)
#define HIP_EXO_EPS    1.0e-6f

/* 将数值限制在 [min_value, max_value] 范围内。
 * 行走置信度、振荡器频率、振荡器幅值和最终力矩限幅都会用到这个工具函数。
 */
static float hip_clampf(float value, float min_value, float max_value)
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

/* 将相位角包裹到 [-pi, pi) 范围内。
 * 振荡器长期运行时相位会不断累加，包角可以避免相位数值越来越大。
 */
static float hip_wrap_rad(float phase)
{
    while (phase >= HIP_EXO_PI)
    {
        phase -= HIP_EXO_TWO_PI;
    }
    while (phase < -HIP_EXO_PI)
    {
        phase += HIP_EXO_TWO_PI;
    }
    return phase;
}

/* 将弧度相位转换成 0..1 的归一化相位，便于在 VOFA+ 中画曲线。
 * 0 和 1 表示同一个步态周期位置。
 */
static float hip_wrap_01(float phase)
{
    phase = phase / HIP_EXO_TWO_PI;
    while (phase >= 1.0f)
    {
        phase -= 1.0f;
    }
    while (phase < 0.0f)
    {
        phase += 1.0f;
    }
    return phase;
}

/* 忽略零附近很小的速度输入。
 * 这样站立时的电机反馈噪声不容易牵动振荡器。
 */
static float hip_deadzone(float value, float deadzone)
{
    if (fabsf(value) < deadzone)
    {
        return 0.0f;
    }
    return value;
}

/* 限制力矩变化速度。
 * target：本周期希望输出的目标力矩，单位 Nm。
 * previous：上一周期实际输出的力矩，单位 Nm。
 * max_rate：最大允许变化斜率，单位 Nm/s。
 * dt：控制周期，单位 s。
 */
static float hip_rate_limit(float target, float previous, float max_rate, float dt)
{
    const float max_step = fabsf(max_rate) * dt;
    const float delta = target - previous;

    if (delta > max_step)
    {
        return previous + max_step;
    }
    if (delta < -max_step)
    {
        return previous - max_step;
    }
    return target;
}

/* 一阶低通滤波。
 * alpha 越接近 0，输出越平滑但响应越慢；alpha 越接近 1，跟随越快但更容易抖动。
 */
static float hip_lpf(float input, float previous, float alpha)
{
    alpha = hip_clampf(alpha, 0.0f, 1.0f);
    return previous + alpha * (input - previous);
}

/* 将振荡器相位转换成简单的正弦助力力矩。
 * phase_offset_rad 用于调整力矩峰值在步态周期中出现得更早还是更晚。
 */
static float hip_biphasic_torque(float phase_rad, float gain_nm, float phase_offset_rad)
{
    const float assist_phase = phase_rad + phase_offset_rad;
    return gain_nm * sinf(assist_phase);
}

/* 按杨巍等 2019 年论文的分象限公式求相角。
 * theta 为相平面横轴，theta_dot 为相平面纵轴；返回值范围为 [0, 2*pi)。
 * theta 和 theta_dot 同时接近 0 时，相位无定义，保持上一周期相位。
 */
static float hip_decoupled_po_phase_from_arctan(float theta_dot, float theta, float previous_phase)
{
    float phase;

    if ((fabsf(theta) < HIP_EXO_EPS) && (fabsf(theta_dot) < HIP_EXO_EPS))
    {
        return previous_phase;
    }

    if (theta > HIP_EXO_EPS)
    {
        phase = atanf(theta_dot / theta);
        if (theta_dot < 0.0f)
        {
            phase += HIP_EXO_TWO_PI;
        }
        return phase;
    }

    if (theta < -HIP_EXO_EPS)
    {
        phase = atanf(theta_dot / theta) + HIP_EXO_PI;
        if (phase >= HIP_EXO_TWO_PI)
        {
            phase -= HIP_EXO_TWO_PI;
        }
        return phase;
    }

    if (theta_dot > 0.0f)
    {
        return 0.5f * HIP_EXO_PI;
    }
    return 1.5f * HIP_EXO_PI;
}

/* 判断当前 IMU 角速度是否更像“原地转身/快速调头”。
 * 输入：
 *   cfg：控制器参数，包含转身抑制阈值。
 *   input：本周期控制器输入。
 * 输出：
 *   1 表示配置的主导轴明显大于另外两轴，且超过设定阈值；0 表示不触发。
 * 说明：
 *   这不是严格的姿态解算，只是一个轻量保护。IMU 安装方向不同，调头主导轴
 *   可能是 x、y 或 z，所以由 main.c 中的 turn_gyro_axis 参数明确指定。
 */
static uint8_t hip_turn_like_motion(const HipExoControl_Config *cfg, const HipExoControl_Input *input)
{
    const float gyro_x_abs = fabsf(input->imu.gyro_dps[0]);
    const float gyro_y_abs = fabsf(input->imu.gyro_dps[1]);
    const float gyro_z_abs = fabsf(input->imu.gyro_dps[2]);
    float main_axis;
    float other_axes;

    if (cfg->turn_suppression_enable == 0U)
    {
        return 0U;
    }
    if (cfg->turn_gyro_axis == 1U)
    {
        main_axis = gyro_y_abs;
        other_axes = gyro_x_abs + gyro_z_abs;
    }
    else if (cfg->turn_gyro_axis == 2U)
    {
        main_axis = gyro_z_abs;
        other_axes = gyro_x_abs + gyro_y_abs;
    }
    else
    {
        main_axis = gyro_x_abs;
        other_axes = gyro_y_abs + gyro_z_abs;
    }

    return ((main_axis >= cfg->turn_gyro_axis_min_dps) &&
            (main_axis >= (cfg->turn_gyro_axis_ratio * (other_axes + HIP_EXO_EPS)))) ? 1U : 0U;
}

/* 用左右髋伸展速度的交替峰值确认连续步态。
 * 单纯看某一帧速度会把原地晃动也算作行走；只有左右腿依次出现正向伸展峰值时，
 * 才刷新 gait_event_timer_s。这个量一旦在 timeout 内不再刷新，外层状态机会退出助力。
 */
static void hip_update_gait_event(HipExoControl_Handle *handle,
                                  const HipExoControl_Input *input,
                                  float dt)
{
    const float threshold = handle->config.gait_event_speed_rad_s;
    uint8_t side = 0U;

    handle->gait_event_timer_s += dt;
    if (handle->gait_event_timer_s > 60.0f)
    {
        handle->gait_event_timer_s = 60.0f;
    }

    /* 双髋均接近静止一小段时间后清除旧步态记忆，下一次起步必须重新观察左右交替。 */
    if ((handle->config.gait_quiet_speed_rad_s > 0.0f) &&
        (fabsf(input->left.velocity_rad_s) <= handle->config.gait_quiet_speed_rad_s) &&
        (fabsf(input->right.velocity_rad_s) <= handle->config.gait_quiet_speed_rad_s))
    {
        handle->gait_quiet_timer_s += dt;
    }
    else
    {
        handle->gait_quiet_timer_s = 0.0f;
    }

    if (((handle->config.gait_quiet_timeout_s > 0.0f) &&
         (handle->gait_quiet_timer_s >= handle->config.gait_quiet_timeout_s)) ||
        ((handle->config.gait_event_timeout_s > 0.0f) &&
         (handle->gait_event_timer_s > handle->config.gait_event_timeout_s)))
    {
        handle->gait_event_count = 0U;
        handle->gait_candidate_side = 0U;
        handle->gait_last_event_side = 0U;
    }

    if ((input->left.velocity_rad_s >= threshold) &&
        (input->left.velocity_rad_s >= input->right.velocity_rad_s))
    {
        side = 1U;
    }
    else if ((input->right.velocity_rad_s >= threshold) &&
             (input->right.velocity_rad_s > input->left.velocity_rad_s))
    {
        side = 2U;
    }

    if (side == 0U)
    {
        handle->gait_candidate_side = 0U;
        return;
    }
    if (side == handle->gait_candidate_side)
    {
        return;
    }
    handle->gait_candidate_side = side;

    if (side == handle->gait_last_event_side)
    {
        return;
    }

    if (handle->gait_last_event_side == 0U)
    {
        handle->gait_last_event_side = side;
        handle->gait_event_timer_s = 0.0f;
        handle->gait_event_count = 1U;
        return;
    }

    if (handle->gait_event_timer_s >= handle->config.gait_event_min_interval_s)
    {
        handle->gait_last_event_side = side;
        handle->gait_event_timer_s = 0.0f;
        handle->gait_event_count++;
    }
}

/* 估计穿戴者是否处于行走状态。
 * 输出是 0..1 的连续置信度。该函数本身不直接开关力矩，
 * 后面的 hip_update_motion_state() 会继续做滞回判断和力矩渐入渐出。
 *
 * 当前行走识别主要看五类证据：
 *   1. 左右髋角度差是否足够大；
 *   2. 左右髋速度差是否足够大；
 *   3. 两条腿速度方向是否相反，即是否符合行走中的反相摆动特征；
 *   4. IMU roll/pitch 是否仍在合理姿态范围内；
 *   5. IMU 角速度能量是否处在类似行走的范围内。
 * 另外会用一个很轻的 IMU 转身抑制：当人已经停下又原地调头时，不让短时间
 * 的大角速度被误认为“正在走路”。如果已经处于连续行走中，则不主动打断，
 * 避免正常转弯、楼梯转向时把助力切碎。
 */
static float hip_walk_confidence(HipExoControl_Handle *handle, const HipExoControl_Input *input, float dt)
{
    const HipExoControl_Config *cfg = &handle->config;
    const float hip_diff_rad = input->left.angle_rad - input->right.angle_rad;
    const float hip_diff_speed_rad_s = input->left.velocity_rad_s - input->right.velocity_rad_s;
    const float hip_amp_score = hip_clampf(fabsf(hip_diff_rad) / (cfg->hip_diff_amp_min_rad + HIP_EXO_EPS), 0.0f, 1.0f);
    const float hip_speed_score = hip_clampf(fabsf(hip_diff_speed_rad_s) / (cfg->hip_speed_min_rad_s + HIP_EXO_EPS), 0.0f, 1.0f);
    const float anti_phase_speed = fabsf(input->left.velocity_rad_s) + fabsf(input->right.velocity_rad_s);
    float anti_phase_score = 0.0f;
    float imu_angle_score = 1.0f;
    float imu_gyro_score = 0.0f;
    float confidence;
    const float gyro_energy = fabsf(input->imu.gyro_dps[0]) +
                              fabsf(input->imu.gyro_dps[1]) +
                              fabsf(input->imu.gyro_dps[2]);
    const uint8_t turn_like_motion = hip_turn_like_motion(cfg, input);
    const uint8_t gait_event_recent =
        ((handle->gait_event_count >= cfg->gait_event_min_count) &&
         (handle->gait_event_timer_s <= cfg->gait_event_timeout_s) &&
         ((cfg->gait_quiet_timeout_s <= 0.0f) ||
          (handle->gait_quiet_timer_s < cfg->gait_quiet_timeout_s))) ? 1U : 0U;

    if ((input->left.velocity_rad_s * input->right.velocity_rad_s) < 0.0f &&
        anti_phase_speed > cfg->antiphase_speed_min_rad_s)
    {
        anti_phase_score = 1.0f;
    }

    if (fabsf(input->imu.roll_deg) > cfg->imu_roll_max_deg ||
        fabsf(input->imu.pitch_deg) > cfg->imu_pitch_max_deg)
    {
        imu_angle_score = 0.0f;
    }

    if (gyro_energy >= cfg->imu_gyro_walk_min_dps &&
        gyro_energy <= cfg->imu_gyro_walk_max_dps)
    {
        imu_gyro_score = 1.0f;
    }

    confidence = 0.25f * hip_amp_score +
                 0.25f * hip_speed_score +
                 0.25f * anti_phase_score +
                 0.10f * imu_angle_score +
                 0.15f * imu_gyro_score;

    confidence = hip_clampf(confidence, 0.0f, 1.0f);
    if (gait_event_recent == 0U)
    {
        /* 没有连续左右交替步态事件时，禁止从站立/转身误进入助力。 */
        confidence = hip_clampf(confidence, 0.0f, 0.5f * cfg->walk_conf_exit);
    }
    if (turn_like_motion != 0U)
    {
        handle->turn_suppression_timer_s = cfg->turn_suppression_hold_s;
        handle->gait_event_count = 0U;
        handle->gait_candidate_side = 0U;
        handle->gait_last_event_side = 0U;
    }
    else
    {
        handle->turn_suppression_timer_s -= dt;
        if (handle->turn_suppression_timer_s < 0.0f)
        {
            handle->turn_suppression_timer_s = 0.0f;
        }
    }
    if (handle->turn_suppression_timer_s > 0.0f)
    {
        /* 原地调头时，无论当前是否已处于 WALK，都撤销助力许可。 */
        confidence = hip_clampf(confidence, 0.0f, cfg->turn_confidence_cap);
    }

    handle->debug.hip_diff_rad = hip_diff_rad;
    handle->debug.hip_diff_speed_rad_s = hip_diff_speed_rad_s;
    handle->debug.anti_phase_speed_rad_s = ((input->left.velocity_rad_s * input->right.velocity_rad_s) < 0.0f) ?
                                           anti_phase_speed :
                                           0.0f;
    handle->debug.gyro_energy_dps = gyro_energy;
    handle->debug.hip_amp_score = hip_amp_score;
    handle->debug.hip_speed_score = hip_speed_score;
    handle->debug.anti_phase_score = anti_phase_score;
    handle->debug.imu_angle_score = imu_angle_score;
    handle->debug.imu_gyro_score = imu_gyro_score;
    handle->debug.confidence = confidence;

    return confidence;
}

/* 对行走/非行走状态做滞回判断，并更新力矩 ramp。
 * 滞回和连续确认用于防止置信度在阈值附近来回跳变：
 *   非行走状态下，置信度连续高于 walk_conf_enter 超过 walk_enter_confirm_s 才进入行走；
 *   行走状态下，置信度连续低于 walk_conf_exit 超过 walk_exit_confirm_s 才退出行走。
 * walk_ramp 再把力矩在 0..1 之间平滑渐入或渐出。
 */
static void hip_update_motion_state(HipExoControl_Handle *handle, float confidence, float dt)
{
    const HipExoControl_Config *cfg = &handle->config;
    const float enter_confirm_s = (cfg->walk_enter_confirm_s > 0.0f) ? cfg->walk_enter_confirm_s : 0.0f;
    const float exit_confirm_s = (cfg->walk_exit_confirm_s > 0.0f) ? cfg->walk_exit_confirm_s : 0.0f;

    if (handle->output.motion_state == HIP_EXO_MOTION_WALK)
    {
        handle->walk_enter_timer_s = 0.0f;
        if (confidence < cfg->walk_conf_exit)
        {
            handle->walk_exit_timer_s += dt;
            if (handle->walk_exit_timer_s >= exit_confirm_s)
            {
                handle->output.motion_state = HIP_EXO_MOTION_NON_WALK;
                handle->walk_exit_timer_s = 0.0f;
            }
        }
        else
        {
            handle->walk_exit_timer_s = 0.0f;
        }
    }
    else
    {
        handle->walk_exit_timer_s = 0.0f;
        if (confidence > cfg->walk_conf_enter)
        {
            handle->walk_enter_timer_s += dt;
            if (handle->walk_enter_timer_s >= enter_confirm_s)
            {
                handle->output.motion_state = HIP_EXO_MOTION_WALK;
                handle->walk_enter_timer_s = 0.0f;
            }
        }
        else
        {
            handle->walk_enter_timer_s = 0.0f;
        }
    }

    if (handle->output.motion_state == HIP_EXO_MOTION_WALK)
    {
        handle->walk_ramp += dt / (cfg->stop_torque_ramp_s + HIP_EXO_EPS);
    }
    else
    {
        handle->walk_ramp -= dt / (cfg->stop_torque_ramp_s + HIP_EXO_EPS);
    }
    handle->walk_ramp = hip_clampf(handle->walk_ramp, 0.0f, 1.0f);
}

/*
 * 初始化单侧独立相角 PO。
 * PO 相位不由内部自由振荡产生，而是每个周期直接由髋角和髋角速度求得，
 * 所以初始化时不设置左右腿人为初相位，也不设置内部初始步频。
 */
static void hip_init_decoupled_osc(HipExoControl_DecoupledOsc *osc)
{
    memset(osc, 0, sizeof(*osc));
}

/* 初始化单侧耦合 Hopf 振荡器。
 * x/y 被放在半径为 coupled_u0 的圆上。如果没有人体输入，
 * 振荡器会按 coupled_init_freq_hz 对应的角频率自主旋转。
 */
static void hip_init_coupled_osc(HipExoControl_CoupledOsc *osc, const HipExoControl_Config *cfg, float phase)
{
    float init_freq_hz;

    osc->u = cfg->coupled_u0;
    osc->x = cfg->coupled_u0 * cosf(phase);
    osc->y = cfg->coupled_u0 * sinf(phase);
    osc->phase_rad = phase;
    osc->radius = cfg->coupled_u0;
    init_freq_hz = hip_clampf(cfg->coupled_init_freq_hz, cfg->coupled_min_freq_hz, cfg->coupled_max_freq_hz);
    osc->omega_rad_s = HIP_EXO_TWO_PI * init_freq_hz;
}

/*
 * 更新单侧独立相角 PO。
 *
 * 论文式(1)：theta_f(k) = (1-alpha)*theta_f(k-1) + alpha*theta_raw(k)。
 * 论文式(2)：phi 按 arctan(theta_dot/theta) 分象限计算。
 * 本实现显式写出分象限逻辑，并在 theta=0 时按论文特殊情况处理。
 *
 * angle_rad 和 velocity_rad_s 是当前侧经过软件零点后的电机髋角及髋角速度；
 * input_sign 统一左右机械坐标，使最大伸展对应正角度、相位 0。
 * 该计算没有读取另一条腿的状态，故为解耦式算法。
 */
static void hip_update_decoupled_one(HipExoControl_DecoupledOsc *osc,
                                     float angle_rad,
                                     float velocity_rad_s,
                                     float input_sign,
                                     const HipExoControl_Config *cfg,
                                     float dt)
{
    const float theta_raw = input_sign * angle_rad;
    const float theta_dot_raw = input_sign * velocity_rad_s;
    const float velocity_input = theta_dot_raw * cfg->decoupled_po_velocity_scale_s;
    float center_alpha;
    float prediction_time_s;
    float phase_rad;
    float phase_delta_rad;

    if (osc->input_initialized == 0U)
    {
        /* 首帧直接作为滤波初值，避免从 0 人为拉出一次假相位。 */
        osc->theta_filtered_rad = theta_raw;
        osc->theta_center_rad = theta_raw;
        osc->phase_prev_rad = 0.0f;
        osc->input_initialized = 1U;
    }
    else
    {
        osc->theta_filtered_rad = hip_lpf(theta_raw,
                                          osc->theta_filtered_rad,
                                          cfg->decoupled_po_angle_lpf_alpha);
    }

    /* 相平面原点对应静止且零角度，论文相角在该点无定义；保留前一相位可避免静止噪声跳变。 */
    center_alpha = hip_clampf(cfg->decoupled_po_center_lpf_alpha, 0.0f, 1.0f);
    if (center_alpha > 0.0f)
    {
        osc->theta_center_rad = hip_lpf(osc->theta_filtered_rad,
                                        osc->theta_center_rad,
                                        center_alpha);
    }
    else
    {
        osc->theta_center_rad = 0.0f;
    }

    prediction_time_s = (cfg->decoupled_po_prediction_time_s > 0.0f) ?
                        cfg->decoupled_po_prediction_time_s :
                        0.0f;
    osc->theta_phase_rad = osc->theta_filtered_rad - osc->theta_center_rad;
    osc->theta_predict_rad = osc->theta_phase_rad + theta_dot_raw * prediction_time_s;
    phase_rad = hip_decoupled_po_phase_from_arctan(velocity_input,
                                                  osc->theta_predict_rad,
                                                  osc->phase_prev_rad);

    phase_delta_rad = hip_wrap_rad(phase_rad - osc->phase_prev_rad);
    osc->omega_rad_s = fabsf(phase_delta_rad) / (dt + HIP_EXO_EPS);
    osc->phase_rad = phase_rad;
    osc->phase_prev_rad = phase_rad;
    osc->velocity_input_rad_s = velocity_input;
}

/* 更新左右两个解耦振荡器，并生成原始正弦力矩。
 * 这里得到的力矩还不是最终电机命令。HipExoControl_Update() 后面还会继续乘以
 * 行走 ramp 和左右方向符号，并做力矩限幅、斜率限制和低通滤波。
 */
static void hip_update_decoupled(HipExoControl_Handle *handle, const HipExoControl_Input *input, float dt)
{
    const HipExoControl_Config *cfg = &handle->config;
    float left_torque;
    float right_torque;

    hip_update_decoupled_one(&handle->dec_left,
                             input->left.angle_rad,
                             input->left.velocity_rad_s,
                             cfg->decoupled_po_left_input_sign,
                             cfg,
                             dt);
    hip_update_decoupled_one(&handle->dec_right,
                             input->right.angle_rad,
                             input->right.velocity_rad_s,
                             cfg->decoupled_po_right_input_sign,
                             cfg,
                             dt);

    /* 论文式(7)：tau = lambda * kappa * sin(phi)。默认 phase_offset 为 0，作为安装误差微调预留。 */
    left_torque = cfg->decoupled_po_left_torque_scale *
                  hip_biphasic_torque(handle->dec_left.phase_rad,
                                      cfg->decoupled_po_torque_gain_nm,
                                      cfg->decoupled_po_phase_offset_rad +
                                      cfg->decoupled_po_left_phase_bias_rad);
    right_torque = cfg->decoupled_po_right_torque_scale *
                   hip_biphasic_torque(handle->dec_right.phase_rad,
                                       cfg->decoupled_po_torque_gain_nm,
                                       cfg->decoupled_po_phase_offset_rad +
                                       cfg->decoupled_po_right_phase_bias_rad);

    handle->output.left_torque_nm = left_torque;
    handle->output.right_torque_nm = right_torque;
    handle->output.left_phase = hip_wrap_01(handle->dec_left.phase_rad);
    handle->output.right_phase = hip_wrap_01(handle->dec_right.phase_rad);
    handle->output.frequency_hz = 0.5f * ((handle->dec_left.omega_rad_s + handle->dec_right.omega_rad_s) / HIP_EXO_TWO_PI);

    handle->debug.dec_left_phase_rad = handle->dec_left.phase_rad;
    handle->debug.dec_right_phase_rad = handle->dec_right.phase_rad;
    handle->debug.dec_left_freq_hz = handle->dec_left.omega_rad_s / HIP_EXO_TWO_PI;
    handle->debug.dec_right_freq_hz = handle->dec_right.omega_rad_s / HIP_EXO_TWO_PI;
    handle->debug.dec_left_input_rad_s = handle->dec_left.velocity_input_rad_s;
    handle->debug.dec_right_input_rad_s = handle->dec_right.velocity_input_rad_s;
    handle->debug.left_osc_torque_nm = left_torque;
    handle->debug.right_osc_torque_nm = right_torque;
}

/* 更新耦合式自适应 Hopf 振荡器。
 * 每条腿都有一个 x-y 相平面上的 Hopf 振荡器：
 *   eta*(u^2-r^2)：半径恢复项，把状态拉回稳定极限环；
 *   omega：旋转项，让振荡器持续转动；
 *   epsilon*f：人体输入注入项，用实测髋速度牵引振荡器；
 *   nu*(other-self)：左右腿耦合项，让左右相位关系更稳定。
 *
 * u 和 omega 还会根据输入做自适应调整，因此该算法比解耦式更容易跟随人的步频变化。
 */
static void hip_update_coupled(HipExoControl_Handle *handle, const HipExoControl_Input *input, float dt)
{
    const HipExoControl_Config *cfg = &handle->config;
    HipExoControl_CoupledOsc *left = &handle->coup_left;
    HipExoControl_CoupledOsc *right = &handle->coup_right;
    const float f_left = hip_deadzone(input->left.velocity_rad_s, cfg->coupled_input_deadzone_rad_s);
    const float f_right = hip_deadzone(input->right.velocity_rad_s, cfg->coupled_input_deadzone_rad_s);
    const float r2_left = left->x * left->x + left->y * left->y;
    const float r2_right = right->x * right->x + right->y * right->y;
    const float r_left = sqrtf(r2_left + HIP_EXO_EPS);
    const float r_right = sqrtf(r2_right + HIP_EXO_EPS);
    const float sin_left = left->y / (r_left + HIP_EXO_EPS);
    const float sin_right = right->y / (r_right + HIP_EXO_EPS);
    const float cos_left = left->x / (r_left + HIP_EXO_EPS);
    const float cos_right = right->x / (r_right + HIP_EXO_EPS);
    float freq_hz_left;
    float freq_hz_right;
    float left_torque;
    float right_torque;
    float dx_left;
    float dy_left;
    float dx_right;
    float dy_right;

    dx_left = cfg->coupled_eta * (left->u * left->u - r2_left) * left->x -
              left->omega_rad_s * left->y +
              cfg->coupled_epsilon * f_left +
              cfg->coupled_nu * (right->x - left->x);
    dy_left = cfg->coupled_eta * (left->u * left->u - r2_left) * left->y +
              left->omega_rad_s * left->x;

    dx_right = cfg->coupled_eta * (right->u * right->u - r2_right) * right->x -
               right->omega_rad_s * right->y +
               cfg->coupled_epsilon * f_right +
               cfg->coupled_nu * (left->x - right->x);
    dy_right = cfg->coupled_eta * (right->u * right->u - r2_right) * right->y +
               right->omega_rad_s * right->x;

    left->x += dx_left * dt;
    left->y += dy_left * dt;
    right->x += dx_right * dt;
    right->y += dy_right * dt;

    left->u += (cfg->coupled_lambda * f_left * cos_left - cfg->coupled_u_leak * (left->u - cfg->coupled_u0)) * dt;
    right->u += (cfg->coupled_lambda * f_right * cos_right - cfg->coupled_u_leak * (right->u - cfg->coupled_u0)) * dt;
    left->u = hip_clampf(left->u, cfg->coupled_u_min, cfg->coupled_u_max);
    right->u = hip_clampf(right->u, cfg->coupled_u_min, cfg->coupled_u_max);

    left->omega_rad_s += (-cfg->coupled_lambda * f_left * sin_left / (r_left + HIP_EXO_EPS)) * dt;
    right->omega_rad_s += (-cfg->coupled_lambda * f_right * sin_right / (r_right + HIP_EXO_EPS)) * dt;

    freq_hz_left = hip_clampf(left->omega_rad_s / HIP_EXO_TWO_PI, cfg->coupled_min_freq_hz, cfg->coupled_max_freq_hz);
    freq_hz_right = hip_clampf(right->omega_rad_s / HIP_EXO_TWO_PI, cfg->coupled_min_freq_hz, cfg->coupled_max_freq_hz);
    left->omega_rad_s = HIP_EXO_TWO_PI * freq_hz_left;
    right->omega_rad_s = HIP_EXO_TWO_PI * freq_hz_right;

    left->phase_rad = atan2f(left->y, left->x);
    right->phase_rad = atan2f(right->y, right->x);
    left->radius = sqrtf(left->x * left->x + left->y * left->y);
    right->radius = sqrtf(right->x * right->x + right->y * right->y);

    left_torque = hip_biphasic_torque(left->phase_rad,
                                      cfg->coupled_torque_gain_nm,
                                      cfg->coupled_phase_offset_rad);
    right_torque = hip_biphasic_torque(right->phase_rad,
                                       cfg->coupled_torque_gain_nm,
                                       cfg->coupled_phase_offset_rad + cfg->coupled_right_phase_bias_rad);

    handle->output.left_torque_nm = left_torque;
    handle->output.right_torque_nm = right_torque;
    handle->output.left_phase = hip_wrap_01(left->phase_rad);
    handle->output.right_phase = hip_wrap_01(right->phase_rad);
    handle->output.frequency_hz = 0.5f * (freq_hz_left + freq_hz_right);

    handle->debug.coup_left_x = left->x;
    handle->debug.coup_left_y = left->y;
    handle->debug.coup_right_x = right->x;
    handle->debug.coup_right_y = right->y;
    handle->debug.coup_left_radius = left->radius;
    handle->debug.coup_right_radius = right->radius;
    handle->debug.coup_left_u = left->u;
    handle->debug.coup_right_u = right->u;
    handle->debug.coup_left_freq_hz = freq_hz_left;
    handle->debug.coup_right_freq_hz = freq_hz_right;
    handle->debug.coup_left_input_rad_s = f_left;
    handle->debug.coup_right_input_rad_s = f_right;
    handle->debug.left_osc_torque_nm = left_torque;
    handle->debug.right_osc_torque_nm = right_torque;
}

/* 对外初始化函数。参数含义见 HipExoControl.h。
 * 该函数会复制 config，清空旧状态，并同时初始化两套算法的内部状态。
 * 后续每次更新时，实际使用哪套算法由 config.algorithm 决定。
 */
void HipExoControl_Init(HipExoControl_Handle *handle, const HipExoControl_Config *config)
{
    if ((handle == 0) || (config == 0))
    {
        return;
    }

    memset(handle, 0, sizeof(*handle));
    handle->config = *config;
    hip_init_decoupled_osc(&handle->dec_left);
    hip_init_decoupled_osc(&handle->dec_right);
    hip_init_coupled_osc(&handle->coup_left, config, 0.0f);
    hip_init_coupled_osc(&handle->coup_right, config, HIP_EXO_PI);
    handle->output.active_algorithm = config->algorithm;
    handle->output.motion_state = HIP_EXO_MOTION_NON_WALK;
    if (config->algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE)
    {
        handle->output.frequency_hz = config->coupled_init_freq_hz;
    }
    else
    {
        handle->output.frequency_hz = 0.0f;
    }
    handle->initialized = 1U;
}

/* 对外复位函数。保留当前 config，但重启振荡器运行状态。
 * 数据无效、电机重新使能、重新测试或重新零点校准后应调用，
 * 避免旧相位、旧频率记忆影响下一次实验。
 */
void HipExoControl_Reset(HipExoControl_Handle *handle)
{
    HipExoControl_Config config;

    if ((handle == 0) || (handle->initialized == 0U))
    {
        return;
    }

    config = handle->config;
    HipExoControl_Init(handle, &config);
}

/* 对外单步更新函数。
 * User_main.c 或上机测试代码每个控制周期调用一次该函数。它完成整条算法链：
 *   1. 计算行走置信度；
 *   2. 更新行走状态和力矩 ramp；
 *   3. 更新当前选择的振荡器；
 *   4. 将振荡器原始力矩转换为最终安全力矩命令。
 */
void HipExoControl_Update(HipExoControl_Handle *handle, const HipExoControl_Input *input)
{
    float dt;
    float left_target;
    float right_target;

    if ((handle == 0) || (input == 0) || (handle->initialized == 0U))
    {
        return;
    }

    dt = hip_clampf(handle->config.control_period_s, 0.001f, 0.05f);
    handle->output.active_algorithm = handle->config.algorithm;
    hip_update_gait_event(handle, input, dt);
    handle->output.walk_confidence = hip_walk_confidence(handle, input, dt);
    hip_update_motion_state(handle, handle->output.walk_confidence, dt);

    if (handle->config.algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE)
    {
        hip_update_coupled(handle, input, dt);
    }
    else
    {
        hip_update_decoupled(handle, input, dt);
    }

    left_target = handle->output.left_torque_nm * handle->walk_ramp * handle->config.left_torque_sign;
    right_target = handle->output.right_torque_nm * handle->walk_ramp * handle->config.right_torque_sign;

    left_target = hip_clampf(left_target, -handle->config.torque_limit_nm, handle->config.torque_limit_nm);
    right_target = hip_clampf(right_target, -handle->config.torque_limit_nm, handle->config.torque_limit_nm);

    left_target = hip_rate_limit(left_target, handle->left_torque_prev, handle->config.torque_rate_limit_nm_s, dt);
    right_target = hip_rate_limit(right_target, handle->right_torque_prev, handle->config.torque_rate_limit_nm_s, dt);

    left_target = hip_lpf(left_target, handle->left_torque_prev, handle->config.torque_output_lpf_alpha);
    right_target = hip_lpf(right_target, handle->right_torque_prev, handle->config.torque_output_lpf_alpha);

    handle->left_torque_prev = left_target;
    handle->right_torque_prev = right_target;
    handle->output.left_torque_nm = left_target;
    handle->output.right_torque_nm = right_target;
    handle->debug.walk_ramp = handle->walk_ramp;
    handle->debug.left_final_torque_nm = left_target;
    handle->debug.right_final_torque_nm = right_target;
}

void HipExoControl_UpdateCandidate(HipExoControl_Handle *handle,
                                   const HipExoControl_Input *input)
{
    float dt;

    if ((handle == 0) || (input == 0) || (handle->initialized == 0U))
    {
        return;
    }

    dt = hip_clampf(handle->config.control_period_s, 0.001f, 0.05f);
    handle->output.active_algorithm = handle->config.algorithm;
    handle->output.motion_state = HIP_EXO_MOTION_NON_WALK;
    handle->output.walk_confidence = 0.0f;
    handle->walk_ramp = 1.0f;

    if (handle->config.algorithm == HIP_EXO_ALGO_COUPLED_ADAPTIVE)
    {
        hip_update_coupled(handle, input, dt);
    }
    else
    {
        hip_update_decoupled(handle, input, dt);
    }

    handle->debug.walk_ramp = 1.0f;
    handle->debug.left_final_torque_nm = handle->debug.left_osc_torque_nm;
    handle->debug.right_final_torque_nm = handle->debug.right_osc_torque_nm;
}

/* 返回最新输出快照。
 * 如果调用者需要长期保存这些值，应自己复制一份，因为下次 Update 会覆盖输出字段。
 */
const HipExoControl_Output *HipExoControl_GetOutput(const HipExoControl_Handle *handle)
{
    if (handle == 0)
    {
        return 0;
    }
    return &handle->output;
}

/* 返回最新调试信息。
 * 如果调用者需要跨周期保存这些值，应自己复制一份，因为下次 Update 会覆盖调试字段。
 */
const HipExoControl_DebugInfo *HipExoControl_GetDebugInfo(const HipExoControl_Handle *handle)
{
    if (handle == 0)
    {
        return 0;
    }
    return &handle->debug;
}
