#include "Aosc.h"

#include "main.h"

#include <math.h>
#include <string.h>

#ifndef AOSC_EPS
#define AOSC_EPS 1.0e-7f
#endif

#define AOSC_PHASE_AVG_MAX_LEN 256U

/* Lp_Rp 相位统计窗口。 */
static float s_phase_avg_buf[AOSC_PHASE_AVG_MAX_LEN];
static uint16_t s_phase_avg_len = 0U;
static uint16_t s_phase_avg_index = 0U;

/* 将数值限制在给定区间。 */
static float aosc_clampf(float value, float min_value, float max_value)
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

/* 相位只在比较和查表时包裹；内部命令时钟保持连续递增。 */
static float aosc_wrap_pi(float value)
{
    while (value >= AOSC_PI)
    {
        value -= AOSC_TWO_PI;
    }
    while (value < -AOSC_PI)
    {
        value += AOSC_TWO_PI;
    }
    return value;
}

/* 拦截振荡器发散，避免无效状态继续进入力矩模板。 */
static uint8_t aosc_numeric_state_valid(const PaperOscillatorController *posc)
{
    const float state_limit = 20.0f;

    if ((isfinite(posc->left_osc.x) == 0) ||
        (isfinite(posc->left_osc.y) == 0) ||
        (isfinite(posc->right_osc.x) == 0) ||
        (isfinite(posc->right_osc.y) == 0) ||
        (isfinite(posc->left_osc.frequency) == 0) ||
        (isfinite(posc->right_osc.frequency) == 0) ||
        (isfinite(posc->u_left) == 0) ||
        (isfinite(posc->u_right) == 0) ||
        (isfinite(posc->command_phase_unwrapped) == 0) ||
        (isfinite(posc->command_frequency_rad_s) == 0) ||
        (fabsf(posc->left_osc.x) > state_limit) ||
        (fabsf(posc->left_osc.y) > state_limit) ||
        (fabsf(posc->right_osc.x) > state_limit) ||
        (fabsf(posc->right_osc.y) > state_limit))
    {
        return 0U;
    }
    return 1U;
}

/* 清空 Lp_Rp 平均窗口。 */
static void aosc_reset_phase_average(void)
{
    memset(s_phase_avg_buf, 0, sizeof(s_phase_avg_buf));
    s_phase_avg_len = 0U;
    s_phase_avg_index = 0U;
}

/* 计算固定长度移动平均，窗口未填满时按零填充处理。 */
static float phase_average(float data)
{
    uint16_t i;
    float sum = 0.0f;

    if (s_phase_avg_len == 0U)
    {
        s_phase_avg_len = 100U;
    }

    if (s_phase_avg_len > AOSC_PHASE_AVG_MAX_LEN)
    {
        s_phase_avg_len = AOSC_PHASE_AVG_MAX_LEN;
    }

    s_phase_avg_buf[s_phase_avg_index] = data;
    s_phase_avg_index++;
    if (s_phase_avg_index >= s_phase_avg_len)
    {
        s_phase_avg_index = 0U;
    }

    for (i = 0U; i < s_phase_avg_len; i++)
    {
        sum += s_phase_avg_buf[i];
    }

    return sum / (float)s_phase_avg_len;
}

static float lerpf(float start, float end, float progress)
{
    progress = aosc_clampf(progress, 0.0f, 1.0f);
    return start + (end - start) * progress;
}

static float lpf(float input, float prev_output, float alpha)
{
    alpha = aosc_clampf(alpha, 0.0f, 1.0f);
    return alpha * input + (1.0f - alpha) * prev_output;
}

/* 根据外部步行许可更新算法内部幅值过渡。 */
static void aosc_update_walk_state_machine(PaperOscillatorController *posc)
{
    const uint8_t walk_allowed = posc->walk_gate_allowed;
    const float enter_transition_s = (posc->params.walk_enter_transition_s > AOSC_EPS) ?
                                     posc->params.walk_enter_transition_s :
                                     posc->params.walk_transition_s;
    const float exit_transition_s = (posc->params.walk_exit_transition_s > AOSC_EPS) ?
                                    posc->params.walk_exit_transition_s :
                                    posc->params.walk_transition_s;
    const float amplitude_ref = posc->params.amplitude_ref_nm;
    float progress;

    switch (posc->walk_state)
    {
        case WALK_STATE_STOPPED:
            posc->current_amplitude = 0.0f;
            if (walk_allowed != 0U)
            {
                posc->walk_state = WALK_STATE_STOP2WALK;
                posc->statetimer1 = 0.0f;
                posc->saved_amplitude = 0.0f;
            }
            break;

        case WALK_STATE_STOP2WALK:
            posc->statetimer1 += posc->dt;
            progress = (enter_transition_s > AOSC_EPS) ?
                       (posc->statetimer1 / enter_transition_s) : 1.0f;
            posc->current_amplitude = lerpf(0.0f, amplitude_ref, progress);

            if (walk_allowed == 0U)
            {
                posc->walk_state = WALK_STATE_WALK2STOP;
                posc->statetimer2 = 0.0f;
                posc->saved_amplitude = posc->current_amplitude;
                posc->statetimer1 = 0.0f;
            }
            else if (posc->statetimer1 >= enter_transition_s)
            {
                posc->walk_state = WALK_STATE_WALKING;
                posc->current_amplitude = amplitude_ref;
                posc->statetimer1 = 0.0f;
            }
            break;

        case WALK_STATE_WALKING:
            posc->current_amplitude = amplitude_ref;
            if (walk_allowed == 0U)
            {
                posc->walk_state = WALK_STATE_WALK2STOP;
                posc->statetimer2 = 0.0f;
                posc->saved_amplitude = amplitude_ref;
            }
            break;

        case WALK_STATE_WALK2STOP:
            posc->statetimer2 += posc->dt;
            progress = (exit_transition_s > AOSC_EPS) ?
                       (posc->statetimer2 / exit_transition_s) : 1.0f;

            posc->current_amplitude = lerpf(posc->saved_amplitude, 0.0f, progress);

            if (walk_allowed != 0U)
            {
                posc->walk_state = WALK_STATE_STOP2WALK;
                posc->statetimer1 = 0.0f;
                posc->saved_amplitude = posc->current_amplitude;
                posc->statetimer2 = 0.0f;
            }
            else if (posc->statetimer2 >= exit_transition_s)
            {
                posc->walk_state = WALK_STATE_STOPPED;
                posc->current_amplitude = 0.0f;
                posc->statetimer2 = 0.0f;
            }
            break;

        default:
            posc->walk_state = WALK_STATE_STOPPED;
            posc->current_amplitude = 0.0f;
            posc->statetimer1 = 0.0f;
            posc->statetimer2 = 0.0f;
            break;
    }

}

/* 设置外部统一步行门控结果。 */
void AOSC_PaperOsc_SetWalkGate(PaperOscillatorController *posc, uint8_t allowed)
{
    if (posc == 0)
    {
        return;
    }

    posc->walk_gate_allowed = (allowed != 0U) ? 1U : 0U;
}

void AOSC_PaperOsc_AlignCommandPhase(PaperOscillatorController *posc,
                                     const AoscMotorData *left_data,
                                     const AoscMotorData *right_data)
{
    float differential_angle;
    float differential_velocity;
    float observed_phase;
    float phase_error;
    float omega;

    if ((posc == 0) || (left_data == 0) || (right_data == 0))
    {
        return;
    }

    omega = fmaxf(posc->command_frequency_rad_s, AOSC_TWO_PI * 0.5f);
    differential_angle = 0.5f * (left_data->angle_rad - right_data->angle_rad);
    differential_velocity = 0.5f * (posc->left_velocity_teaching -
                                     posc->right_velocity_teaching);
    posc->differential_motion_radius = sqrtf(
        differential_angle * differential_angle +
        (differential_velocity / omega) * (differential_velocity / omega));
    if (posc->differential_motion_radius < posc->params.phase_motion_min_rad)
    {
        return;
    }

    observed_phase = atan2f(-differential_velocity / omega,
                            differential_angle);
    phase_error = aosc_wrap_pi(observed_phase -
                                aosc_wrap_pi(posc->command_phase_unwrapped));
    posc->command_phase_unwrapped += phase_error;
    posc->phase_observation_rad = observed_phase;
    posc->phase_error_rad = 0.0f;
    posc->left_osc.phase = aosc_wrap_pi(posc->command_phase_unwrapped);
    posc->right_osc.phase = aosc_wrap_pi(posc->command_phase_unwrapped + AOSC_PI);
}

uint8_t AOSC_PaperOsc_OutputValid(const PaperOscillatorController *posc)
{
    return (posc != 0) ? posc->output_valid : 0U;
}

/* 初始化耦合自适应振荡器。 */
void AOSC_PaperOsc_Init(PaperOscillatorController *posc,
                        const PaperOscillatorParams *params,
                        float control_freq_hz)
{
    float initial_frequency_hz;

    if ((posc == 0) || (params == 0))
    {
        return;
    }

    memset(posc, 0, sizeof(*posc));
    posc->params = *params;

    initial_frequency_hz = (params->phase_nominal_freq_hz > AOSC_EPS) ?
                           params->phase_nominal_freq_hz : 0.95f;
    initial_frequency_hz = aosc_clampf(initial_frequency_hz,
                                       params->min_freq,
                                       params->max_freq);

    posc->u_left = posc->params.u0_left;
    posc->u_right = posc->params.u0_right;

    posc->left_osc.x = posc->u_left * 0.01f;
    posc->left_osc.y = 0.0f;
    posc->left_osc.phase = 0.0f;
    posc->left_osc.frequency = AOSC_TWO_PI * initial_frequency_hz;

    posc->right_osc.x = -posc->u_right * 0.01f;
    posc->right_osc.y = 0.0f;
    posc->right_osc.phase = -AOSC_PI;
    posc->right_osc.frequency = posc->left_osc.frequency;

    posc->estimated_freq = initial_frequency_hz;
    posc->command_frequency_rad_s = AOSC_TWO_PI * initial_frequency_hz;
    posc->command_phase_unwrapped = 0.0f;
    posc->debug_left_raw_phase = 0.0f;
    posc->debug_right_raw_phase = -AOSC_PI;
    posc->output_valid = 1U;
    posc->dt = (control_freq_hz > 0.0f) ? (1.0f / control_freq_hz) : 0.01f;
    posc->walk_state = WALK_STATE_STOPPED;

    aosc_reset_phase_average();
    s_phase_avg_len = (params->phase_avg_len == 0U) ? 100U : params->phase_avg_len;
    if (s_phase_avg_len > AOSC_PHASE_AVG_MAX_LEN)
    {
        s_phase_avg_len = AOSC_PHASE_AVG_MAX_LEN;
    }
}

/* 保留参数并清零运行状态。 */
void AOSC_PaperOsc_Reset(PaperOscillatorController *posc)
{
    PaperOscillatorParams params;
    float control_freq_hz;
    uint32_t numeric_fault_count;

    if (posc == 0)
    {
        return;
    }

    params = posc->params;
    control_freq_hz = (posc->dt > AOSC_EPS) ? (1.0f / posc->dt) : 100.0f;
    numeric_fault_count = posc->numeric_fault_count;
    AOSC_PaperOsc_Init(posc, &params, control_freq_hz);
    posc->numeric_fault_count = numeric_fault_count;
}

static void aosc_recover_numeric_fault(PaperOscillatorController *posc)
{
    PaperOscillatorParams params = posc->params;
    const float control_freq_hz = (posc->dt > AOSC_EPS) ?
                                  (1.0f / posc->dt) : 100.0f;
    const uint32_t numeric_fault_count = posc->numeric_fault_count + 1U;

    AOSC_PaperOsc_Init(posc, &params, control_freq_hz);
    posc->numeric_fault_count = numeric_fault_count;
    posc->output_valid = 0U;
}

/* 初始化时间管理器。 */
void DtManager_Init(DtManager *manager, float control_freq_hz)
{
    if (manager == 0)
    {
        return;
    }

    if (control_freq_hz <= 0.0f)
    {
        control_freq_hz = 100.0f;
    }

    manager->target_dt = 1.0f / control_freq_hz;
    manager->min_dt = 0.5f * manager->target_dt;
    manager->max_dt = 2.0f * manager->target_dt;
    manager->last_tick = HAL_GetTick();
    manager->actual_dt = manager->target_dt;
}

/* 计算实际控制周期。 */
float DtManager_Update(DtManager *manager)
{
    uint32_t current_tick;
    uint32_t elapsed;

    if (manager == 0)
    {
        return 0.0f;
    }

    current_tick = HAL_GetTick();
    elapsed = current_tick - manager->last_tick;
    manager->actual_dt = elapsed / 1000.0f;
    manager->last_tick = current_tick;

    /* 控制任务通常是 10 ms；首次或同一毫秒内重复调用时使用目标周期。 */
    if (manager->actual_dt <= 0.0f)
    {
        manager->actual_dt = manager->target_dt;
    }
    if (manager->actual_dt < manager->min_dt)
    {
        manager->actual_dt = manager->min_dt;
    }
    if (manager->actual_dt > manager->max_dt)
    {
        manager->actual_dt = manager->target_dt;
    }

    return manager->actual_dt;
}

/* 更新 Hopf 状态、差模观测相位和连续命令相位。 */
void AOSC_PaperOsc_Update(PaperOscillatorController *posc,
                          const AoscMotorData *left_data,
                          const AoscMotorData *right_data,
                          DtManager *mandt)
{
    float dt;
    float F_L;
    float F_R;
    float substep_dt;
    float remaining_dt;
    float input_alpha;
    float r2_left;
    float r2_right;
    float r_left;
    float r_right;
    float dx_left;
    float dy_left;
    float dx_right;
    float dy_right;
    float cos_left;
    float cos_right;
    float sin_left;
    float sin_right;
    float u_dot_left;
    float u_dot_right;
    float omega_dot_left;
    float omega_dot_right;
    float raw_phase_left;
    float raw_phase_right;
    float differential_angle;
    float differential_velocity;
    float observed_phase;
    float predicted_phase;
    float phase_error;
    float correction_rate;
    float command_frequency_dot;
    float nominal_frequency_rad_s;
    float phase_increment;
    float motion_radius;

    if ((posc == 0) || (left_data == 0) || (right_data == 0))
    {
        return;
    }

    dt = (mandt != 0) ? mandt->actual_dt : posc->dt;
    if (dt <= AOSC_EPS)
    {
        dt = (posc->dt > AOSC_EPS) ? posc->dt : 0.01f;
    }
    posc->dt = dt;

    /* 电驱 output_velocity 已是输出端 rad/s，低通后直接作为教学信号。 */
    input_alpha = aosc_clampf(posc->params.input_lpf_alpha, 0.0f, 1.0f);
    F_L = lpf(left_data->velocity_rad_s,
                        posc->left_velocity_teaching,
                        input_alpha);
    F_R = lpf(right_data->velocity_rad_s,
                        posc->right_velocity_teaching,
                        input_alpha);
    posc->left_velocity_teaching = F_L;
    posc->right_velocity_teaching = F_R;

    /* 子步积分保留 100 Hz 外部周期，同时降低强教学输入的数值冲击。 */
    substep_dt = posc->params.integration_step_s;
    if (substep_dt <= AOSC_EPS)
    {
        substep_dt = 0.002f;
    }
    remaining_dt = dt;
    while (remaining_dt > AOSC_EPS)
    {
        const float h = (remaining_dt > substep_dt) ? substep_dt : remaining_dt;

        r2_left = posc->left_osc.x * posc->left_osc.x +
                  posc->left_osc.y * posc->left_osc.y;
        r2_right = posc->right_osc.x * posc->right_osc.x +
                   posc->right_osc.y * posc->right_osc.y;
        r_left = sqrtf(r2_left + AOSC_EPS);
        r_right = sqrtf(r2_right + AOSC_EPS);

        dx_left = posc->params.eta *
                      (posc->u_left * posc->u_left - r2_left) *
                      posc->left_osc.x
                  - posc->left_osc.frequency * posc->left_osc.y
                  + posc->params.epsilon * F_L
                  /* 左右信号已经统一到人体髋关节坐标。自然步态在该坐标中
                   * 是反相的，因此耦合项应压低 xL+xR，而不是强迫 xL=xR。 */
                  - posc->params.nu *
                      (posc->right_osc.x + posc->left_osc.x);
        dy_left = posc->params.eta *
                      (posc->u_left * posc->u_left - r2_left) *
                      posc->left_osc.y
                  + posc->left_osc.frequency * posc->left_osc.x;
        dx_right = posc->params.eta *
                       (posc->u_right * posc->u_right - r2_right) *
                       posc->right_osc.x
                   - posc->right_osc.frequency * posc->right_osc.y
                   + posc->params.epsilon * F_R
                   - posc->params.nu *
                       (posc->left_osc.x + posc->right_osc.x);
        dy_right = posc->params.eta *
                       (posc->u_right * posc->u_right - r2_right) *
                       posc->right_osc.y
                   + posc->right_osc.frequency * posc->right_osc.x;

        posc->left_osc.x += dx_left * h;
        posc->left_osc.y += dy_left * h;
        posc->right_osc.x += dx_right * h;
        posc->right_osc.y += dy_right * h;

        /* 自适应律使用本次积分后的半径。 */
        r2_left = posc->left_osc.x * posc->left_osc.x +
                  posc->left_osc.y * posc->left_osc.y;
        r2_right = posc->right_osc.x * posc->right_osc.x +
                   posc->right_osc.y * posc->right_osc.y;
        r_left = sqrtf(r2_left + AOSC_EPS);
        r_right = sqrtf(r2_right + AOSC_EPS);
        cos_left = posc->left_osc.x / (r_left + AOSC_EPS);
        cos_right = posc->right_osc.x / (r_right + AOSC_EPS);
        sin_left = posc->left_osc.y / (r_left + AOSC_EPS);
        sin_right = posc->right_osc.y / (r_right + AOSC_EPS);

        u_dot_left = posc->params.lambda * F_L * cos_left -
                     posc->params.u_leak *
                         (posc->u_left - posc->params.u0_left);
        u_dot_right = posc->params.lambda * F_R * cos_right -
                      posc->params.u_leak *
                          (posc->u_right - posc->params.u0_right);
        posc->u_left += u_dot_left * h;
        posc->u_right += u_dot_right * h;
        posc->u_left = aosc_clampf(posc->u_left,
                                    posc->params.u_min,
                                    posc->params.u_max);
        posc->u_right = aosc_clampf(posc->u_right,
                                     posc->params.u_min,
                                     posc->params.u_max);

        omega_dot_left = -posc->params.lambda * F_L *
                         (sin_left / (r_left + AOSC_EPS));
        omega_dot_right = -posc->params.lambda * F_R *
                          (sin_right / (r_right + AOSC_EPS));
        posc->left_osc.frequency += omega_dot_left * h;
        posc->right_osc.frequency += omega_dot_right * h;
        posc->left_osc.frequency = aosc_clampf(posc->left_osc.frequency,
                                                AOSC_TWO_PI * posc->params.min_freq,
                                                AOSC_TWO_PI * posc->params.max_freq);
        posc->right_osc.frequency = aosc_clampf(posc->right_osc.frequency,
                                                 AOSC_TWO_PI * posc->params.min_freq,
                                                 AOSC_TWO_PI * posc->params.max_freq);
        remaining_dt -= h;
    }

    if (aosc_numeric_state_valid(posc) == 0U)
    {
        aosc_recover_numeric_fault(posc);
        return;
    }

    r_left = sqrtf(posc->left_osc.x * posc->left_osc.x +
                   posc->left_osc.y * posc->left_osc.y + AOSC_EPS);
    r_right = sqrtf(posc->right_osc.x * posc->right_osc.x +
                    posc->right_osc.y * posc->right_osc.y + AOSC_EPS);
    posc->debug_rL = r_left;
    posc->debug_rR = r_right;
    raw_phase_left = atan2f(posc->left_osc.y, posc->left_osc.x);
    raw_phase_right = atan2f(posc->right_osc.y, posc->right_osc.x);
    posc->debug_left_raw_phase = raw_phase_left;
    posc->debug_right_raw_phase = raw_phase_right;

    /* 差模 q 抑制双腿同向运动；观测相位只对连续时钟作限速校正。 */
    differential_angle = 0.5f * (left_data->angle_rad - right_data->angle_rad);
    differential_velocity = 0.5f * (F_L - F_R);
    nominal_frequency_rad_s = AOSC_TWO_PI *
        ((posc->params.phase_nominal_freq_hz > AOSC_EPS) ?
         posc->params.phase_nominal_freq_hz : 0.95f);
    predicted_phase = posc->command_phase_unwrapped +
                      posc->command_frequency_rad_s * dt;
    observed_phase = atan2f(
        -differential_velocity /
            fmaxf(posc->command_frequency_rad_s, AOSC_TWO_PI * 0.5f),
        differential_angle);
    phase_error = aosc_wrap_pi(observed_phase -
                                aosc_wrap_pi(predicted_phase));
    motion_radius = sqrtf(
        differential_angle * differential_angle +
        (differential_velocity /
         fmaxf(posc->command_frequency_rad_s, AOSC_TWO_PI * 0.5f)) *
        (differential_velocity /
         fmaxf(posc->command_frequency_rad_s, AOSC_TWO_PI * 0.5f)));

    correction_rate = 0.0f;
    command_frequency_dot = 0.0f;
    if (motion_radius >= posc->params.phase_motion_min_rad)
    {
        correction_rate = aosc_clampf(
            posc->params.phase_feedback_gain_s * phase_error,
            -posc->params.phase_correction_limit_rad_s,
             posc->params.phase_correction_limit_rad_s);
        command_frequency_dot += posc->params.phase_frequency_gain *
                                 phase_error;
    }
    else
    {
        /* 有有效步态时不强拉回0.95 Hz，否则快走会长期依赖饱和相位修正。
         * 只在差模运动消失后，才让空载时钟回到名义步频。 */
        command_frequency_dot = posc->params.phase_frequency_leak *
                                (nominal_frequency_rad_s -
                                 posc->command_frequency_rad_s);
    }
    posc->command_frequency_rad_s += command_frequency_dot * dt;
    posc->command_frequency_rad_s = aosc_clampf(
        posc->command_frequency_rad_s,
        AOSC_TWO_PI * posc->params.min_freq,
        AOSC_TWO_PI * posc->params.max_freq);
    phase_increment = (posc->command_frequency_rad_s + correction_rate) * dt;
    phase_increment = aosc_clampf(phase_increment,
                                  AOSC_TWO_PI * 0.35f * dt,
                                  AOSC_TWO_PI * 2.30f * dt);
    posc->command_phase_unwrapped += phase_increment;
    posc->left_osc.phase = aosc_wrap_pi(posc->command_phase_unwrapped);
    posc->right_osc.phase = aosc_wrap_pi(posc->command_phase_unwrapped + AOSC_PI);
    posc->phase_observation_rad = observed_phase;
    posc->phase_error_rad = phase_error;
    posc->phase_correction_rad_s = correction_rate;
    posc->differential_motion_radius = motion_radius;
    posc->estimated_freq = posc->command_frequency_rad_s / AOSC_TWO_PI;

    /* 保留原始Hopf相位差观测，不让它参与命令力矩。 */
    posc->Lp_Rp_raw = fabsf(fabsf(raw_phase_left) -
                            fabsf(raw_phase_right));
    posc->Lp_Rp = phase_average(posc->Lp_Rp_raw);

    aosc_update_walk_state_machine(posc);
    posc->output_valid = 1U;
}

/* 由连续命令相位生成左右候选力矩。 */
void AOSC_PaperOsc_GetTorque(PaperOscillatorController *posc,
                             float *left_torque,
                             float *right_torque)
{
    float phase_left;
    float phase_right;
    float left_velocity_shape;
    float right_velocity_shape;
    float left_profile;
    float right_profile;
    float shape_exponent;
    float speed_scale;
    float speed_span;
    float amplitude;
    const float internal_limit =
        (posc != 0) ? (posc->params.torque_gain * 2.0f) : 0.0f;

    if ((posc == 0) || (left_torque == 0) || (right_torque == 0))
    {
        return;
    }

    if (posc->output_valid == 0U)
    {
        *left_torque = 0.0f;
        *right_torque = 0.0f;
        return;
    }

    phase_left = posc->left_osc.phase + posc->params.phase_offset;
    phase_right = posc->right_osc.phase + posc->params.phase_offset;

    /* 用幂次正弦近似论文中的相位-步频-髋力矩曲面；不等同于论文数据库。 */
    shape_exponent = (posc->params.torque_shape_exponent > 1.0f) ?
                     posc->params.torque_shape_exponent : 1.35f;
    left_velocity_shape = -sinf(phase_left);
    right_velocity_shape = -sinf(phase_right);
    left_profile = powf(fabsf(left_velocity_shape),
                        (left_velocity_shape >= 0.0f) ?
                        shape_exponent : (1.0f + 0.15f * (shape_exponent - 1.0f)));
    right_profile = powf(fabsf(right_velocity_shape),
                         (right_velocity_shape >= 0.0f) ?
                         shape_exponent : (1.0f + 0.15f * (shape_exponent - 1.0f)));
    if (left_velocity_shape < 0.0f)
    {
        left_profile = -left_profile;
    }
    if (right_velocity_shape < 0.0f)
    {
        right_profile = -right_profile;
    }

    speed_span = posc->params.torque_full_scale_freq_hz -
                 posc->params.min_freq;
    if (speed_span > AOSC_EPS)
    {
        speed_scale = posc->params.torque_slow_speed_scale +
            (1.0f - posc->params.torque_slow_speed_scale) *
            (posc->estimated_freq - posc->params.min_freq) / speed_span;
    }
    else
    {
        speed_scale = 1.0f;
    }
    speed_scale = aosc_clampf(speed_scale,
                              posc->params.torque_slow_speed_scale,
                              1.0f);
    amplitude = posc->current_amplitude * speed_scale;

    /* 应用层再根据电机镜像安装关系转换发送方向。 */
    *left_torque = -amplitude * left_profile;
    *right_torque = -amplitude * right_profile;

    if (internal_limit > 0.0f)
    {
        *left_torque = aosc_clampf(*left_torque,
                                   -internal_limit,
                                   internal_limit);
        *right_torque = aosc_clampf(*right_torque,
                                    -internal_limit,
                                    internal_limit);
    }

}
