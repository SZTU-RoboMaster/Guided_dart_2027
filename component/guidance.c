#include "guidance.h"
#include "dart_config.h"
#include "lora_runtime_config.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f

static float clampf(float value, float lo, float hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

/* 计算当前滚转补偿坐标系中，机体转动对惯性视线角速度的贡献。 */
static void los_rotation_rates(float yaw, float pitch, float roll,
                               float frame_roll_rate,
                               float p, float q, float r,
                               float *yaw_rate, float *pitch_rate)
{
    const float x = tanf(yaw - DART_CAMERA_YAW_OFFSET_RAD);
    const float y = tanf(pitch - DART_CAMERA_PITCH_OFFSET_RAD);
    const float c = cosf(roll);
    const float s = sinf(roll);
    const float q_level = c * q - s * r;
    const float r_level = s * q + c * r;
    const float p_relative = p - frame_roll_rate;

    *yaw_rate = r_level
              - (p_relative * y + q_level * x * y) / (1.0f + x * x);
    *pitch_rate = -q_level
                + (p_relative * x + r_level * x * y) / (1.0f + y * y);
}

/* 按丢帧滞后时间估算预测相对视线的二维误差上界 (rad)。 */
static float prediction_uncertainty(float age_s)
{
    const float axis_uncertainty = DART_GUIDANCE_PREDICT_RATE_UNCERTAINTY_RAD_S * age_s
        + 0.5f * DART_GUIDANCE_PREDICT_ACCEL_UNCERTAINTY_RAD_S2 * age_s * age_s;
    return 1.41421356237f * axis_uncertainty;
}

#if DART_GUIDANCE_VELOCITY_FEEDBACK_ENABLE
static float wrap_pi(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}
#endif

void guidance_get_tgo_gains(float tgo_s, float *pitch_gain, float *yaw_gain)
{
  *pitch_gain = 1.0f;
  *yaw_gain = 1.0f;
  if (isfinite(tgo_s) && tgo_s >= 0.0f) {
    const float denominator_s = fmaxf(tgo_s, DART_GUIDANCE_TGO_MIN_S);
    *pitch_gain = fminf(DART_GUIDANCE_TGO_PITCH_REFERENCE_S / denominator_s,
                       DART_GUIDANCE_TGO_PITCH_GAIN_MAX);
    *yaw_gain = fminf(DART_GUIDANCE_TGO_YAW_REFERENCE_S / denominator_s,
                     DART_GUIDANCE_TGO_YAW_GAIN_MAX);
  }
}

void guidance_apply_tgo_gain(float tgo_s, float *q_cmd, float *r_cmd)
{
  float pitch_gain, yaw_gain;
  guidance_get_tgo_gains(tgo_s, &pitch_gain, &yaw_gain);

  /* 两轴分别缩放基础指令，内环角速度反馈与角加速度阻尼系数保持原值。 */
  *q_cmd = clampf(*q_cmd * pitch_gain, -DART_GUIDANCE_RATE_LIMIT,
                                     DART_GUIDANCE_RATE_LIMIT);
  *r_cmd = clampf(*r_cmd * yaw_gain, -DART_GUIDANCE_RATE_LIMIT,
                                   DART_GUIDANCE_RATE_LIMIT);
}

/* 弱追踪项权重由配置开关决定: 开启时随 T_go 增大而增大, 末端归零。 */
static float capture_weight(float tgo)
{
#if DART_GUIDANCE_CAPTURE_DECAY_ENABLE
    const float span = DART_GUIDANCE_FAR_TGO_S - DART_GUIDANCE_NEAR_TGO_S;
    const float t = (span > 1.0e-3f)
                  ? (tgo - DART_GUIDANCE_NEAR_TGO_S) / span : 1.0f;
    return clampf(t, 0.0f, 1.0f);
#else
    (void)tgo;
    return 1.0f;
#endif
}

static float clamp_tgo(float tgo_s)
{
  return clampf(tgo_s, DART_GUIDANCE_TGO_EST_MIN_S,
                DART_GUIDANCE_TGO_EST_MAX_S);
}

static float fallback_tgo(float speed, float flight_time)
{
    const float tau = DART_V_TAU_S;
    const float travelled = DART_V_LAUNCH_MPS * tau
                          * (1.0f - expf(-flight_time / tau));
    const float remaining = fmaxf(0.0f, DART_TARGET_RANGE_M - travelled);
    return clamp_tgo(remaining / fmaxf(speed, 1.0f));
}

static float estimate_tgo(guidance_t *g, const vision_frame_t *f,
                          float speed, float flight_time, float dt)
{
    float radius = fmaxf((float)f->radius_px, 1.0f);
    if (!g->target_initialized) {
        g->radius_est = radius;
        g->radius_rate = 0.0f;
    } else {
        const float raw_rate = (radius - g->last_radius) / fmaxf(dt, 0.005f);
        g->radius_est += 0.25f * (radius - g->radius_est);
        g->radius_rate += 0.18f * (raw_rate - g->radius_rate);
    }
    g->last_radius = radius;

    float tgo = fallback_tgo(speed, flight_time);
    if (f->distance_dm > 0U && f->distance_dm < 1000U) {
        tgo = ((float)f->distance_dm * 0.1f) / fmaxf(speed, 1.0f);
    } else if (g->radius_rate > 1.0f && g->radius_est > 2.0f) {
        const float optical_tgo = g->radius_est / g->radius_rate;
        if (optical_tgo >= 0.20f && optical_tgo <= 3.0f) {
            tgo = 0.65f * g->last_tgo_s + 0.35f * optical_tgo;
        }
    }
    return clamp_tgo(tgo);
}

void guidance_init(guidance_t *g)
{
    memset(g, 0, sizeof(*g));
    ab_filter_init(&g->yaw_filter, DART_GUIDANCE_FILTER_ALPHA,
                   DART_GUIDANCE_FILTER_BETA, 0.02f);
    ab_filter_init(&g->pitch_filter, DART_GUIDANCE_FILTER_ALPHA,
                   DART_GUIDANCE_FILTER_BETA, 0.02f);
    ab_filter_set_limits(&g->yaw_filter, 0.75f, 3.0f);
    ab_filter_set_limits(&g->pitch_filter, 0.75f, 3.0f);
    /* λ̈ 改为视觉 λ̇ 帧间差分, 不再用 γ 通道 (gamma=0 退化为 α-β)。 */
    ab_filter_set_gamma(&g->yaw_filter, DART_GUIDANCE_FILTER_GAMMA);
    ab_filter_set_gamma(&g->pitch_filter, DART_GUIDANCE_FILTER_GAMMA);
    g->last_tgo_s = 1.5f;
    g->last_speed_mps = DART_V_LAUNCH_MPS;
    g->initialized = true;
}

void guidance_record_gyro(guidance_t *g, float p_rad_s, float q_rad_s, float r_rad_s)
{
    if (g == NULL) return;
    const uint8_t idx = g->gyro_ring_head;
    g->gyro_ring_p[idx] = p_rad_s;
    g->gyro_ring_q[idx] = q_rad_s;
    g->gyro_ring_r[idx] = r_rad_s;
    g->gyro_ring_head = (uint8_t)((idx + 1U) % 20U);
    if (g->gyro_ring_count < 20U) {
        g->gyro_ring_count++;
    }
}

static void guidance_get_synced_gyro(const guidance_t *g,
                                     float delay_s,
                                     float p_now, float q_now, float r_now,
                                     float *p_out, float *q_out, float *r_out)
{
#if DART_GUIDANCE_GYRO_SYNC_ENABLE
    if (g != NULL && g->gyro_ring_count > 0U) {
        int32_t lag = (int32_t)(delay_s / DART_CONTROL_DT + 0.5f);
        if (lag < 0) lag = 0;
        if (lag >= (int32_t)g->gyro_ring_count) lag = (int32_t)g->gyro_ring_count - 1;
        const uint8_t latest = (uint8_t)((g->gyro_ring_head + 19U) % 20U);
        const uint8_t idx = (uint8_t)((latest + 20U - (uint8_t)lag) % 20U);
        *p_out = g->gyro_ring_p[idx];
        *q_out = g->gyro_ring_q[idx];
        *r_out = g->gyro_ring_r[idx];
        return;
    }
#else
    (void)g;
    (void)delay_s;
#endif
    *p_out = p_now;
    *q_out = q_now;
    *r_out = r_now;
}

void guidance_reset_target(guidance_t *g)
{
    ab_filter_reset(&g->yaw_filter);
    ab_filter_reset(&g->pitch_filter);
    g->yaw_los_rate = 0.0f;
    g->pitch_los_rate = 0.0f;
    g->radius_est = 0.0f;
    g->radius_rate = 0.0f;
    g->last_radius = 0.0f;
    g->held_q_cmd = 0.0f;
    g->held_r_cmd = 0.0f;
    g->yaw_los_integral = 0.0f;
    g->pitch_los_integral = 0.0f;
    g->yaw_rho = DART_GUIDANCE_ISMCG_RHO_MIN;
    g->pitch_rho = DART_GUIDANCE_ISMCG_RHO_MIN;
    g->yaw_lam_d_prev = 0.0f;
    g->pitch_lam_d_prev = 0.0f;
    g->yaw_lam_dd = 0.0f;
    g->pitch_lam_dd = 0.0f;
    g->predict_yaw_los = 0.0f;
    g->predict_pitch_los = 0.0f;
    g->predict_yaw_rate = 0.0f;
    g->predict_pitch_rate = 0.0f;
    g->predict_last_tick_ms = 0U;
    g->predict_initialized = false;
    g->target_initialized = false;
}

bool guidance_update(guidance_t *g,
                     const vision_frame_t *frame,
                     float roll_rad,
                     float roll_rate_rad_s,
                     float p_rad_s,
                     float q_rad_s,
                     float r_rad_s,
                     float speed_m_s,
                     float track_yaw_rad,
                     float track_pitch_rad,
                     bool track_valid,
                     float flight_time_s,
                     float frame_dt_s,
                     uint32_t frame_age_ms,
                     uint32_t now_ms,
                     guidance_output_t *out)
{
    if (g == NULL || frame == NULL || out == NULL || !g->initialized
        || !vision_frame_is_valid(frame)) return false;

    memset(out, 0, sizeof(*out));
    const lora_runtime_config_t *runtime = lora_runtime_config_get();
    const float dt = clampf(frame_dt_s, 0.008f, 0.080f);
    /* 图像年龄只用于回推采集姿态；舵机延迟只参与执行时刻预测。 */
    const float observation_age = DART_CAMERA_PIPELINE_DELAY_S
                                + (float)frame_age_ms * 0.001f;
    const float total_delay = observation_age + DART_SERVO_DELAY_S;
    float roll_at_capture = roll_rad;
#if DART_ROLL_PHASE_LEAD_ENABLE
    roll_at_capture -= roll_rate_rad_s * observation_age;
#endif

    /* 图像采集时刻的归一化图像坐标及其变化率。 */
    const float x = ((float)frame->cx - DART_CAMERA_CX_PX)
                  / DART_CAMERA_FX_PX;
    const float y = ((float)frame->cy - DART_CAMERA_CY_PX)
                  / DART_CAMERA_FY_PX;
    const float xd = (float)frame->vx_px_s / DART_CAMERA_FX_PX;
    const float yd = (float)frame->vy_px_s / DART_CAMERA_FY_PX;

    /* 位置旋转到滚转补偿坐标系；速度包含旋转矩阵自身的时间导数。 */
    const float c = cosf(roll_at_capture);
    const float s = sinf(roll_at_capture);
    const float xb = c * x - s * y;
    const float yb = s * x + c * y;
    const float xdb = c * xd - s * yd - roll_rate_rad_s * yb;
    const float ydb = s * xd + c * yd + roll_rate_rad_s * xb;

    const float yaw_meas = atan2f(xb, 1.0f) + runtime->camera_yaw_offset_rad;
    const float pitch_meas = atan2f(yb, 1.0f) + runtime->camera_pitch_offset_rad;
    /* 相对视线速率送入位置滤波器，惯性视线速率由陀螺补偿后独立保存。 */
    const float yaw_relative_rate_meas = xdb / (1.0f + xb * xb);
    const float pitch_relative_rate_meas = ydb / (1.0f + yb * yb);
    const float rate_alpha = 1.0f
                           - expf(-dt / DART_GUIDANCE_FILTER_RATE_TAU_S);

    float p_sync, q_sync, r_sync;
    guidance_get_synced_gyro(g, observation_age + DART_GUIDANCE_GYRO_SYNC_DELAY_S,
                             p_rad_s, q_rad_s, r_rad_s,
                             &p_sync, &q_sync, &r_sync);

    float yaw_rotation_rate, pitch_rotation_rate;
    los_rotation_rates(yaw_meas, pitch_meas, roll_at_capture,
                       p_sync, p_sync, q_sync, r_sync,
                       &yaw_rotation_rate, &pitch_rotation_rate);
    const float yaw_inertial_rate_meas = yaw_relative_rate_meas
                                       + yaw_rotation_rate;
    const float pitch_inertial_rate_meas = pitch_relative_rate_meas
                                         + pitch_rotation_rate;

    ab_filter_set_dt(&g->yaw_filter, dt);
    ab_filter_set_dt(&g->pitch_filter, dt);
    if (!g->target_initialized) {
        ab_filter_set_state(&g->yaw_filter, yaw_meas, yaw_relative_rate_meas);
        ab_filter_set_state(&g->pitch_filter, pitch_meas, pitch_relative_rate_meas);
        g->yaw_los_rate = yaw_inertial_rate_meas;
        g->pitch_los_rate = pitch_inertial_rate_meas;
        g->yaw_lam_dd = 0.0f;
        g->pitch_lam_dd = 0.0f;
    } else {
        const float dd_alpha   = 1.0f
                               - expf(-dt / DART_GUIDANCE_FILTER_DD_TAU_S);

        ab_filter_update(&g->yaw_filter, yaw_meas);
        ab_filter_update(&g->pitch_filter, pitch_meas);
        /* 位置滤波状态只融合相对视线速率。 */
        g->yaw_filter.rate += rate_alpha
                            * (yaw_relative_rate_meas - g->yaw_filter.rate);
        g->pitch_filter.rate += rate_alpha
                              * (pitch_relative_rate_meas - g->pitch_filter.rate);

        /* 惯性视线速率先补偿机体转动，再独立低通，避免两类速率混入同一状态。 */
        g->yaw_los_rate += rate_alpha
                         * (yaw_inertial_rate_meas - g->yaw_los_rate);
        g->pitch_los_rate += rate_alpha
                           * (pitch_inertial_rate_meas - g->pitch_los_rate);

        /* λ̈ 对独立低通后的惯性视线速率差分。 */
        const float raw_yaw_dd = (g->yaw_los_rate - g->yaw_lam_d_prev) / dt;
        const float raw_pitch_dd = (g->pitch_los_rate - g->pitch_lam_d_prev) / dt;
        g->yaw_lam_dd += dd_alpha * (raw_yaw_dd - g->yaw_lam_dd);
        g->pitch_lam_dd += dd_alpha * (raw_pitch_dd - g->pitch_lam_dd);
        g->yaw_lam_dd = clampf(g->yaw_lam_dd, -DART_GUIDANCE_FILTER_ACC_LIMIT,
                                             DART_GUIDANCE_FILTER_ACC_LIMIT);
        g->pitch_lam_dd = clampf(g->pitch_lam_dd, -DART_GUIDANCE_FILTER_ACC_LIMIT,
                                               DART_GUIDANCE_FILTER_ACC_LIMIT);
    }

    g->yaw_lam_d_prev = g->yaw_los_rate;
    g->pitch_lam_d_prev = g->pitch_los_rate;

    const float tgo = estimate_tgo(g, frame, speed_m_s, flight_time_s, dt);

    /* ── 制导指令 (两模式共享主体) ──
     * λ   : 平滑相对视线角 (est)
     * λ̇   : 独立低通后的惯性视线角速度 (yaw_los_rate / pitch_los_rate)
     * 指令 = 弱追踪项 (远距拉回视场) + N·λ̇ (碰撞航线)
     *       + 速度方向修正项 + 机动处理项
     * 机动处理项按模式不同:
     *   APN   : K_ff·λ̈       前馈 (依赖 λ̈ 质量)
     *   ISMCG : ρ·sat(s/ε)    鲁棒抑制 (不依赖 λ̈) */
    const float yaw_lam   = g->yaw_filter.est;
    const float yaw_lam_d = g->yaw_los_rate;
    const float pitch_lam   = g->pitch_filter.est;
    const float pitch_lam_d = g->pitch_los_rate;

    /* 弱追踪项用于拉回视场；俯仰按比例缩减防止抛物线初段压头钻地。 */
    g->last_speed_mps = fmaxf(speed_m_s, 5.0f);
    const float g_los_bias = DART_GUIDANCE_GRAVITY_COMP_GAIN * 9.80665f / g->last_speed_mps;
    const float cap_w = capture_weight(tgo);
    const float yaw_capture = DART_GUIDANCE_K_CAPTURE * cap_w
                            * (yaw_lam + g->yaw_filter.rate * total_delay);
    const float pitch_capture = DART_GUIDANCE_K_CAPTURE * DART_GUIDANCE_K_CAPTURE_PITCH_SCALE * cap_w
                              * (pitch_lam + g->pitch_filter.rate * total_delay);

    /* 比例导引主导项: 俯仰扣除重力抛物线自然视线角速度 g_los_bias */
    const float yaw_pn = runtime->guidance_nav_ratio * yaw_lam_d;
    const float pitch_pn = runtime->guidance_nav_ratio * (pitch_lam_d - g_los_bias);

    /* 速度方向反馈只补偿速度相对机体的偏角。
     * 目标相对速度方向的误差为 LOS - track，其中 LOS 部分已经由
     * capture 项和比例导引项处理，因此这里加入缺失的 -track。 */
    float yaw_velocity_feedback = 0.0f;
    float pitch_velocity_feedback = 0.0f;
#if DART_GUIDANCE_VELOCITY_FEEDBACK_ENABLE
    if (track_valid && isfinite(track_yaw_rad) && isfinite(track_pitch_rad)) {
        const float yaw_track = clampf(wrap_pi(track_yaw_rad),
                                       -DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD,
                                        DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD);
        const float pitch_track = clampf(wrap_pi(track_pitch_rad),
                                         -DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD,
                                          DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD);
        yaw_velocity_feedback = -DART_GUIDANCE_VELOCITY_YAW_GAIN * yaw_track;
        pitch_velocity_feedback = -DART_GUIDANCE_VELOCITY_PITCH_GAIN * pitch_track;
    }
#else
    (void)track_yaw_rad;
    (void)track_pitch_rad;
    (void)track_valid;
#endif

    float yaw_feed;
    float pitch_feed;
#if DART_GUIDANCE_MODE_ISMCG
    /* ── 自适应积分滑模 (ISMCG) ──
     * 滑模面 s = λ̇ + k_i·∫λ̇ dt, 目标把 λ̇ 收敛到零;
     * 积分项让系统起始即在滑模面上, 消除趋近段抖振;
     * 自适应上界 ρ 用 |s| (一阶量) 在线估计, 不引入 λ̈ 噪声;
     * 边界层 sat(s/ε) 替代符号函数, 抑制离散抖振。 */
    g->yaw_los_integral   += yaw_lam_d * dt;
    g->pitch_los_integral += pitch_lam_d * dt;
    g->yaw_los_integral   = clampf(g->yaw_los_integral,
                                   -DART_GUIDANCE_ISMCG_INT_LIMIT,
                                    DART_GUIDANCE_ISMCG_INT_LIMIT);
    g->pitch_los_integral = clampf(g->pitch_los_integral,
                                   -DART_GUIDANCE_ISMCG_INT_LIMIT,
                                    DART_GUIDANCE_ISMCG_INT_LIMIT);
    const float yaw_s   = yaw_lam_d + DART_GUIDANCE_ISMCG_K_I * g->yaw_los_integral;
    const float pitch_s = pitch_lam_d + DART_GUIDANCE_ISMCG_K_I * g->pitch_los_integral;

    g->yaw_rho += (DART_GUIDANCE_ISMCG_GAMMA_RHO * fabsf(yaw_s)
                   - DART_GUIDANCE_ISMCG_DECAY * g->yaw_rho) * dt;
    g->pitch_rho += (DART_GUIDANCE_ISMCG_GAMMA_RHO * fabsf(pitch_s)
                     - DART_GUIDANCE_ISMCG_DECAY * g->pitch_rho) * dt;
    g->yaw_rho   = clampf(g->yaw_rho,
                          DART_GUIDANCE_ISMCG_RHO_MIN, DART_GUIDANCE_ISMCG_RHO_MAX);
    g->pitch_rho = clampf(g->pitch_rho,
                          DART_GUIDANCE_ISMCG_RHO_MIN, DART_GUIDANCE_ISMCG_RHO_MAX);

    yaw_feed   = g->yaw_rho   * clampf(yaw_s   / DART_GUIDANCE_ISMCG_EPS, -1.0f, 1.0f);
    pitch_feed = g->pitch_rho * clampf(pitch_s / DART_GUIDANCE_ISMCG_EPS, -1.0f, 1.0f);
#else
    /* ── 增广比例导引 (APN): 目标机动前馈, λ̈ 由视觉 λ̇ 差分得到 ── */
    const float yaw_lam_dd   = g->yaw_lam_dd;
    const float pitch_lam_dd = g->pitch_lam_dd;
    yaw_feed   = DART_GUIDANCE_K_ACCEL_FEED * yaw_lam_dd;
    pitch_feed = DART_GUIDANCE_K_ACCEL_FEED * pitch_lam_dd;
#endif

    /* 置信度缩放。下限受 DART_GUIDANCE_CONF_SCALE_MIN 约束: 该乘子作用在整条
     * 指令上, 等价于缩放导航比, 过低会使 N 掉出比例导引稳定区间。 */
    const float confidence_scale = clampf(((float)frame->confidence - 35.0f) / 45.0f,
                                          DART_GUIDANCE_CONF_SCALE_MIN, 1.0f);

    out->p_cmd = clampf(-DART_GUIDANCE_ROLL_KP * roll_rad,
                        -DART_GUIDANCE_ROLL_RATE_LIMIT,
                         DART_GUIDANCE_ROLL_RATE_LIMIT);
    out->r_cmd = DART_GUIDANCE_YAW_SIGN * confidence_scale
               * (yaw_capture + yaw_pn + yaw_feed + yaw_velocity_feedback);
    out->q_cmd = DART_GUIDANCE_PITCH_SIGN * confidence_scale
               * (pitch_capture + pitch_pn + pitch_feed + pitch_velocity_feedback)
               /* 基础偏置独立叠加，不被置信度缩放；进入内环前随整条指令乘反比增益。 */
               + DART_GUIDANCE_PITCH_SIGN * runtime->guidance_pitch_bias_rate;
    out->q_cmd = clampf(out->q_cmd, -runtime->guidance_rate_limit,
                                      runtime->guidance_rate_limit);
    out->r_cmd = clampf(out->r_cmd, -runtime->guidance_rate_limit,
                                      runtime->guidance_rate_limit);
    out->los_yaw = yaw_lam;
    out->los_pitch = pitch_lam;
    out->los_yaw_rate = g->yaw_los_rate;
    out->los_pitch_rate = g->pitch_los_rate;
    out->t_go_s = tgo;
    out->total_delay_s = total_delay;
    out->authority = confidence_scale;

    /* 从当前观测状态初始化短时预测器，相对位置按相对速率推进到当前控制拍。 */
    g->predict_yaw_los = yaw_lam + g->yaw_filter.rate * observation_age;
    g->predict_pitch_los = pitch_lam + g->pitch_filter.rate * observation_age;
    g->predict_yaw_rate = yaw_lam_d + g->yaw_lam_dd * observation_age;
    g->predict_pitch_rate = pitch_lam_d + g->pitch_lam_dd * observation_age;
    g->predict_last_tick_ms = now_ms;
    g->predict_initialized = true;

    g->held_q_cmd = out->q_cmd;
    g->held_r_cmd = out->r_cmd;
    g->last_tgo_s = tgo;
    g->last_confidence = frame->confidence;
    g->target_initialized = true;
    return true;
}

void guidance_hold(const guidance_t *g,
                   float roll_rad,
                   uint32_t frame_age_ms,
                   guidance_output_t *out)
{
    memset(out, 0, sizeof(*out));
    out->p_cmd = clampf(-DART_GUIDANCE_ROLL_KP * roll_rad,
                        -DART_GUIDANCE_ROLL_RATE_LIMIT,
                         DART_GUIDANCE_ROLL_RATE_LIMIT);
    float fade = 1.0f;
    if (frame_age_ms > DART_VISION_FRESH_MS) {
        const float span = (float)(DART_VISION_COAST_MS - DART_VISION_FRESH_MS);
        if (span > 0.0f) {
            fade = 1.0f - ((float)frame_age_ms - DART_VISION_FRESH_MS) / span;
            fade = clampf(fade, 0.0f, 1.0f);
        } else {
            fade = 0.0f;
        }
    }
    out->q_cmd = g->held_q_cmd * fade;
    out->r_cmd = g->held_r_cmd * fade;
    out->los_yaw = g->yaw_filter.est;
    out->los_pitch = g->pitch_filter.est;
    out->los_yaw_rate = g->yaw_los_rate;
    out->los_pitch_rate = g->pitch_los_rate;
    /* t_go 在保持期间继续递减, 不能冻结。
     * d(R/V)/dt ≈ -1 (镖以 ≈V 接近近乎静止的目标), 即 t_go 每秒减 1 s。
     * 冻结它会让后续反比增益沿用过期值。输出仍是基础指令，
     * 主控制循环每周期只施加一次反比增益。
     * 时间范围与新帧估计一致，避免使用捕获项阈值抬高近距估计。 */
  out->t_go_s = clamp_tgo(g->last_tgo_s - (float)frame_age_ms * 0.001f);
    out->authority = fade;
}

void guidance_predict_hold(guidance_t *g,
                           float roll_rad,
                           float p_rad_s,
                           float q_rad_s,
                           float r_rad_s,
                           float track_yaw_rad,
                           float track_pitch_rad,
                           bool track_valid,
                           uint32_t frame_age_ms,
                           uint32_t now_ms,
                           guidance_output_t *out)
{
    memset(out, 0, sizeof(*out));
    out->p_cmd = clampf(-DART_GUIDANCE_ROLL_KP * roll_rad,
                        -DART_GUIDANCE_ROLL_RATE_LIMIT,
                         DART_GUIDANCE_ROLL_RATE_LIMIT);

    const float age_s = (float)frame_age_ms * 0.001f
                      + DART_CAMERA_PIPELINE_DELAY_S;
    const uint32_t step_ms = now_ms - g->predict_last_tick_ms;
    const float step_s = (float)step_ms * 0.001f;
    if (!g->predict_initialized
        || frame_age_ms > DART_GUIDANCE_PREDICT_HOLD_MAX_MS
        || step_ms == 0U
        || step_ms > DART_GUIDANCE_PREDICT_MAX_STEP_MS) {
        out->q_cmd = 0.0f;
        out->r_cmd = 0.0f;
        out->los_yaw = g->predict_initialized
                     ? g->predict_yaw_los : g->yaw_filter.est;
        out->los_pitch = g->predict_initialized
                       ? g->predict_pitch_los : g->pitch_filter.est;
        out->los_yaw_rate = g->predict_yaw_rate;
        out->los_pitch_rate = g->predict_pitch_rate;
    out->t_go_s = clamp_tgo(g->last_tgo_s - age_s);
        out->authority = 0.0f;
        g->predict_initialized = false;
        return;
    }

    const float yaw_rate_next = g->predict_yaw_rate + g->yaw_lam_dd * step_s;
    const float pitch_rate_next = g->predict_pitch_rate + g->pitch_lam_dd * step_s;
    /* LOS 速率是惯性角速率；扣除当前滚转补偿坐标系中的机体转动项，得到相对 LOS 变化率。 */
    float yaw_rotation_rate, pitch_rotation_rate;
    los_rotation_rates(g->predict_yaw_los, g->predict_pitch_los, roll_rad,
                       p_rad_s, p_rad_s, q_rad_s, r_rad_s,
                       &yaw_rotation_rate, &pitch_rotation_rate);
    const float yaw_relative_rate = yaw_rate_next - yaw_rotation_rate;
    const float pitch_relative_rate = pitch_rate_next - pitch_rotation_rate;
    const float yaw_next = g->predict_yaw_los + yaw_relative_rate * step_s;
    const float pitch_next = g->predict_pitch_los + pitch_relative_rate * step_s;
    const float uncertainty = prediction_uncertainty(age_s);
    if (!isfinite(yaw_next) || !isfinite(pitch_next)
        || !isfinite(yaw_rate_next) || !isfinite(pitch_rate_next)
        || fabsf(yaw_next) > 0.75f || fabsf(pitch_next) > 0.75f
        || fabsf(yaw_rate_next) > 3.0f || fabsf(pitch_rate_next) > 3.0f
        || uncertainty >= DART_GUIDANCE_PREDICT_UNCERTAINTY_LIMIT_RAD) {
        out->q_cmd = 0.0f;
        out->r_cmd = 0.0f;
        out->los_yaw = g->predict_yaw_los;
        out->los_pitch = g->predict_pitch_los;
        out->los_yaw_rate = g->predict_yaw_rate;
        out->los_pitch_rate = g->predict_pitch_rate;
        out->t_go_s = clamp_tgo(g->last_tgo_s - age_s);
        out->authority = 0.0f;
        g->predict_initialized = false;
        return;
    }

    g->predict_yaw_los = yaw_next;
    g->predict_pitch_los = pitch_next;
    g->predict_yaw_rate = yaw_rate_next;
    g->predict_pitch_rate = pitch_rate_next;
    g->predict_last_tick_ms = now_ms;

    /* 正常视觉帧间隔 (<= DART_VISION_FRESH_MS) 内保持满权限，消除锯齿掉幅；
     * 超出新鲜窗口后再按剩余时间窗和误差裕量平滑衰减。 */
    float prediction_fade = 1.0f;
    if (frame_age_ms > DART_VISION_FRESH_MS) {
        const float stale_s = (float)(frame_age_ms - DART_VISION_FRESH_MS) * 0.001f;
        const float time_span = (float)(DART_GUIDANCE_PREDICT_HOLD_MAX_MS
                                      - DART_VISION_FRESH_MS) * 0.001f;
        const float fresh_age_s = DART_CAMERA_PIPELINE_DELAY_S
                                + (float)DART_VISION_FRESH_MS * 0.001f;
        const float uncertainty_span = DART_GUIDANCE_PREDICT_UNCERTAINTY_LIMIT_RAD
                                     - prediction_uncertainty(fresh_age_s);
        const float time_fade = time_span > 0.0f
            ? clampf(1.0f - stale_s / time_span, 0.0f, 1.0f) : 0.0f;
        const float uncertainty_fade = uncertainty_span > 0.0f
            ? clampf((DART_GUIDANCE_PREDICT_UNCERTAINTY_LIMIT_RAD - uncertainty)
                     / uncertainty_span, 0.0f, 1.0f) : 0.0f;
        prediction_fade = time_fade * uncertainty_fade;
    }

    const float confidence_scale = clampf(
        ((float)g->last_confidence - 35.0f) / 45.0f,
        DART_GUIDANCE_CONF_SCALE_MIN, 1.0f);
    const float tgo = clamp_tgo(g->last_tgo_s - age_s);
    const float cap_w = capture_weight(tgo);
    const float total_delay = DART_SERVO_DELAY_S;
    const float g_los_bias = DART_GUIDANCE_GRAVITY_COMP_GAIN * 9.80665f / fmaxf(g->last_speed_mps, 5.0f);
    const float yaw_capture = DART_GUIDANCE_K_CAPTURE * cap_w
        * (g->predict_yaw_los + yaw_relative_rate * total_delay);
    const float pitch_capture = DART_GUIDANCE_K_CAPTURE * DART_GUIDANCE_K_CAPTURE_PITCH_SCALE * cap_w
        * (g->predict_pitch_los + pitch_relative_rate * total_delay);
    const float yaw_pn = DART_GUIDANCE_NAV_RATIO * g->predict_yaw_rate;
    const float pitch_pn = DART_GUIDANCE_NAV_RATIO * (g->predict_pitch_rate - g_los_bias);

    float yaw_feed;
    float pitch_feed;
#if DART_GUIDANCE_MODE_ISMCG
    g->yaw_los_integral = clampf(g->yaw_los_integral
        + g->predict_yaw_rate * step_s,
        -DART_GUIDANCE_ISMCG_INT_LIMIT, DART_GUIDANCE_ISMCG_INT_LIMIT);
    g->pitch_los_integral = clampf(g->pitch_los_integral
        + g->predict_pitch_rate * step_s,
        -DART_GUIDANCE_ISMCG_INT_LIMIT, DART_GUIDANCE_ISMCG_INT_LIMIT);
    const float yaw_s = g->predict_yaw_rate
                      + DART_GUIDANCE_ISMCG_K_I * g->yaw_los_integral;
    const float pitch_s = g->predict_pitch_rate
                        + DART_GUIDANCE_ISMCG_K_I * g->pitch_los_integral;
    g->yaw_rho += (DART_GUIDANCE_ISMCG_GAMMA_RHO * fabsf(yaw_s)
                   - DART_GUIDANCE_ISMCG_DECAY * g->yaw_rho) * step_s;
    g->pitch_rho += (DART_GUIDANCE_ISMCG_GAMMA_RHO * fabsf(pitch_s)
                     - DART_GUIDANCE_ISMCG_DECAY * g->pitch_rho) * step_s;
    g->yaw_rho = clampf(g->yaw_rho, DART_GUIDANCE_ISMCG_RHO_MIN,
                                    DART_GUIDANCE_ISMCG_RHO_MAX);
    g->pitch_rho = clampf(g->pitch_rho, DART_GUIDANCE_ISMCG_RHO_MIN,
                                      DART_GUIDANCE_ISMCG_RHO_MAX);
    yaw_feed = g->yaw_rho * clampf(yaw_s / DART_GUIDANCE_ISMCG_EPS,
                                   -1.0f, 1.0f);
    pitch_feed = g->pitch_rho * clampf(pitch_s / DART_GUIDANCE_ISMCG_EPS,
                                      -1.0f, 1.0f);
#else
    yaw_feed = DART_GUIDANCE_K_ACCEL_FEED * g->yaw_lam_dd;
    pitch_feed = DART_GUIDANCE_K_ACCEL_FEED * g->pitch_lam_dd;
#endif

    float yaw_velocity_feedback = 0.0f;
    float pitch_velocity_feedback = 0.0f;
#if DART_GUIDANCE_VELOCITY_FEEDBACK_ENABLE
    if (track_valid && isfinite(track_yaw_rad) && isfinite(track_pitch_rad)) {
        const float yaw_track = clampf(wrap_pi(track_yaw_rad),
                                       -DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD,
                                        DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD);
        const float pitch_track = clampf(wrap_pi(track_pitch_rad),
                                         -DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD,
                                          DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD);
        yaw_velocity_feedback = -DART_GUIDANCE_VELOCITY_YAW_GAIN * yaw_track;
        pitch_velocity_feedback = -DART_GUIDANCE_VELOCITY_PITCH_GAIN * pitch_track;
    }
#else
    (void)track_yaw_rad;
    (void)track_pitch_rad;
    (void)track_valid;
#endif

    out->r_cmd = DART_GUIDANCE_YAW_SIGN * confidence_scale * prediction_fade
        * (yaw_capture + yaw_pn + yaw_feed + yaw_velocity_feedback);
    /* 基础俯仰偏置独立于置信度缩放，与新帧拍一致；仅在预测衰减期随 prediction_fade 衰减。 */
    out->q_cmd = DART_GUIDANCE_PITCH_SIGN * prediction_fade
        * (confidence_scale * (pitch_capture + pitch_pn + pitch_feed
                               + pitch_velocity_feedback)
           + DART_GUIDANCE_PITCH_BIAS_RATE);
    out->q_cmd = clampf(out->q_cmd, -DART_GUIDANCE_RATE_LIMIT,
                                      DART_GUIDANCE_RATE_LIMIT);
    out->r_cmd = clampf(out->r_cmd, -DART_GUIDANCE_RATE_LIMIT,
                                      DART_GUIDANCE_RATE_LIMIT);
    out->los_yaw = g->predict_yaw_los;
    out->los_pitch = g->predict_pitch_los;
    out->los_yaw_rate = g->predict_yaw_rate;
    out->los_pitch_rate = g->predict_pitch_rate;
    out->t_go_s = tgo;
    out->total_delay_s = total_delay;
    out->authority = confidence_scale * prediction_fade;
}

void guidance_failsafe(float roll_rad, guidance_output_t *out)
{
    memset(out, 0, sizeof(*out));
    out->p_cmd = clampf(-0.8f * roll_rad, -1.0f, 1.0f);
    out->t_go_s = 1.0f;
}
