#include "rl_guidance_proxy_adapter.h"
#include "rl_guidance_proxy_policy.h"
#include "dart_config.h"

#include <math.h>
#include <stddef.h>

static float wrap_pi(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static float clampf(float value, float lo, float hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

void rl_guidance_proxy_reset(rl_guidance_proxy_state_t *state)
{
    if (state == NULL) return;
    state->track_initialized = false;
    state->alpha_initialized = false;
    state->launch_yaw_rad = 0.0f;
    state->x_m = 0.0f;
    state->gamma_rad = 0.0f;
    state->chi_rad = 0.0f;
    state->v_est_mps = 0.0f;
    state->velocity_x_mps = 0.0f;
    state->velocity_y_mps = 0.0f;
    state->velocity_z_mps = 0.0f;
    state->flight_time_s = 0.0f;
    state->alpha_prev_y_rad = 0.0f;
    state->alpha_prev_z_rad = 0.0f;
    state->alpha_rate_y_rad_s = 0.0f;
    state->alpha_rate_z_rad_s = 0.0f;
}

void rl_guidance_proxy_invalidate_observation(rl_guidance_proxy_state_t *state)
{
    if (state == NULL) return;
    state->alpha_initialized = false;
    state->alpha_prev_y_rad = 0.0f;
    state->alpha_prev_z_rad = 0.0f;
    state->alpha_rate_y_rad_s = 0.0f;
    state->alpha_rate_z_rad_s = 0.0f;
}

bool rl_guidance_proxy_track(rl_guidance_proxy_state_t *state,
                             float velocity_yaw_world_rad,
                             float velocity_pitch_world_rad,
                             float v_est_mps,
                             float flight_time_s,
                             float dt_s)
{
    if (state == NULL || dt_s <= 0.0f || v_est_mps < 0.0f
        || flight_time_s < 0.0f
        || !isfinite(velocity_yaw_world_rad)
        || !isfinite(velocity_pitch_world_rad)
        || !isfinite(v_est_mps) || !isfinite(flight_time_s)
        || !isfinite(dt_s)) {
        return false;
    }

    if (!state->track_initialized) {
        /* 估计器用发射时刻的机体系方向初始化偏航角，世界偏航角可带任意
         * 安装零偏；训练坐标从发射站指向目标，因此先减去该基准角。 */
        state->launch_yaw_rad = velocity_yaw_world_rad;
        state->x_m = 0.0f;
        state->track_initialized = true;
    }

    const float relative_yaw = wrap_pi(velocity_yaw_world_rad
                                     - state->launch_yaw_rad);
    const float horizontal_speed = v_est_mps * cosf(velocity_pitch_world_rad);
    const float v_z = v_est_mps * sinf(velocity_pitch_world_rad);
    const float v_x = horizontal_speed * cosf(relative_yaw);
    const float v_y = horizontal_speed * sinf(relative_yaw);
    const float positive_x = clampf(v_x, 0.1f, 1.0e9f);

    state->v_est_mps = v_est_mps;
    state->flight_time_s = flight_time_s;
    /* 与代理训练中的 gamma=atan2(vz,vx)、chi=atan2(vy,vx) 对齐；
     * 大角度横向飞行时，二者不是简单的弹道估计器俯仰/偏航角。 */
    state->gamma_rad = atan2f(v_z, positive_x);
    state->chi_rad = atan2f(v_y, positive_x);
    state->velocity_x_mps = v_x;
    state->velocity_y_mps = v_y;
    state->velocity_z_mps = v_z;
    state->x_m += v_x * dt_s;
    return isfinite(state->gamma_rad) && isfinite(state->chi_rad)
        && isfinite(state->x_m);
}

bool rl_guidance_proxy_command(rl_guidance_proxy_state_t *state,
                               float world_heading_rad,
                               float world_pitch_rad,
                               float los_yaw_rad,
                               float los_pitch_rad,
                               float q_measured_rad_s,
                               float r_measured_rad_s,
                               float *q_cmd_rad_s,
                               float *r_cmd_rad_s)
{
    if (state == NULL || q_cmd_rad_s == NULL || r_cmd_rad_s == NULL) {
        return false;
    }
    if (!state->track_initialized
        || !isfinite(world_heading_rad) || !isfinite(world_pitch_rad)
        || !isfinite(los_yaw_rad) || !isfinite(los_pitch_rad)
        || !isfinite(q_measured_rad_s) || !isfinite(r_measured_rad_s)
        || !isfinite(state->v_est_mps) || !isfinite(state->gamma_rad)
        || !isfinite(state->chi_rad) || !isfinite(state->x_m)) {
        rl_guidance_proxy_invalidate_observation(state);
        return false;
    }

    /* 世界偏航角以发射前航向为零；AHRS 低头为正，训练 LOS 仰角向上为正。 */
    const float alpha_y = wrap_pi(world_heading_rad + los_yaw_rad);
    const float alpha_z = -(world_pitch_rad + los_pitch_rad);
    if (!isfinite(alpha_y) || !isfinite(alpha_z)) {
        rl_guidance_proxy_invalidate_observation(state);
        return false;
    }

    const float lpf_k = 1.0f - expf(-DART_CONTROL_DT
                                    / DART_RL_PROXY_LOS_RATE_LPF_S);
    if (!state->alpha_initialized) {
        state->alpha_prev_y_rad = alpha_y;
        state->alpha_prev_z_rad = alpha_z;
        state->alpha_rate_y_rad_s = 0.0f;
        state->alpha_rate_z_rad_s = 0.0f;
        state->alpha_initialized = true;
    } else {
        const float raw_y = wrap_pi(alpha_y - state->alpha_prev_y_rad)
                         / DART_CONTROL_DT;
        const float raw_z = (alpha_z - state->alpha_prev_z_rad)
                         / DART_CONTROL_DT;
        state->alpha_rate_y_rad_s =
            state->alpha_rate_y_rad_s + lpf_k * (raw_y
                                                - state->alpha_rate_y_rad_s);
        state->alpha_rate_z_rad_s =
            state->alpha_rate_z_rad_s + lpf_k * (raw_z
                                                - state->alpha_rate_z_rad_s);
        state->alpha_prev_y_rad = alpha_y;
        state->alpha_prev_z_rad = alpha_z;
    }

    const float x = state->x_m;
    const float range = DART_RL_PROXY_RANGE_M;
    const float gate = x >= DART_RL_PROXY_CAPTURE_RANGE_M ? 1.0f : 0.0f;

    float feat[RL_PROXY_IN_DIM];
    feat[0] = clampf(state->flight_time_s / DART_RL_PROXY_MAX_TIME_S,
                     -2.0f, 2.0f);
    feat[1] = x / range;
    feat[2] = fmaxf(range - x, 0.0f) / range;
    feat[3] = state->v_est_mps / DART_RL_PROXY_V_LAUNCH_MPS;
    feat[4] = state->velocity_x_mps / DART_RL_PROXY_V_LAUNCH_MPS;
    feat[5] = state->velocity_y_mps / 5.0f;
    feat[6] = state->velocity_z_mps / 10.0f;
    feat[7] = state->gamma_rad;
    feat[8] = state->chi_rad;
    feat[9] = alpha_y / 0.06f;
    feat[10] = alpha_z / 0.10f;
    feat[11] = state->alpha_rate_y_rad_s / 0.15f;
    feat[12] = state->alpha_rate_z_rad_s / 0.40f;
    feat[13] = q_measured_rad_s / DART_RL_PROXY_RATE_LIMIT_RAD_S;
    feat[14] = r_measured_rad_s / DART_RL_PROXY_RATE_LIMIT_RAD_S;
    feat[15] = gate;

    /* 与候选训练时相同的纯追踪基线。AHRS 俯仰和 q 均为低头为正，
     * 而训练中的 LOS 仰角 gamma 向上为正，因此这里用负号。 */
    const float e_y = wrap_pi(alpha_y - state->chi_rad);
    const float e_z = alpha_z - state->gamma_rad;
    const float base_r = gate * (DART_RL_PROXY_KP_Y * e_y
                               - DART_RL_PROXY_KD_Y * r_measured_rad_s);
    const float base_q = gate * (-DART_RL_PROXY_KP_Z * e_z
                               - DART_RL_PROXY_KD_Z * q_measured_rad_s
                               - DART_RL_PROXY_BIAS_Q);

    float residual_q = 0.0f;
    float residual_r = 0.0f;
    if (!rl_proxy_policy_infer(feat, &residual_q, &residual_r)) {
        rl_guidance_proxy_invalidate_observation(state);
        return false;
    }
    const float q_total = base_q + DART_RL_RESIDUAL_SCALE * residual_q;
    const float r_total = base_r + DART_RL_RESIDUAL_SCALE * residual_r;
    if (!isfinite(q_total) || !isfinite(r_total)) {
        rl_guidance_proxy_invalidate_observation(state);
        return false;
    }

    *q_cmd_rad_s = clampf(q_total,
                          -DART_RL_PROXY_RATE_LIMIT_RAD_S,
                          DART_RL_PROXY_RATE_LIMIT_RAD_S);
    *r_cmd_rad_s = clampf(r_total,
                          -DART_RL_PROXY_RATE_LIMIT_RAD_S,
                          DART_RL_PROXY_RATE_LIMIT_RAD_S);
    return true;
}
