#ifndef RL_GUIDANCE_POLICY_H
#define RL_GUIDANCE_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * V4.0 Guided Dart Residual RL Guidance Policy for STM32G431CBU6 (Cortex-M4F).
 * Architecture: 16 -> 64 (tanh) -> 64 (tanh) -> 3 (clamp [-1, 1])
 * Parameters:   5443 floats (21.26 KB Flash, <1 KB stack RAM, 0 heap)
 *
 * Plug directly into component/dart_control.c right after guidance_apply_tgo_gain():
 *   rl_guidance_obs_t obs = { ... };
 *   float dp, dq, dr;
 *   rl_guidance_infer(&obs, flight_state.phase, &dp, &dq, &dr);
 *   p_cmd += dp; q_cmd += dq; r_cmd += dr;
 */

typedef struct {
    float flight_roll_rad;     /* data.flight_roll */
    float flight_pitch_rad;    /* data.flight_pitch */
    float p_rad_s;             /* data.p */
    float q_rad_s;             /* data.q */
    float r_rad_s;             /* data.r */
    float los_yaw_rad;         /* data.los_yaw */
    float los_pitch_rad;       /* data.los_pitch */
    float los_yaw_rate;        /* data.los_yaw_rate */
    float los_pitch_rate;      /* data.los_pitch_rate */
    bool  vision_locked;       /* (phase == PHASE_GUIDE || phase == PHASE_COAST) && target_initialized */
    uint32_t vision_age_ms;    /* target_age_ms */
    float tgo_s;               /* data.tgo_s */
    float v_est_mps;           /* data.V_est */
    float prev_p_cmd;          /* previous p_cmd */
    float prev_q_cmd;          /* previous q_cmd */
    float prev_r_cmd;          /* previous r_cmd */
} rl_guidance_obs_t;

void rl_guidance_build_features(const rl_guidance_obs_t *obs, float feat[16]);
void rl_guidance_infer_raw(const float feat[16], float out_act[3]);
void rl_guidance_infer(const rl_guidance_obs_t *obs,
                       uint8_t flight_phase,
                       float *dp_cmd,
                       float *dq_cmd,
                       float *dr_cmd);

#ifdef __cplusplus
}
#endif

#endif /* RL_GUIDANCE_POLICY_H */
