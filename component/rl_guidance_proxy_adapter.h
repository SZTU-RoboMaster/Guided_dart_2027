#ifndef RL_GUIDANCE_PROXY_ADAPTER_H
#define RL_GUIDANCE_PROXY_ADAPTER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 新代理策略的在线状态。
 * 训练策略依赖从发射点起累积的射程、速度方向，以及对绝对视线角的
 * 一阶角速率估计；这些量不在原控制器的状态中，因此必须逐周期维护。
 * 实机上的视线角来自制导估计器的滤波/短时预测值，而非训练时合成的
 * 带噪原始观测，因此仍需用实测日志复核观测分布。 */
typedef struct
{
    bool track_initialized;
    bool alpha_initialized;
    float launch_yaw_rad;
    float x_m;
    float gamma_rad;
    float chi_rad;
    float v_est_mps;
    float velocity_x_mps;
    float velocity_y_mps;
    float velocity_z_mps;
    float flight_time_s;
    float alpha_prev_y_rad;
    float alpha_prev_z_rad;
    float alpha_rate_y_rad_s;
    float alpha_rate_z_rad_s;
} rl_guidance_proxy_state_t;

/* 起飞前/重新发射前清空全部状态。 */
void rl_guidance_proxy_reset(rl_guidance_proxy_state_t *state);

/* 航迹推算：首次有效调用把世界速度偏航角作为本次飞行的发射基准。
 * velocity_yaw_world_rad / velocity_pitch_world_rad 来自弹道估计器，
 * 俯仰角向下为正（函数内部取负号转为训练口径向上为正）；
 * v_est_mps 为当前速度估计。 */
bool rl_guidance_proxy_track(rl_guidance_proxy_state_t *state,
                             float velocity_yaw_world_rad,
                             float velocity_pitch_world_rad,
                             float v_est_mps,
                             float flight_time_s,
                             float dt_s);

/* 丢弃当前视线角滤波历史。失锁或离开 GUIDE/COAST 后调用，重新捕获时
 * 不把旧目标的角度跳变误当成角速率。 */
void rl_guidance_proxy_invalidate_observation(rl_guidance_proxy_state_t *state);

/* 使用与训练一致的 16 维观测计算调优纯追踪基线及 PPO 角速率残差。
 * world_heading_rad 用发射前航向为零的机体偏航角；world_pitch_rad 为
 * AHRS 的绝对俯仰角（抬头为正）；q_measured_rad_s 与输出 q_cmd_rad_s
 * 均为抬头为正，los_pitch_rad 为目标偏下为正。LOS 角为 guidance.c
 * 输出的相对角。
 * 返回 true 时 q_cmd/r_cmd 为已乘残差比例并限幅后的总指令；返回 false
 *（例如输入无效或航迹未建立）时调用者应回退到原制导链路。 */
bool rl_guidance_proxy_command(rl_guidance_proxy_state_t *state,
                               float world_heading_rad,
                               float world_pitch_rad,
                               float los_yaw_rad,
                               float los_pitch_rad,
                               float q_measured_rad_s,
                               float r_measured_rad_s,
                               float *q_cmd_rad_s,
                               float *r_cmd_rad_s);

#ifdef __cplusplus
}
#endif

#endif
