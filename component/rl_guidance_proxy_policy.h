#ifndef RL_GUIDANCE_PROXY_POLICY_H
#define RL_GUIDANCE_PROXY_POLICY_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 与训练候选完全一致的 16 → 128 → 128 → 2 代理策略。
 * 固件内权重按输出通道对称量化成 int8；偏置和缩放系数保留 float。
 * 输入特征顺序只能从 rl_guidance_proxy_adapter.c 一处填充。 */
#define RL_PROXY_IN_DIM  16U
#define RL_PROXY_HIDDEN  128U
#define RL_PROXY_OUT_DIM 2U

/* 返回经输出 tanh 压缩后的俯仰/偏航角速率残差；不在此处叠加速度环限幅
 * 或 DART_RL_RESIDUAL_SCALE。输入/输出非有限数时返回 false。 */
bool rl_proxy_policy_infer(const float feat[RL_PROXY_IN_DIM],
                           float *delta_q_cmd,
                           float *delta_r_cmd);

/* 与上面相同，但返回 tanh 前的原始网络输出，便于数值对照和回归测试。 */
bool rl_proxy_policy_infer_raw(const float feat[RL_PROXY_IN_DIM],
                               float raw_out[RL_PROXY_OUT_DIM]);

#ifdef __cplusplus
}
#endif

#endif
