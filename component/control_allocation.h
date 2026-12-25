/**
 * @file    control_allocation.h
 * @brief   舵面控制分配器 — 解耦制导需求与舵面执行
 *
 *          问题: X 翼面构型, 4 个舵面 → 3 轴力矩
 *               M = B × δ    (3 = 3×4 × 4)
 *
 *          4 个舵面产生 3 轴力矩。先计算正则化加权伪逆解，
 *          再对每个舵面分别施加位置和速率限幅。
 *
 *          求解 (加权伪逆):
 *            B̃ = sqrt(Wm) · B_q
 *            δ = B̃^T · (B̃ B̃^T + λI)^(-1) · sqrt(Wm) · M_cmd
 *          位置和速率限幅在伪逆求解之后执行；当前没有饱和后重分配。
 *          Wu 结构字段目前未参与伪逆计算。
 *
 *          B 矩阵（V4.0 共面 45° X 型尾舵，采用角加速度效能口径）:
 *
 *                 滚转    俯仰    偏航
 *            舵面1: +0.54   +0.6   +0.6    (V4.0 共面 X 型尾舵 1)
 *            舵面2: +0.54   -0.6   +0.6    (V4.0 共面 X 型尾舵 2)
 *            舵面3: +0.54   +0.6   -0.6    (V4.0 共面 X 型尾舵 3)
 *            舵面4: +0.54   -0.6   -0.6    (V4.0 共面 X 型尾舵 4)
 *
 *          关键特性:
 *            - 动压缩放: B_q = B × (½ρV² / q_nominal)
 *            - 死区逆补偿: 对小舵偏进行配置的偏移补偿
 *            - 固定控制轴误差权重，由 DART_CA_*_WEIGHT 配置
 *            - 伪逆解算后执行舵面位置与速率限幅
 */

#ifndef CONTROL_ALLOCATION_H__
#define CONTROL_ALLOCATION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ─── 舵机数量 ─── */
#define CA_NUM_SERVOS   4
#define CA_NUM_AXES     3    /* 滚转、俯仰、偏航 */

/* ─── 控制分配器 ─── */
typedef struct {
    /* B 矩阵 (3×4)：[滚转、俯仰、偏航] × [舵机 1 至 4] */
    float B[CA_NUM_AXES][CA_NUM_SERVOS];

    /* 标称动压: q_nominal = ½ρV² @ V=15m/s ≈ 137.8 Pa */
    float q_nominal;

    /* 舵面代价参数；当前伪逆计算未使用此字段 */
    float Wu[CA_NUM_SERVOS];

    /* 正则化系数 λ */
    float lambda_reg;

    /* 约束 */
    float delta_min;        /* 归一化下限 (推荐 -1.0) */
    float delta_max;        /* 归一化上限 (推荐 +1.0) */
    float rate_limit;       /* 最大变化率 (/s) */

    /* 死区补偿 */
    float deadband;         /* 死区宽度 (归一化), 推荐 0.015 */
    float deadband_boost;   /* 逆补偿附加量, 推荐 0.01 */

    /* 上一步舵面位置 */
    float delta_last[CA_NUM_SERVOS];

    /* 采样周期 */
    float dt;

    bool  initialized;
} control_allocator_t;

/* ─── 接口 ─── */

/**
 * @brief 初始化控制分配器
 */
void ca_init(control_allocator_t *ca, float dt);

/**
 * @brief 设置 B 矩阵 (用于后期转台标定后更新)
 */
void ca_set_B_matrix(control_allocator_t *ca,
                     const float B[CA_NUM_AXES][CA_NUM_SERVOS]);

/**
 * @brief 设置舵机死区参数
 */
void ca_set_deadband(control_allocator_t *ca,
                     float deadband, float deadband_boost);

/**
 * @brief 核心分配函数
 *
 * @param ca          分配器实例
 * @param Mx_cmd, My_cmd, Mz_cmd  期望力矩 (归一化, ±1.0)
 * @param V_est       估计速度 (m/s), 用于动压缩放
 * @param delta_out   舵面归一化偏角输出 [-1, +1] × 4
 * @param saturated   输出是否经过饱和限制
 *
 * @note  delta_out 已经过死区逆补偿、位置限幅和速率限幅；限幅后不重分配
 */
void ca_allocate(control_allocator_t *ca,
                 float Mx_cmd, float My_cmd, float Mz_cmd,
                 float V_est,
                 float delta_out[CA_NUM_SERVOS],
                 bool *saturated);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_ALLOCATION_H__ */
