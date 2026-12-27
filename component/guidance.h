#ifndef GUIDANCE_H
#define GUIDANCE_H

#include <stdbool.h>
#include <stdint.h>
#include "ab_filter.h"
#include "vision_protocol.h"

typedef struct {
    float p_cmd;
    float q_cmd;
    float r_cmd;
    float los_yaw;
    float los_pitch;
    float los_yaw_rate;
    float los_pitch_rate;
    float t_go_s;
    float total_delay_s;
    float authority;
} guidance_output_t;

typedef struct {
    /* 滤波状态只保存滚转补偿后的相对视线角及其时间导数。 */
    ab_filter_t yaw_filter;
    ab_filter_t pitch_filter;
    float yaw_los_rate;          /* 经陀螺补偿后独立低通的惯性视线角速度 */
    float pitch_los_rate;
    float radius_est;
    float radius_rate;
    float last_radius;
    float held_q_cmd;
    float held_r_cmd;
    float last_tgo_s;
    uint8_t last_confidence;
    bool initialized;
    bool target_initialized;
    float predict_yaw_los;       /* 丢帧期间外推的机体相对 LOS 角 */
    float predict_pitch_los;
    float predict_yaw_rate;      /* 惯性 LOS 角速度预测值 */
    float predict_pitch_rate;
    uint32_t predict_last_tick_ms; /* 上次推进预测状态的 STM32 本地时刻 */
    bool predict_initialized;

    /* APN λ̈ 估计: 与 λ̇ 同源, 由融合后 λ̇ 帧间差分再低通得到 */
    float yaw_lam_d_prev;   /* 上一帧 λ̇, 用于差分 */
    float pitch_lam_d_prev;
    float yaw_lam_dd;       /* λ̈ 低通值 (rad/s²) */
    float pitch_lam_dd;

    /* ISMCG 滑模状态 (仅 DART_GUIDANCE_MODE_ISMCG = 1 时使用) */
    float yaw_los_integral;    /* ∫λ̇ dt, 滑模面积分项 */
    float pitch_los_integral;
    float yaw_rho;             /* 自适应机动上界估计 (rad/s) */
    float pitch_rho;

    /* 200Hz 陀螺延迟环形缓冲，用于视觉像素速度与陀螺时间对齐 */
    float gyro_ring_p[20];
    float gyro_ring_q[20];
    float gyro_ring_r[20];
    uint8_t gyro_ring_head;
    uint8_t gyro_ring_count;
    float last_speed_mps;
} guidance_t;

void guidance_init(guidance_t *g);
void guidance_reset_target(guidance_t *g);
void guidance_record_gyro(guidance_t *g, float p_rad_s, float q_rad_s, float r_rad_s);

/* 计算两轴反比倍率；调用方负责判断当前阶段是否启用调度。 */
void guidance_get_tgo_gains(float tgo_s, float *pitch_gain, float *yaw_gain);

/* 在 GUIDE/COAST 每周期对基础指令分别施加两轴增益；保持历史中不保存放大后的指令。 */
void guidance_apply_tgo_gain(float tgo_s, float *q_cmd, float *r_cmd);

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
                     guidance_output_t *out);

void guidance_hold(const guidance_t *g,
                   float roll_rad,
                   uint32_t frame_age_ms,
                   guidance_output_t *out);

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
                           guidance_output_t *out);

void guidance_failsafe(float roll_rad, guidance_output_t *out);

#endif
