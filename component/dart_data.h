/**
 * @file    dart_data.h
 * @brief   飞行数据结构 — 全机统一的姿态/状态信息
 *
 *          通过 dart_data_t 提供:
 *            - 原始 AHRS 姿态（滚转/俯仰/偏航、机体角速度）
 *            - 发射时刻姿态基准 (roll_ref/pitch_ref/yaw_ref)
 *            - 相对姿态 (flight_roll/flight_pitch/flight_yaw)
 *            - 飞行时间、阶段、速度估计等运行状态
 *
 *          写入: dart_control.c 在 200Hz 控制循环中更新
 *          读取: 任何模块通过 dart_data_get() 获取只读指针
 *
 *          ╔══════════════════════════════════════════════════════╗
 *          ║  IMU 轴交换说明                                     ║
 *          ║  ICM-45686 芯片转了 90° 安装:                       ║
 *          ║    芯片滚转轴 → 机体俯仰轴                           ║
 *          ║    芯片俯仰轴 → 机体滚转轴                           ║
 *          ║  本结构体中所有滚转/俯仰量均为交换后的机体坐标系       ║
 *          ║  外部消费者无需关心安装方向                          ║
 *          ╚══════════════════════════════════════════════════════╝
 */

#ifndef DART_DATA_H__
#define DART_DATA_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "flight_state.h"

/* ─── 统一飞行数据结构 ─── */
typedef struct {
    /* ── 原始 AHRS 姿态 (机体坐标系, rad, 已做轴交换) ── */
    float roll;                  /* 机体滚转角 */
    float pitch;                 /* 机体俯仰角 */
    float yaw;                   /* 机体偏航角（无磁力计，仅为积分值） */

    /* ── 发射时刻姿态基准 (rad, 在待发射阶段刷新，进入 LAUNCH 后立即冻结) ── */
    float roll_ref;              /* 发射基准滚转角 */
    float pitch_ref;             /* 发射基准俯仰角 */
    float yaw_ref;               /* 发射基准偏航角 */

    /* ── 相对姿态 = 当前 − 基准（rad，偏航角已进行角度包裹）── */
    float flight_roll;           /* 滚转角与发射基准滚转角之差 */
    float flight_pitch;          /* 俯仰角与发射基准俯仰角之差 */
    float flight_yaw;            /* 偏航角与发射基准偏航角之差（已包裹） */

    /* ── 机体角速度（rad/s，陀螺仪直接输出）── */
    float p;                     /* 滚转角速度 */
    float q;                     /* 俯仰角速度 */
    float r;                     /* 偏航角速度 */

    /* 角加速度，使用角速度差分并经过低通滤波，单位 rad/s²。 */
    float p_accel;
    float q_accel;
    float r_accel;

    /* 视觉制导量（LOS：视线），角度单位 rad，角速度单位 rad/s */
    float los_yaw;               /* 补偿后的 LOS 偏航角 */
    float los_pitch;             /* 补偿后的 LOS 俯仰角 */
    float los_yaw_rate;          /* 补偿后的 LOS 偏航角速度 */
    float los_pitch_rate;        /* 补偿后的 LOS 俯仰角速度 */
    float vision_fps;            /* 视觉帧率（Hz） */
    uint8_t vision_state;        /* 位0有快照、位1本周期新帧、位2帧有效、位3曾获得有效目标 */
    int16_t vision_cx;           /* 视觉原始像素坐标 x */
    int16_t vision_cy;           /* 视觉原始像素坐标 y */
    int16_t vision_vx_px_s;      /* 视觉像素速度 x */
    int16_t vision_vy_px_s;      /* 视觉像素速度 y */
    uint16_t vision_radius_px;   /* 目标半径（像素） */
    uint16_t vision_area_px;     /* 目标面积（像素） */
    uint16_t vision_distance_dm; /* 视觉距离字段（分米），0 表示不可用 */
    uint16_t vision_capture_time_ms; /* 视觉端采集时间低 16 位 */
    uint8_t vision_frame_id;     /* 视觉端帧号 */
    uint8_t vision_confidence;   /* 视觉置信度 0~100 */
    uint8_t vision_flags;        /* 视觉帧原始标志 */
    uint16_t vision_age_ms;      /* 当前快照年龄，饱和到 65535 */

    /* ── 加速度 (m/s²) ── */
    float ax;                    /* 机体 X 轴加速度 */
    float ay;                    /* 机体 Y 轴加速度 */
    float az;                    /* 机体 Z 轴加速度 */
    float accel_mag;             /* 加速度模长, 用于发射/撞击检测 */

    /* ── 基准有效标志 ── */
    bool  ref_valid;             /* true：发射基准已捕获，flight_* 有效 */

    /* ── IMU 故障统计 ── */
    uint32_t imu_fail_total;       /* 累计 IMU SPI 读取失败次数 */
    uint32_t imu_fail_consecutive; /* 当前连续 IMU 读取失败次数 */

    /* ── 飞行状态快照 ── */
    flight_phase_t phase;        /* 当前飞行阶段 */
    flight_phase_t prev_phase;   /* 上一阶段 (用于检测阶段边沿) */
    bool  impact_detected;       /* true = 因撞靶进入 END; false = 超时或尚未结束 */
    float flight_time_s;         /* 从发射起的累计时间 (s) */

    /* ── 估计量 ── */
    float V_est;                 /* 估计空速 (m/s) */

    /* ── 制导时间量 ──
     * tgo_s 用于制导反比增益、可选捕获项衰减和遥测。
     * TA 与 DF 分开记录：TA 是首次生成制导指令时的 t_go；DF 是首次收到的
     * 非零 distance_dm。当前 OpenMV 在距离不可用时发送 0，因此 DF 只记录
     * 首个可用的非零距离字段。 */
    float tgo_s;                 /* 当前 t_go 估计 (s) */
    float tgo_acquire_s;         /* 首次跑出制导指令瞬间的 t_go (s); <0 = 尚未捕获 */
    uint16_t dist_first_dm;      /* 首个非零 distance_dm (dm)，可能是占位值 */
    uint8_t conf_max;            /* 本次飞行观测到的视觉置信度峰值 (0~100)。
                                  * 用来定 CONF_STRONG / CONF_REACQUIRE ——
                                  * 若峰值低于它们, 依赖它们的逻辑会静默失效 */

    /* 基于 IMU 估计的速度方向，以及速度方向相对机头的偏角。 */
    float velocity_yaw_rad;
    float velocity_pitch_rad;
    float track_yaw_rad;
    float track_pitch_rad;
    float track_yaw_rate_rad_s;
    float track_pitch_rate_rad_s;
    bool ballistic_valid;

    float p_cmd;                 /* 本周期送入角速度内环的滚转指令，单位 rad/s */
    float q_cmd;                 /* 本周期送入角速度内环的俯仰指令，单位 rad/s */
    float r_cmd;                 /* 本周期送入角速度内环的偏航指令，单位 rad/s */
    float p_cmd_base;            /* 进入 RL 残差/代理替换前的滚转基线指令 */
    float q_cmd_base;            /* 进入 RL 残差/代理替换前的俯仰基线指令 */
    float r_cmd_base;            /* 进入 RL 残差/代理替换前的偏航基线指令 */
    uint8_t control_flags;       /* 位0分配饱和，位1代理策略接管，位2旧 RL 残差启用 */

    /* 采集诊断：原码使用芯片坐标系，其余姿态/加速度仍使用机体坐标系。 */
    int16_t raw_sensor[7];
    uint32_t sample_timestamp_ms;
    uint32_t sample_sequence;
    uint32_t imu_read_failures;
    uint32_t control_overruns;
    uint16_t sample_flags; /* 位 0：加速度接近量程；位 1：陀螺接近量程 */

} dart_data_t;

/**
 * @brief 获取全局飞行数据只读指针
 * @return 指向 dart_data_t 的常量指针
 */
const dart_data_t *dart_data_get(void);

#ifdef __cplusplus
}
#endif

#endif /* DART_DATA_H__ */
