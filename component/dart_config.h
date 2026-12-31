#ifndef DART_CONFIG_H
#define DART_CONFIG_H

/* 所有首飞参数集中在此处。当前取值是较保守的初始值；飞行前须在带约束的
 * 台架上核对符号与限幅。 */

/* ── 任务剖面常量 ──
 * 本任务 (25 m 靶距 / 2 s 滞空 / 560 mm 横向机动) 的几何约束。
 * 改动靶距时必须同步重标：NEAR_TGO_S/FAR_TGO_S、两轴的 TGO 参考时间和增益上限、
 * PITCH_BIAS_RATE (其灵敏度含 t_go²)，以及 V_LAUNCH/V_TAU。 */
#define DART_TARGET_RANGE_M             24.09f  /* RM场地蓝图: 发射口(1.726,4.230)至基地(25.593,7.500) */
#define DART_TARGET_LATERAL_RANGE_M     0.56f   /* 目标横向移动范围 (±280 mm) */
#define DART_MISSION_FLIGHT_TIME_S      2.02f    /* 对齐实测 2.01~2.09 s 滞空时间 */

#define DART_CONTROL_HZ                 200.0f
#define DART_CONTROL_DT                 (1.0f / DART_CONTROL_HZ)

/* ── 控制方案切换 ──
 * 只在此处选择功能路径；各方案使用的增益和阈值仍放在下方对应参数区。
 * 修改编译期选项后需重新编译固件。 */
#define DART_SPEED_DECAY_ENABLE                 1
/* 1=按 V_launch·exp(-t/τ) 估算速度；0=始终使用 V_launch。 */

#define DART_BALLISTIC_ESTIMATOR_ENABLE         1
/* 1=运行 IMU 速度方向估计，并允许有效航迹角进入制导；0=不运行该估计器。 */

#define DART_GUIDANCE_MODE_ISMCG                0
/* 0=APN，使用视线角加速度前馈；1=ISMCG，使用自适应积分滑模机动处理项。
 * 两种模式都保留视线位置项、比例导航项和已启用的速度方向反馈项。 */

#define DART_GUIDANCE_VELOCITY_FEEDBACK_ENABLE  0
/* 1=将速度方向相对机体的偏角加入制导；0=关闭这条反馈。 */

#define DART_GUIDANCE_CAPTURE_DECAY_ENABLE      0
/* 0=视线位置捕获项全程有效；1=按 FAR_TGO 到 NEAR_TGO 线性衰减。 */

#define DART_ROLL_PHASE_LEAD_ENABLE             1
/* 1=按图像年龄回推采集滚转角；0=不做该回推。 */

#define DART_GUIDANCE_COAST_MODE                1
/* 0=保持最后一条角速度指令并按原 coast 时长衰减。
 * 1=丢帧期间预测相对视线并重算指令；预测超时或误差超限后转为横向阻尼。 */

#define DART_GUIDANCE_GYRO_SYNC_ENABLE          1
/* 1=使用200Hz陀螺环形缓冲对OpenMV融合像素速度做时间对齐，消除高角速度假LOS速率。 */
#define DART_GUIDANCE_GYRO_SYNC_DELAY_S         0.020f

#define DART_RL_RESIDUAL_ENABLE                 0
/* 1=叠加原16维PPO残差(rl_guidance_policy.c)；0=关闭。 */
#define DART_RL_RESIDUAL_SCALE                  1.0f /* 新旧残差共用；首飞保守验证可先设 0.5f */

/* ── 本次GPU训练的代理基线+PPO残差 ──
 * 1=GUIDE/COAST用调优纯追踪基线叠加8位量化PPO（rl_guidance_proxy_*）；
 * 0=回退到原APN/TGO链路（DART_RL_RESIDUAL_ENABLE仍决定是否叠加旧PPO）。
 * 新策略只在24.09 m靶距、约17.4 m/s发射速度下训练；改任务剖面须重训后再启用。 */
#define DART_RL_PROXY_ENABLE                    1
#define DART_RL_PROXY_RANGE_M                  24.09f
#define DART_RL_PROXY_V_LAUNCH_MPS             17.4f
#define DART_RL_PROXY_MAX_TIME_S               2.5f
#define DART_RL_PROXY_CAPTURE_RANGE_M          12.5f
#define DART_RL_PROXY_RATE_LIMIT_RAD_S         7.0f
#define DART_RL_PROXY_LOS_RATE_LPF_S           0.04f
#define DART_RL_PROXY_KP_Y                     5.9463596344f
#define DART_RL_PROXY_KD_Y                     0.48038896918f
#define DART_RL_PROXY_KP_Z                     5.9463596344f
#define DART_RL_PROXY_KD_Z                     0.48038896918f
#define DART_RL_PROXY_BIAS_Q                   1.19200122356f

#define DART_GUIDANCE_PREDICT_HOLD_MAX_MS       350U           /* 每帧预测最长时间 (ms)，与误差上限匹配 */
#define DART_GUIDANCE_PREDICT_MAX_STEP_MS        10U           /* 两次预测更新之间允许的最大间隔 (ms) */

/* 以下三项描述预测误差上界的增长模型，需要根据记录数据整定。
 * 0.15 rad (约 8.6°) 对应约 332 ms 触限退出，与 350 ms 最长预测时间自洽。 */
#define DART_GUIDANCE_PREDICT_RATE_UNCERTAINTY_RAD_S    0.15f
#define DART_GUIDANCE_PREDICT_ACCEL_UNCERTAINTY_RAD_S2  1.00f
#define DART_GUIDANCE_PREDICT_UNCERTAINTY_LIMIT_RAD     0.15f

/* 相机参数：当前镜头 FX / FY 统一取 290 px；更换广角镜头后填入实测标定值。 */
#define DART_CAMERA_FX_PX               290.0f
#define DART_CAMERA_FY_PX               290.0f
#define DART_CAMERA_CX_PX               160.0f
#define DART_CAMERA_CY_PX               120.0f
#define DART_CAMERA_YAW_OFFSET_RAD      0.0f
#define DART_CAMERA_PITCH_OFFSET_RAD    0.0f

/* OpenMV 串口和帧有效性参数。USART2 必须使用相同波特率。 */
#define DART_VISION_BAUD                921600U
/* 置信度门限构成迟滞: 进入 GUIDE 用 ACQUIRE (严格), 留在 GUIDE 用 HOLD (宽松),
 * 必须满足 HOLD <= ACQUIRE, 否则会在 GUIDE/COAST 间以帧率反复横跳。
 * HOLD 低于视觉端 CONF_ACCEPT 时无意义 —— 视觉端不会发送该区间之外的帧。 */
#define DART_VISION_CONF_ACQUIRE        52U
#define DART_VISION_CONF_HOLD           50U
#define DART_VISION_FRESH_MS            45U
#define DART_VISION_COAST_MS            120U
#define DART_VISION_FAILSAFE_MS         500U
/* OpenMV脚本已内置5帧窗3帧命中时间域融合，STM32端设1帧即可立即切入制导，省出约80ms延迟。 */
#define DART_VISION_LOCK_FRAMES         1U
/* 视觉帧率估计参数：使用视觉帧时间戳计算，并进行一阶低通。 */
#define DART_VISION_FPS_LPF_ALPHA       0.20f
#define DART_VISION_FPS_TIMEOUT_MS      1000U

/* 从图像采集到控制指令的延迟估计。舵机延迟通常占比最大。 */
#define DART_CAMERA_PIPELINE_DELAY_S    0.010f
#define DART_SERVO_DELAY_S              0.015f

/* LOS 角度/角速度外环。必须通过约束测试核对符号。 */
#define DART_GUIDANCE_YAW_SIGN          (1.0f) //yaw方向修正
#define DART_GUIDANCE_PITCH_SIGN        (-1.0f) //pitch方向修正

/* 制导俯仰配平偏置 (rad/s, 基础角速度指令)。独立叠加在 q_cmd 上，
 * 新视觉帧中的偏置不受捕获项 cap_w 和置信度缩放影响；进入内环前，
 * 偏置随整条 q_cmd 一起乘 t_go 反比增益。丢帧时仍按保持方案衰减。
 *
 * 用途: 抵消重复出现的系统性垂直落点偏差 (气动不对称、重力下垂等)。
 * 不能代替相机安装角标定 —— 先用 DART_CAMERA_PITCH_OFFSET_RAD 修正安装误差。
 * 正值与 LOS 俯仰误差同向 (经 DART_GUIDANCE_PITCH_SIGN 映射到机体)。
 *
 * 标定：反比增益确定后，再从零逐步整定基础偏置。
 * 固定偏置只能适配特定飞行条件；更改靶距或反比增益后须重新验证。 */
#define DART_GUIDANCE_PITCH_BIAS_RATE   0.0f

/* ── 增广比例导引 (APN) + 竖直重力抛物线补偿（V4.0 基地 24.09m 专攻自动寻优值） ── */
#define DART_GUIDANCE_NAV_RATIO              14.62f  /* 补偿 V4.0 气动滞后 T_alpha 的高前馈导航比 */
#define DART_GUIDANCE_K_ACCEL_FEED           0.23f   /* 目标机动前馈增益 (λ̈ 项) */
#define DART_GUIDANCE_K_CAPTURE              3.77f   /* 偏航弱追踪项系数 */
#define DART_GUIDANCE_K_CAPTURE_PITCH_SCALE  0.41f   /* 俯仰弱追踪缩减比例，防止抛物线初段过早压头钻地 */
#define DART_GUIDANCE_GRAVITY_COMP_GAIN      0.360f  /* 扣除重力自然下坠视线速率 k_grav·g/V */

/* 速度方向反馈：track_yaw/track_pitch 是速度方向相对机体 +X 轴的偏角。
 * 现有 LOS 项已经负责把目标拉向视线方向，因此这里仅补上缺失的 -track 项，
 * 避免重复叠加 LOS 角度。增益单位为 (rad/s)/rad，初值仅供台架验证。 */
#define DART_GUIDANCE_VELOCITY_YAW_GAIN         0.80f
#define DART_GUIDANCE_VELOCITY_PITCH_GAIN       0.10f
#define DART_GUIDANCE_VELOCITY_ERROR_LIMIT_RAD  0.50f

/* 置信度缩放下限。该乘子作用在整条制导指令上, 等价于缩放导航比 N,
 * 下限设得过低会让 N 掉出比例导引的稳定区间 (N >= 2)。0.7 对应 N_eff >= 2.1。 */
#define DART_GUIDANCE_CONF_SCALE_MIN   0.8f

/* ISMCG 参数 (仅当 DART_GUIDANCE_MODE_ISMCG = 1 时生效) */
#define DART_GUIDANCE_ISMCG_K_I        1.0f    /* 滑模面积分系数 (1/s) */
#define DART_GUIDANCE_ISMCG_EPS        0.15f   /* 边界层宽度 (rad/s), 替代符号函数抑制抖振 */
#define DART_GUIDANCE_ISMCG_GAMMA_RHO  4.0f    /* 自适应增益增长率 (1/s) */
#define DART_GUIDANCE_ISMCG_DECAY      2.0f    /* 自适应增益衰减率 (1/s), 防 ρ 无限增长 */
#define DART_GUIDANCE_ISMCG_RHO_MIN    0.1f    /* ρ 下限 (rad/s) */
#define DART_GUIDANCE_ISMCG_RHO_MAX    2.5f    /* ρ 上限 (rad/s) */
#define DART_GUIDANCE_ISMCG_INT_LIMIT  1.5f    /* 滑模面积分限幅 (rad), 防积分饱和 */

/* 相对视线角 α-β 滤波。est 和 rate 分别为滚转补偿后的相对角度及其时间导数；
 * 惯性视线速率由同帧视觉速率叠加陀螺补偿后独立低通。 */
#define DART_GUIDANCE_FILTER_ALPHA     0.58f
#define DART_GUIDANCE_FILTER_BETA      0.12f
/* γ 通道不再用于 λ̈: λ̈ 改为视觉 λ̇ 帧间差分 (与 λ̇ 同源)。gamma 置 0 退化为
 * α-β, 避免 γ 推得的 acc 残留在预测步污染 est/rate。 */
#define DART_GUIDANCE_FILTER_GAMMA     0.0f

/* λ̈ 限幅 (rad/s², 作用在已低通的 λ̈ 上)。
 * 按信号量级定, 不按"看起来安全"定:
 *   真实物理峰值 ≈ a/R = 1.33/4.6 ≈ 0.29 rad/s² (目标停止减速时)
 *   低通后噪声 σ ≈ 0.05~0.13 rad/s² (像素速度噪声差分 + DD 低通衰减)
 * 取 3.0 ≈ 物理峰值的 10 倍、噪声 σ 的 ~30 倍: 不碰真实机动, 只截掉
 * 会让 K_ff·λ̈ 单独打满指令的异常值。原值 25.0 是物理峰值的 86 倍,
 * 实际上等于没有限幅。 */
#define DART_GUIDANCE_FILTER_ACC_LIMIT 3.5f

/* 视线角速度低通时间常数 (s)。相对速率来自视觉像素速度及滚转变换导数，
 * 惯性速率单独保存，避免位置滤波残差污染比例导引输入。
 *
 * 用时间常数而不是固定每帧系数: 系数按 α = 1 - exp(-dt/τ) 逐帧换算,
 * 保证帧率在 15~60 fps 之间波动时滤波带宽不变。原 RATE_MIX = 0.30 是
 * "每帧"系数, 帧率一变时间常数就跟着漂; 本值即 30 fps 下的等效 τ。 */
#define DART_GUIDANCE_FILTER_RATE_TAU_S 0.030f

/* λ̈ 差分低通时间常数 (s)。λ̈ 对独立低通后的惯性视线速率差分。
 * 原 DD_MIX = 0.15 在 30 fps 下的等效 τ。 */
#define DART_GUIDANCE_FILTER_DD_TAU_S   0.205f

/* 新帧估计、模型兜底、普通保持和预测保持共用的剩余时间范围，单位 s。
 * 保持时从最后一次新帧估计递减，达到下限后保持下限。
 * 此范围与反比增益的分母下限 TGO_MIN_S 分别配置。 */
#define DART_GUIDANCE_TGO_EST_MIN_S     0.03f
#define DART_GUIDANCE_TGO_EST_MAX_S     2.3f

/* 捕获项随 T_go 衰减的参考范围，仅 CAPTURE_DECAY_ENABLE=1 时生效。
 * 按捕获距离 12.5 m 推算，捕获时 tgo 约为 0.75 s，需用实测数据复核。
 * NEAR/FAR 只调度捕获项权重，不参与剩余时间估计或保持限幅。 */
#define DART_GUIDANCE_NEAR_TGO_S       0.30f
#define DART_GUIDANCE_FAR_TGO_S        0.90f

//期望角速度限幅
#define DART_GUIDANCE_RATE_LIMIT       7.0f

/* 视觉制导与短时保持阶段的连续反比增益，两轴分别整定。 */
#define DART_GUIDANCE_TGO_MIN_S                0.05f
/* 俯仰轴：仅影响 q_cmd 的调度倍率。 */
#define DART_GUIDANCE_TGO_PITCH_REFERENCE_S    0.60f
#define DART_GUIDANCE_TGO_PITCH_GAIN_MAX       4.0f
/* 偏航轴：仅影响 r_cmd 的调度倍率。 */
#define DART_GUIDANCE_TGO_YAW_REFERENCE_S      0.60f
#define DART_GUIDANCE_TGO_YAW_GAIN_MAX         4.0f

//滚转通道稳定控制
#define DART_GUIDANCE_ROLL_KP           1.4f
#define DART_GUIDANCE_ROLL_RATE_LIMIT   2.5f

/* 角速度内环：微分项取自实测角速度，而非指令误差。 */
#define DART_RATE_KP_P                  0.35f         //滚转roll（适当加硬，减小静差）
#define DART_RATE_KP_Q                  1.00f         //俯仰pitch（降热，抑制末段振荡）
#define DART_RATE_KP_R                  1.00f         //偏航yaw（降热，抑制末段振荡）
#define DART_RATE_KD_P                  0.010f
#define DART_RATE_KD_Q                  0.020f
#define DART_RATE_KD_R                  0.020f
#define DART_RATE_ACCEL_LPF_ALPHA       0.19f
#define DART_MOMENT_LIMIT               1.50f

/* 控制分配的标称动压参考速度 (m/s)。q_scale = (V_est/V_nom)², 用于把舵效
 * 归一化到标称动压。 */
#define DART_Q_NOMINAL_SPEED_MPS        15.0f

/* 均衡俯仰与偏航权重，避免同时纠偏时偏航抢占一半俯仰舵面行程。 */
#define DART_CA_ROLL_WEIGHT             0.4f
#define DART_CA_PITCH_WEIGHT            3.0f
#define DART_CA_YAW_WEIGHT              3.0f

/* 姿态估计器。发射阶段禁用加速度修正；飞行中因比力不等于重力，
 * 对加速度修正施加强门控。 */
#define DART_AHRS_KP_GROUND             1.0f
#define DART_AHRS_KI_GROUND             0.015f
#define DART_AHRS_ACCEL_MIN_G           0.86f
#define DART_AHRS_ACCEL_MAX_G           1.14f
#define DART_AHRS_INFLIGHT_ACCEL_WEIGHT 0.01f

/* 发射与状态判定阈值。 */
#define DART_LAUNCH_ACCEL_MPS2          40.0f
#define DART_LAUNCH_CONFIRM_S           0.010f
#define DART_LAUNCH_HOLDOFF_S           0.050f
#define DART_IMPACT_ACCEL_MPS2          34.0f /* ICM 配置量程为正负 32 g */
#define DART_IMPACT_BLANKING_S          1.2f     /* 提前解除撞击屏蔽，避免错过实测约 2.0 s 的撞靶脉冲 */
#define DART_MAX_FLIGHT_TIME_S          420.0f

/* 简化空速调度。用于缩放控制效能 (q_scale)、fallback_tgo() 和遥测。
 *
 * ⚠ 这两个值**尚未实测，且当前不自洽**：V(t) = 18·exp(-t/3.8) 在 2 s 内
 *   累计行程 28.0 m，而靶距是 25 m (偏高 3 m)。
 *
 * 这个误差不是小事 —— t_go 的每个消费者都会被污染：cap_w、
 * t_go 反比增益、q_scale (误差按平方放大)。而且 t_go 的源头
 * t = R/V_est 是**除法**，V_est 错 10%，t_go 就错 10%。
 *
 * 必须用实测速度曲线重新拟合，约束 ∫₀²ᐧ⁰ V dt = DART_TARGET_RANGE_M。
 * 在实测数据出来之前不要继续试凑 V_LAUNCH —— 单改初速拟合不了曲线的
 * 形状 (τ)，两者必须一起辨识。 */
#define DART_V_LAUNCH_MPS               17.4f   /* 待实测 *///18
#define DART_V_TAU_S                    3.5f    /* 待实测 *///4
#define DART_V_MIN_MPS                  7.5f

/* 基于 IMU 的速度方向估计。输出航迹角用于速度方向反馈和遥测。 */
#define DART_BALLISTIC_GRAVITY_MPS2           9.80665f
#define DART_BALLISTIC_MIN_SPEED_MPS          5.0f
#define DART_BALLISTIC_ACCEL_LPF_ALPHA        0.12f
#define DART_BALLISTIC_TRACK_RATE_LPF_ALPHA   0.15f
#define DART_BALLISTIC_MAX_LATERAL_ACCEL_MPS2 30.0f

/* 弹道估计器的航迹角只在 ballistic_valid 有效时进入制导，
 * 用于修正速度方向与机体俯仰/偏航方向不一致造成的偏差。 */

/* IMU 安装映射，依据旧工程中芯片 X/Y 轴互换的说明。完成轴向测试后只需在此
 * 修改符号，无须改动控制代码。 */
#define DART_BODY_P_FROM_GX             0.0f
#define DART_BODY_P_FROM_GY             1.0f
#define DART_BODY_P_FROM_GZ             0.0f
#define DART_BODY_Q_FROM_GX             1.0f
#define DART_BODY_Q_FROM_GY             0.0f
#define DART_BODY_Q_FROM_GZ             0.0f
#define DART_BODY_R_FROM_GX             0.0f
#define DART_BODY_R_FROM_GY             0.0f
#define DART_BODY_R_FROM_GZ             (-1.0f)

/* 舵机标定参数。控制分配完成后再应用方向系数。 */
#define DART_SERVO_1_CENTER_US          1500U
#define DART_SERVO_2_CENTER_US          1505U
#define DART_SERVO_3_CENTER_US          1500U
#define DART_SERVO_4_CENTER_US          1500U
#define DART_SERVO_1_DIRECTION          (-1.0f)
#define DART_SERVO_2_DIRECTION          (-1.0f)
#define DART_SERVO_3_DIRECTION          (-1.0f)
#define DART_SERVO_4_DIRECTION          (-1.0f)
#define DART_SERVO_SPAN_US              500.0f
/* DART_SERVO_SPAN_US 500 μs 对应的单侧偏转角度；标准 180° 舵机 500~2500 μs 单侧 500 μs 对应 45°，若为 270° 舵机改为 67.5°。 */
#define DART_SERVO_SPAN_DEG             45.0f
#define DART_SERVO_DELTA_LIMIT          0.42f    /* 约 ±18.9°，对应 1290~1710 us */
#define DART_SERVO_RATE_LIMIT_PER_S     10.0f
#define DART_SERVO_DEADBAND             0.006f
#define DART_SERVO_DEADBAND_BOOST       0.0f

/* 上电初始化期间四路舵机偏转角度，单位 °；正负号改变方向，设为 0 取消启动偏转。 */
#define DART_SERVO_STARTUP_DEG          15.0f
#define DART_SERVO_STARTUP_DELTA        (DART_SERVO_STARTUP_DEG / DART_SERVO_SPAN_DEG)

/* V4.0 共面 45° X 型尾舵角加速度效能矩阵（计入力臂与转动惯量比后，B_roll / B_pitch_yaw = 0.54 / 0.60 = 0.90）。行依次为滚转、俯仰、偏航，列依次为舵机 1 至 4。 */
#define DART_B_ROLL_1  (0.54f)
#define DART_B_ROLL_2  (0.54f)
#define DART_B_ROLL_3  (0.54f)
#define DART_B_ROLL_4  (0.54f)
#define DART_B_PITCH_1 (-0.60f)
#define DART_B_PITCH_2 (+0.60f)
#define DART_B_PITCH_3 (-0.60f)
#define DART_B_PITCH_4 (+0.60f)
#define DART_B_YAW_1   (+0.60f)
#define DART_B_YAW_2   (+0.60f)
#define DART_B_YAW_3   (-0.60f)
#define DART_B_YAW_4   (-0.60f)

#endif
