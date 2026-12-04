/**
 * @file    component.h
 * @brief   制导飞镖飞控组件 — 顶层头文件
 *
 *          顶层组件接口：包含 IMU、视觉、制导、控制分配和舵机驱动模块。
 *
 *          模块清单:
 *            ahrs              — Mahony AHRS 姿态估计 (互补滤波)
 *            imu               — IMU SPI 驱动 (ICM-45686)
 *            servo             — 舵机 PWM 驱动 (TIM3_CH1/2 + TIM4_CH1/2)
 *            rate_control      — 角速率内环 PD 控制器
 *            control_allocation— 加权伪逆控制分配 (X翼面)
 *            flight_state      — 发射检测、视觉捕获、制导与保护状态机
 *            vision_link       — OpenMV V5 串口帧解析与有效性管理
 *            ballistic_estimator — 基于 IMU 与速度模型的速度方向估计
 *            guidance          — 视线外环与速度方向偏角反馈
 *            dart_control      — 主控制流程，控制周期为 200 Hz
 *
 *          IOC 引脚映射:
 *            舵机 1：TIM3_CH1 → PB4 (AF2)
 *            舵机 2：TIM3_CH2 → PB5 (AF2)
 *            舵机 3：TIM4_CH1 → PB6 (AF2)
 *            舵机 4：TIM4_CH2 → PB7 (AF2)
 *            IMU SPI: PA5(SCK), PA6(MISO), PA7(MOSI), PA4(CS)
 *            LED/状态：PA1（GPIO 输出）
 *
 *          PWM 参数 (来自 IOC):
 *            频率：200Hz（预分频器=169，周期=4999，时钟=170MHz）
 *            中位: 1500μs, 硬件脉宽范围: 500~2500μs
 *
 *          使用方法:
 *
 *            // main.c
 *            #include "component.h"
 *
 *            int main(void) {
 *                HAL_Init();
 *                SystemClock_Config();
 *                MX_GPIO_Init();
 *                MX_DMA_Init();
 *                MX_SPI1_Init();
 *                MX_TIM2_Init();
 *                MX_TIM3_Init();
 *                MX_TIM4_Init();
 *                // ... 其余 CubeMX 初始化 ...
 *
 *                dart_control_init();  // 校准并启动控制周期
 *
 *                while (1) {
 *                    dart_control_process();  // 主循环处理待执行的控制周期
 *                }
 *            }
 *
 *            // TIM2 周期回调只置位待处理标志
 *            void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
 *                if (htim->Instance == TIM2) {
 *                    dart_control_timer_isr();
 *                }
 *            }
 *
 *          控制链路按飞行阶段切换指令来源:
 *            IMU → AHRS、飞行状态与速度方向估计
 *              → 自稳/捕获指令，或视觉制导外环指令
 *              → 角速率内环 (误差与角加速度阻尼 → 控制量)
 *              → 控制分配(力矩→舵面δ[4])
 *              → 舵机PWM
 */

#ifndef COMPONENT_H__
#define COMPONENT_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ─── 基础模块 ─── */
#include "ahrs.h"
#include "ab_filter.h"       /* STM32 视线角滤波 */

/* ─── 硬件驱动 ─── */
#include "imu.h"
#include "servo.h"

/* ─── 控制算法 ─── */
#include "guidance.h"        /* 视觉制导外环 */
#include "ballistic_estimator.h"
#include "rate_control.h"
#include "control_allocation.h"

/* ─── 系统集成 ─── */
#include "dart_data.h"
#include "vision_link.h"
#include "flight_state.h"
#include "dart_control.h"
#include "lora_telemetry.h"

/* ─── 版本 ─── */
#define COMPONENT_VERSION_MAJOR  2
#define COMPONENT_VERSION_MINOR  0
#define COMPONENT_VERSION_PATCH  0
#define COMPONENT_VERSION_STRING "2.0.0-imu-only"

#ifdef __cplusplus
}
#endif

#endif /* COMPONENT_H__ */
