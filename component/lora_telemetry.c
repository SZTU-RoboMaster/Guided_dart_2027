/**
 * @file    lora_telemetry.c
 * @brief   LoRa 串口遥测实现 — USART1 DMA 发送，约 20Hz
 */

#include "lora_telemetry.h"
#include "dart_data.h"       /* 同周期飞行阶段、估计速度和 t_go */
#include "vision_link.h"     /* 最新视觉帧的距离字段 */
#include "guidance.h"        /* 与控制端共用两轴反比增益计算 */
/* 恢复下方 PWM 遥测代码时同时启用此头文件。 */
#include "servo.h" 
#include "usart.h"           /* huart1 */
#include "main.h"            /* HAL_GetTick */
#include <stdio.h>           /* snprintf */

/* ── 发送间隔 ── */
#define TX_INTERVAL_MS   50   /* 20Hz */

/* ── DMA 发送缓冲 (静态, 确保 DMA 异步读取期间有效) ── */
static char  g_tx_buf[384];
static uint32_t g_last_tx_tick = 0;

/* ═══════════════════════════════════════════════════════════════
 *  lora_telemetry_send — 每 50 ms 最多发送一帧
 *
 *  当前数据格式没有行结束符，字段之间以空格分隔：
 *    DIST<dm> PH<n> GP<倍数> GY<倍数> V<m/s> TG<s>
 *
 *  DIST 为最新 CRC 有效视觉帧的 distance_dm，单位 dm；尚未收到帧时发送 0。
 *  直接发送原始距离字段，不按目标有效标志或帧龄过滤；0 表示距离不可用，
 *  丢帧期间可能保留旧距离，TG 则可能来自光学、速度模型或保持推算。
 *  PH 为飞行阶段索引，V 为估计速度，TG 为本周期使用的 t_go。
 *
 *  GP/GY 为本周期俯仰/偏航采用的反比倍率，已包含增益上限；非 GUIDE/COAST
 *  阶段发送 1。它们不包含置信度、丢帧衰减及最终角速度/力矩/舵面限幅的效果。
 *  四路 PWM 读取及旧报文暂时注释保留；当前不发送坐标、PWM、QCMD 或 Q。
 *  发送率约 20 Hz，控制周期为 200 Hz；DMA 忙时丢弃本次发送。
 *  IDLE、ARMED、LAUNCH 和 END 阶段在控制流程中提前返回，不调用本函数，
 *  因此当前可能发送的阶段为 STABILIZE、ACQUIRE、GUIDE、COAST 和 FAILSAFE。
 * ═══════════════════════════════════════════════════════════════ */

void lora_telemetry_send(void)
{
  uint32_t now = HAL_GetTick();

  /* ── 节流: 距上次发送不足 50ms 则跳过 ── */
  if (now - g_last_tx_tick < TX_INTERVAL_MS) {
    return;
  }
  g_last_tx_tick = now;

  /* ── 上次 DMA 未完成则跳过本帧 (丢帧, 不阻塞) ── */
  if (huart1.gState != HAL_UART_STATE_READY) {
    return;
  }

  /* ── 飞行状态快照 (与控制环同拍) ── */
  const dart_data_t *dd = dart_data_get();

  /* 最新接收帧的原始距离，尚未收到帧时以 0 表示不可用。 */
  vision_frame_t vision;
  const bool have_vision = vision_link_get_latest(&vision);
  const uint16_t distance_dm = have_vision ? vision.distance_dm : 0U;

  /* 只在控制端实际施加调度的阶段显示反比倍率，其余阶段显示中性倍率。 */
  float pitch_gain = 1.0f;
  float yaw_gain = 1.0f;
  if (dd->phase == PHASE_GUIDE || dd->phase == PHASE_COAST) {
    guidance_get_tgo_gains(dd->tgo_s, &pitch_gain, &yaw_gain);
  }

  /* 暂停坐标和四路 PWM 遥测；需要恢复时启用此段及 servo.h。  */
  const int16_t cx = have_vision ? vision.cx : 0;
  const int16_t cy = have_vision ? vision.cy : 0;
  uint16_t pulse_us[4];
  servo_get_pulse_us(pulse_us);

  int len = snprintf(g_tx_buf, sizeof(g_tx_buf),
    "PH%d CX%d CY%d S1+%u S2+%u S3+%u S4+%u ",
    (int)dd->phase,
    (int)cx, (int)cy,
    (unsigned)pulse_us[0], (unsigned)pulse_us[1],
    (unsigned)pulse_us[2], (unsigned)pulse_us[3]);


  /* 组装距离、阶段、两轴倍率、估计速度和剩余时间，末尾保留空格。 */
  // int len = snprintf(g_tx_buf, sizeof(g_tx_buf),
  //   "PH%d DIST%u GY%.3f V%.3f TG%.3f ",
  //   (int)dd->phase,(unsigned)distance_dm, (double)yaw_gain,
  //   (double)dd->V_est, (double)dd->tgo_s);

  /* 格式化失败或报文被截断时跳过，避免 DMA 读取缓冲区之外的数据。 */
  if (len <= 0 || (size_t)len >= sizeof(g_tx_buf)) {
    return;
  }

  /* ── DMA 发送 (非阻塞) ── */
  HAL_UART_Transmit_DMA(&huart1, (uint8_t *)g_tx_buf, (uint16_t)len);
}
