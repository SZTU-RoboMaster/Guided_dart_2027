/**
 * @file    lora_telemetry.h
 * @brief   LoRa 串口遥测 — USART1 115200bps
 *
 *          通过 USART1 (PA9 TX) 连接 LoRa 模块，每 50 ms 最多尝试发送一次。
 *          当前负载为 DIST、PH、GP、GY、V 和 TG，末尾带空格但没有 CRLF。
 *          UART DMA 忙时跳过本次发送；四路 PWM 及旧报文暂时注释保留。
 *
 *          DIST 为最新接收帧的 distance_dm，单位 dm，0 表示距离不可用。
 *          PH 为飞行阶段；GP/GY 为俯仰/偏航的反比倍率，含增益上限，
 *          非 GUIDE/COAST 阶段为 1；不包含置信度、丢帧衰减或最终输出限幅。
 *          V 为估计速度，单位 m/s；TG 为本周期使用的 t_go，单位 s。
 *          当前不发送坐标、PWM、QCMD 或 Q。
 *
 *          IDLE、ARMED、LAUNCH 和 END 阶段在控制流程中提前返回，不调用本函数；
 *          当前可能发送 PH3 至 PH7。DIST 不按目标有效标志或帧龄过滤，
 *          丢帧时可能保留旧距离；TG 可来自视觉距离、光学、速度模型或保持推算。
 */
#ifndef LORA_TELEMETRY_H__
#define LORA_TELEMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 尝试发送一帧遥测数据 (内部自动节流)
 *
 *        当前由 dart_control_process() 在正常控制周期末调用，
 *        内部用时间间隔门控，约 20Hz 实际发送。
 *
 *        使用 USART1 DMA 发送，非阻塞。
 *        若上次 DMA 未完成则跳过本帧。
 */
/* 当前发送 DIST/PH/GP/GY/V/TG。 */
void lora_telemetry_send(void);

#ifdef __cplusplus
}
#endif

#endif /* LORA_TELEMETRY_H__ */
