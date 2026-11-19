/**
 * @file    lora_update.h
 * @brief   App 侧 LoRa 帧接收和进入 Bootloader 的接口。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 */
#ifndef LORA_UPDATE_H__
#define LORA_UPDATE_H__

/** @brief 启动 USART1 接收中断和 App 设备信息通知。 */
void lora_update_init(void);

/** @brief 在主循环解析收到的帧并分派 OTA、参数及日志消息。 */
void lora_update_process(void);

/** @brief USART1 接收出错后请求主循环重启 LoRa 接收。 */
void lora_update_uart_error(void);

#endif /* LORA_UPDATE_H__ */
