/**
 * @file    lora_param.h
 * @brief   App 侧控制消息分派及升级后设备信息应答接口。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 */
#ifndef LORA_PARAM_H
#define LORA_PARAM_H

#include <stdint.h>

/** @brief 处理设备信息、参数、校准及日志请求；返回非零表示已处理。 */
int lora_param_handle_frame(uint8_t message_type,
                            const uint8_t *payload,
                            uint8_t payload_length);

/** @brief App 启动后主动上报当前镜像版本和 CRC32。 */
void lora_param_send_device_info(void);

/** @brief 主循环分时发送原始日志批量读取应答。 */
void lora_param_process(void);

#endif
