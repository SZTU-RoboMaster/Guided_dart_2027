/**
 * @file    lora_protocol.h
 * @brief   LoRa 统一二进制帧协议。
 * @details 帧结构为 magic(2)、version(1)、type(1)、sequence(2)、
 *          timestamp_ms(4)、payload_length(1)、payload(0~45)、CRC16(2)。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 * @note    最大总长 58 字节；OTA DATA 另占块号和长度 3 字节，
 *          因此每帧固件数据最多 42 字节。
 */
#ifndef LORA_PROTOCOL_H__
#define LORA_PROTOCOL_H__

#include <stddef.h>
#include <stdint.h>

#define LORA_PROTOCOL_MAGIC0       0xA5U
#define LORA_PROTOCOL_MAGIC1       0x5AU
#define LORA_PROTOCOL_VERSION      1U
#define LORA_PROTOCOL_MAX_FRAME    58U
#define LORA_PROTOCOL_MAX_PAYLOAD  45U
#define LORA_UART_BAUDRATE         115200U

typedef enum {
    LORA_MSG_TELEMETRY   = 0x01U,
    LORA_MSG_KEEPALIVE   = 0x02U,
    LORA_MSG_PARAM_READ  = 0x10U,
    LORA_MSG_PARAM_WRITE = 0x11U,
    LORA_MSG_PARAM_SAVE  = 0x12U,
    LORA_MSG_DEVICE_INFO = 0x13U,
    LORA_MSG_CALIBRATE_GYRO = 0x14U,
    LORA_MSG_SELF_TEST    = 0x15U,
    LORA_MSG_LOG_START    = 0x30U,
    LORA_MSG_LOG_STOP     = 0x31U,
    LORA_MSG_LOG_INFO     = 0x32U,
    LORA_MSG_LOG_READ     = 0x33U,
    LORA_MSG_LOG_DATA     = 0x34U,
    LORA_MSG_UPDATE_BEGIN = 0x20U,
    LORA_MSG_UPDATE_DATA  = 0x21U,
    LORA_MSG_UPDATE_END   = 0x22U,
    LORA_MSG_ACK           = 0x7EU,
    LORA_MSG_ERROR         = 0x7FU
} lora_message_type_t;

/**
 * @brief  计算 CRC16-CCITT-FALSE，初值为 0xFFFF。
 * @param  data   待校验字节序列。
 * @param  length 字节数。
 * @return 计算得到的 CRC16；data 为 NULL 时返回初值。
 */
uint16_t lora_protocol_crc16(const uint8_t *data, size_t length);

/**
 * @brief  按统一协议组装完整 LoRa 帧。
 * @param  payload_length 最大为 45 字节；OTA DATA 中的固件字节最多 42。
 * @param  frame_capacity 输出缓冲区容量，单位字节。
 * @return 成功时为完整帧长度；参数或容量无效时为 0。
 */
size_t lora_protocol_build(uint8_t message_type,
                           uint16_t sequence,
                           uint32_t timestamp_ms,
                           const uint8_t *payload,
                           uint8_t payload_length,
                           uint8_t *frame,
                           size_t frame_capacity);

#endif /* LORA_PROTOCOL_H__ */
