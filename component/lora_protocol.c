/**
 * @file    lora_protocol.c
 * @brief   LoRa 统一二进制帧协议实现。
 * @details 供 App 和 Bootloader 共用帧组装及 CRC16-CCITT；所有多字节字段
 *          采用小端序，CRC 覆盖 version 到 payload 的字节。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 * @note    本文件只处理字节级协议，不负责 UART 重传或升级状态机。
 */
#include "lora_protocol.h"

uint16_t lora_protocol_crc16(const uint8_t *data, size_t length)
{
    /* CRC16-CCITT-FALSE：多项式 0x1021、初值 0xFFFF、不反射。 */
    uint16_t crc = 0xFFFFU;
    if (data == NULL) return crc;

    for (size_t i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                ? (uint16_t)((crc << 1U) ^ 0x1021U)
                : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

size_t lora_protocol_build(uint8_t message_type,
                           uint16_t sequence,
                           uint32_t timestamp_ms,
                           const uint8_t *payload,
                           uint8_t payload_length,
                           uint8_t *frame,
                           size_t frame_capacity)
{
    /* 固定开销 13 字节：magic(2)、头部(9)、CRC16(2)。 */
    const size_t frame_length = 13U + (size_t)payload_length;
    if (frame == NULL || payload == NULL
        || payload_length > LORA_PROTOCOL_MAX_PAYLOAD
        || frame_capacity < frame_length) {
        return 0U;
    }

    frame[0] = LORA_PROTOCOL_MAGIC0;
    frame[1] = LORA_PROTOCOL_MAGIC1;
    frame[2] = LORA_PROTOCOL_VERSION;
    frame[3] = message_type;
    frame[4] = (uint8_t)(sequence & 0xFFU);
    frame[5] = (uint8_t)(sequence >> 8U);
    frame[6] = (uint8_t)(timestamp_ms & 0xFFU);
    frame[7] = (uint8_t)((timestamp_ms >> 8U) & 0xFFU);
    frame[8] = (uint8_t)((timestamp_ms >> 16U) & 0xFFU);
    frame[9] = (uint8_t)(timestamp_ms >> 24U);
    frame[10] = payload_length;

    for (uint8_t i = 0U; i < payload_length; ++i) {
        frame[11U + i] = payload[i];
    }

    const uint16_t crc = lora_protocol_crc16(&frame[2], 9U + payload_length);
    frame[11U + payload_length] = (uint8_t)(crc & 0xFFU);
    frame[12U + payload_length] = (uint8_t)(crc >> 8U);
    return frame_length;
}
