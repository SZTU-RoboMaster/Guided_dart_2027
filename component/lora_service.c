/**
 * @file    lora_service.c
 * @brief   App 侧 LoRa 接收与消息分派入口。
 * @details USART1 中断只把字节压入环形缓冲；主循环恢复帧并验证 CRC16。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 */
#include "lora_service.h"
#include "lora_protocol.h"
#include "lora_param.h"
#include "lora_telemetry.h"
#include "usart.h"
#include "main.h"
#include <stdbool.h>
#include <string.h>

static uint8_t rx_byte;
static uint8_t rx_ring[256];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_restart_pending;
static uint8_t frame_buffer[LORA_PROTOCOL_MAX_FRAME];
static uint8_t frame_length;

static bool ring_pop(uint8_t *value)
{
    /* 取出一个字节时短暂关中断，避免 ISR 更新 head 与主循环读取交叉。 */
    bool available = false;
    __disable_irq();
    if (rx_tail != rx_head) {
        *value = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % sizeof(rx_ring));
        available = true;
    }
    __enable_irq();
    return available;
}

static void handle_frame(const uint8_t *frame)
{
    /* 参数、校准、设备信息和原始日志均由 App 直接处理。 */
    const uint8_t message_type = frame[3];
    const uint8_t payload_length = frame[10];
    lora_telemetry_pause();
    (void)lora_param_handle_frame(message_type, &frame[11], payload_length);
}

static void consume_byte(uint8_t byte)
{
    /* 这是一个字节级状态机，允许 LoRa 透明串口一次只返回半帧，
     * 也能在 CRC 错误后继续寻找下一帧 magic。 */
    if (frame_length == 0U) {
        if (byte == LORA_PROTOCOL_MAGIC0) frame_buffer[frame_length++] = byte;
        return;
    }
    if (frame_length == 1U) {
        if (byte == LORA_PROTOCOL_MAGIC1) frame_buffer[frame_length++] = byte;
        else frame_length = 0U;
        return;
    }

    frame_buffer[frame_length++] = byte;
    if (frame_length == 11U) {
        if (frame_buffer[2] != LORA_PROTOCOL_VERSION
            || frame_buffer[10] > LORA_PROTOCOL_MAX_PAYLOAD) {
            frame_length = 0U;
        }
        return;
    }

    if (frame_length >= 11U
        && frame_length == (uint8_t)(13U + frame_buffer[10])) {
        const uint8_t payload_length = frame_buffer[10];
        const uint16_t received_crc = (uint16_t)frame_buffer[11U + payload_length]
                                     | ((uint16_t)frame_buffer[12U + payload_length] << 8U);
        const uint16_t calculated_crc = lora_protocol_crc16(
            &frame_buffer[2], 9U + payload_length);
        if (received_crc == calculated_crc) handle_frame(frame_buffer);
        frame_length = 0U;
    } else if (frame_length >= sizeof(frame_buffer)) {
        frame_length = 0U;
    }
}

/**
 * @brief  初始化 USART1 单字节中断接收，并发送 App 启动设备信息。
 * @note   设备信息可用于上位机确认当前 App 已正常响应。
 */
void lora_service_init(void)
{
    rx_head = 0U;
    rx_tail = 0U;
    frame_length = 0U;
    rx_restart_pending = HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK;
    /* 主动发送一次启动完成通知，便于上位机确认 App 已运行。 */
    lora_param_send_device_info();
}

/** @brief 在主循环消费 ISR 缓冲。 */
void lora_service_process(void)
{
    if (rx_restart_pending) {
        /* USART1 过载或噪声错误会停止单字节接收；在主循环清错并重新挂接。 */
        rx_restart_pending = false;
        (void)HAL_UART_AbortReceive(&huart1);
        __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_NEF
                                     | UART_CLEAR_PEF | UART_CLEAR_FEF);
        rx_tail = rx_head;
        frame_length = 0U;
        if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK) {
            rx_restart_pending = true;
        }
    }
    uint8_t byte;
    while (ring_pop(&byte)) consume_byte(byte);
}

void lora_service_uart_error(void)
{
    rx_restart_pending = true;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    /* 环形缓冲满时丢弃新字节，解析器会靠帧 magic 和 CRC 重新同步。 */
    if (huart->Instance != USART1) return;
    const uint16_t next = (uint16_t)((rx_head + 1U) % sizeof(rx_ring));
    if (next != rx_tail) {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK) {
        rx_restart_pending = true;
    }
}
