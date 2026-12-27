/**
 * @file    lora_param.c
 * @brief   App 侧设备信息、参数、校准和 IMU 日志消息分派。
 * @details OTA 完成后，设备信息应答携带内部 App 元数据页的版本与 CRC32，
 *          供上位机确认新 App 已重启；升级数据帧不在本文件处理。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 * @note    DEVICE_INFO 表示当前 App 已响应，不等于长期运行健康确认。
 */
#include "lora_param.h"
#include "lora_protocol.h"
#include "lora_runtime_config.h"
#include "dart_data.h"
#include "imu_calibration.h"
#include "imu_log.h"
#include "lora_telemetry.h"
#include "external_flash.h"
#include "imu.h"
#include "servo.h"
#include "usart.h"
#include <string.h>

static uint16_t sequence;
static uint32_t log_read_offset;
static uint32_t next_log_read_ms;
static uint8_t log_read_length;
static uint8_t log_read_remaining;
static bool send_reply(uint8_t type, const uint8_t *payload, uint8_t length);

static void send_self_test(void)
{
    const dart_data_t *data = dart_data_get();
    uint16_t servos[SERVO_COUNT] = {0U};
    uint32_t jedec = 0U;
    uint16_t mask = 0U;
    if (imu_is_available()) mask |= 1U << 0;
    if (external_flash_read_jedec(&jedec)) mask |= 1U << 1;
    servo_get_pulse_us(servos);
    bool servo_ok = true;
    for (uint32_t index = 0U; index < SERVO_COUNT; ++index) {
        if (servos[index] < 500U || servos[index] > 2500U) servo_ok = false;
    }
    if (servo_ok) mask |= 1U << 2;
    if (data != 0 && data->phase <= PHASE_END) mask |= 1U << 3;

    /* 位 0 IMU、位 1 外挂 Flash、位 2 舵机脉宽、位 3 控制状态。 */
    uint8_t payload[7] = {
        (uint8_t)mask, (uint8_t)(mask >> 8U),
        data == 0 ? (uint8_t)PHASE_IDLE : (uint8_t)data->phase,
        imu_gyro_bias_valid() ? 1U : 0U,
        (uint8_t)(jedec >> 16U), (uint8_t)(jedec >> 8U), (uint8_t)jedec
    };
    send_reply(LORA_MSG_SELF_TEST, payload, sizeof(payload));
}
static void put_u32_le(uint8_t *target, uint32_t value)
{
    target[0] = (uint8_t)value;
    target[1] = (uint8_t)(value >> 8U);
    target[2] = (uint8_t)(value >> 16U);
    target[3] = (uint8_t)(value >> 24U);
}

static bool send_reply(uint8_t type, const uint8_t *payload, uint8_t length)
{
    uint8_t frame[LORA_PROTOCOL_MAX_FRAME];
    const size_t frame_length = lora_protocol_build(
        type, sequence++, HAL_GetTick(), payload, length, frame, sizeof(frame));
    if (frame_length == 0U) return false;
    for (uint32_t retry = 0U; retry < 50U; ++retry) {
        if (huart1.gState == HAL_UART_STATE_READY) {
            return HAL_UART_Transmit(&huart1, frame, (uint16_t)frame_length, 100U) == HAL_OK;
        }
        HAL_Delay(1U);
    }
    return false;
}

void lora_param_process(void)
{
    const uint32_t now = HAL_GetTick();
    if (log_read_remaining == 0U || (int32_t)(now - next_log_read_ms) < 0) return;
    uint8_t reply[45] = {0};
    if (!imu_log_read(log_read_offset, &reply[5], log_read_length)) {
        log_read_remaining = 0U;
        return;
    }
    put_u32_le(reply, log_read_offset);
    reply[4] = log_read_length;
    lora_telemetry_pause();
    if (!send_reply(LORA_MSG_LOG_DATA, reply, (uint8_t)(log_read_length + 5U))) {
        next_log_read_ms = HAL_GetTick() + 5U;
        return;
    }
    log_read_offset += log_read_length;
    --log_read_remaining;
    next_log_read_ms = HAL_GetTick() + 45U;
}

static void send_ack(uint8_t original_type, uint8_t status)
{
    /* 与 Bootloader 统一：next_chunk(2)、原消息类型(1)、状态码(1)。 */
    uint8_t payload[4] = {0U, 0U, original_type, status};
    send_reply(LORA_MSG_ACK, payload, sizeof(payload));
}

static void send_log_info(void)
{
    imu_log_info_t info;
    uint8_t payload[13] = {0};
    imu_log_get_info(&info);
    payload[0] = (uint8_t)info.state;
    payload[1] = (uint8_t)info.sample_rate_hz;
    payload[2] = (uint8_t)(info.sample_rate_hz >> 8U);
    payload[3] = (uint8_t)info.record_size;
    payload[4] = (uint8_t)(info.record_size >> 8U);
    put_u32_le(&payload[5], info.record_count);
    put_u32_le(&payload[9], info.data_bytes);
    send_reply(LORA_MSG_LOG_INFO, payload, sizeof(payload));
}

int lora_param_handle_frame(uint8_t message_type,
                            const uint8_t *payload,
                            uint8_t payload_length)
{
    if (message_type == LORA_MSG_DEVICE_INFO) {
        lora_param_send_device_info();
        return 1;
    }
    if (message_type == LORA_MSG_SELF_TEST) {
        const dart_data_t *data = dart_data_get();
        if (data != 0 && data->phase != PHASE_IDLE && data->phase != PHASE_ARMED) {
            send_ack(message_type, 2U);
            return 1;
        }
        send_self_test();
        return 1;
    }
    if (message_type == LORA_MSG_CALIBRATE_GYRO) {
        const dart_data_t *data = dart_data_get();
        if (data == 0 || (data->phase != PHASE_IDLE && data->phase != PHASE_ARMED)) {
            /* 飞行阶段禁止校准，避免把真实角速度写成零偏。 */
            send_ack(message_type, 2U);
            return 1;
        }
        /* 校准只做一次并写入外挂 Flash；以后上电由 dart_control_init 恢复。 */
        send_ack(message_type, imu_calibration_run_and_save() ? 0U : 3U);
        return 1;
    }
    if (message_type == LORA_MSG_PARAM_READ && payload_length >= 1U) {
        float value;
        uint8_t reply[5];
        if (lora_runtime_config_get_value(payload[0], &value) != 0) {
            send_ack(message_type, 1U);
            return 1;
        }
        reply[0] = payload[0];
        memcpy(&reply[1], &value, sizeof(value));
        send_reply(LORA_MSG_PARAM_READ, reply, sizeof(reply));
        return 1;
    }
    if (message_type == LORA_MSG_PARAM_WRITE && payload_length >= 5U) {
        float value;
        const dart_data_t *data = dart_data_get();
        if (data == 0 || (data->phase != PHASE_IDLE && data->phase != PHASE_ARMED)) {
            /* 飞行中禁止修改制导参数，避免无线误操作改变控制律。 */
            send_ack(message_type, 2U);
            return 1;
        }
        memcpy(&value, &payload[1], sizeof(value));
        send_ack(message_type,
                 lora_runtime_config_set(payload[0], value) == 0 ? 0U : 1U);
        return 1;
    }
    if (message_type == LORA_MSG_PARAM_SAVE) {
        /* 外挂 Flash 已接入硬件，参数持久化等 LoRa 闭环后再启用。 */
        send_ack(message_type, 2U);
        return 1;
    }
    if (message_type == LORA_MSG_LOG_START && payload_length >= 2U) {
        const uint16_t rate = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8U);
        /* 日志区与 OTA 分离；任何飞行阶段都允许采集，擦除在主循环中异步完成。 */
        const uint8_t status = rate != IMU_LOG_SAMPLE_RATE_HZ ? 4U
                             : imu_log_start(rate) ? 0U : 3U;
        send_ack(message_type, status);
        if (status == 0U) send_log_info();
        return 1;
    }
    if (message_type == LORA_MSG_LOG_STOP) {
        const uint8_t status = imu_log_stop() ? 0U : 1U;
        send_ack(message_type, status);
        if (status == 0U) send_log_info();
        return 1;
    }
    if (message_type == LORA_MSG_LOG_INFO) {
        send_log_info();
        return 1;
    }
    if (message_type == LORA_MSG_LOG_READ && payload_length >= 5U) {
        const uint32_t offset = (uint32_t)payload[0]
                              | ((uint32_t)payload[1] << 8U)
                              | ((uint32_t)payload[2] << 16U)
                              | ((uint32_t)payload[3] << 24U);
        const uint8_t length = payload[4];
        const uint8_t count = payload_length >= 6U ? payload[5] : 1U;
        imu_log_info_t info;
        imu_log_get_info(&info);
        if (length == 0U || length > 40U || count == 0U || count > 8U
            || info.state != IMU_LOG_READY || offset >= info.data_bytes
            || (uint32_t)length * count > info.data_bytes - offset) {
            send_ack(message_type, 1U);
            return 1;
        }
        log_read_offset = offset;
        log_read_length = length;
        log_read_remaining = count;
        next_log_read_ms = HAL_GetTick();
        return 1;
    }
    return 0;
}

/**
 * @brief  上报当前内部 App 元数据中的版本和 CRC32。
 * @details 载荷前 7 字节为设备标识；第 7~10 字节为版本，第 11~14 字节
 *          为镜像 CRC32，均按小端序发送。上位机与本次 BIN 计算值比较。
 */
void lora_param_send_device_info(void)
{
    uint8_t info[15] = {1U, 0U, 0U, 0U, 0x47U, 0x44U, 0x31U};
    /* 末页元数据由 Bootloader 在成功复制 App 后写入。把版本和 CRC
     * 放入设备信息，使上位机能够确认“重启的是本次升级的 App”。 */
    const uint32_t *metadata = (const uint32_t *)0x0801F800UL;
    memcpy(&info[7], &metadata[3], sizeof(uint32_t));
    memcpy(&info[11], &metadata[2], sizeof(uint32_t));
    send_reply(LORA_MSG_DEVICE_INFO, info, sizeof(info));
}
