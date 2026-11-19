#include "lora_telemetry.h"
#include "dart_data.h"
#include "flight_state.h"
#include "imu.h"
#include "imu_log.h"
#include "lora_protocol.h"
#include "servo.h"
#include "usart.h"
#include "main.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define KEEPALIVE_PERIOD_MS 1000U
/* 原始 IMU 独立记录 200 Hz；无线预览固定 10 Hz，为反向控制帧留空口。 */
#define TELEMETRY_PERIOD_MS 100U
/* 记录期间降低预览占空比，为开始、结束及日志查询保留上行空口。 */
#define LOGGING_TELEMETRY_PERIOD_MS 1000U
#define TELEMETRY_FLAG_SPEED_ESTIMATED 0x08U
/* cx/cy 在该标志下承载弹道估计器输出的速度方向（毫弧度）。 */
#define TELEMETRY_FLAG_VELOCITY_DIRECTION 0x10U

static uint16_t sequence;
static uint32_t next_keepalive_ms;
static uint32_t next_telemetry_ms;
static uint32_t pause_until_ms;

static bool deadline_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static int16_t scaled_i16(float value, float scale)
{
    const float scaled = value * scale;
    if (scaled > 32767.0f) return INT16_MAX;
    if (scaled < -32768.0f) return INT16_MIN;
    return (int16_t)scaled;
}

static uint16_t scaled_u16(float value, float scale)
{
    if (value <= 0.0f) return 0U;
    const float scaled = value * scale;
    return scaled >= 65535.0f ? UINT16_MAX : (uint16_t)scaled;
}

static bool telemetry_is_stationary(const dart_data_t *data)
{
    const float accel_mag = sqrtf(data->ax * data->ax + data->ay * data->ay
                                  + data->az * data->az);
    const float gyro_mag = sqrtf(data->p * data->p + data->q * data->q
                                 + data->r * data->r);
    return fabsf(accel_mag - 9.80665f) <= 1.4f && gyro_mag <= 0.08f;
}

static bool send_payload(uint8_t type, const uint8_t *payload, uint8_t length)
{
    uint8_t frame[LORA_PROTOCOL_MAX_FRAME];
    const size_t frame_length = lora_protocol_build(
        type, sequence++, HAL_GetTick(), payload, length, frame, sizeof(frame));
    if (frame_length == 0U) return false;
    for (uint32_t retry = 0U; retry < 5U; ++retry) {
        if (huart1.gState == HAL_UART_STATE_READY) {
            return HAL_UART_Transmit(&huart1, frame, (uint16_t)frame_length, 50U) == HAL_OK;
        }
        HAL_Delay(1U);
    }
    return false;
}

static bool send_keepalive(void)
{
    const dart_data_t *data = dart_data_get();
    const uint8_t payload[6] = {
        imu_gyro_bias_valid() ? 1U : 0U,
        data == NULL ? (uint8_t)PHASE_IDLE : (uint8_t)data->phase,
        (uint8_t)(HAL_GetTick() & 0xFFU),
        (uint8_t)(HAL_GetTick() >> 8U),
        (uint8_t)(HAL_GetTick() >> 16U),
        (uint8_t)(HAL_GetTick() >> 24U)
    };
    return send_payload(LORA_MSG_KEEPALIVE, payload, sizeof(payload));
}

static bool send_flight_telemetry(const dart_data_t *data)
{
    uint16_t servos[SERVO_COUNT] = {0U};
    uint8_t payload[44] = {0U};
    servo_get_pulse_us(servos);
    payload[0] = (uint8_t)data->phase;
    payload[1] = (data->ref_valid ? 0x01U : 0U)
               | (imu_gyro_bias_valid() ? 0x02U : 0U)
               | (data->impact_detected ? 0x04U : 0U)
               | (data->ballistic_valid ? TELEMETRY_FLAG_VELOCITY_DIRECTION : 0U);
    /* 当前没有空速/GPS等速度传感器，speed 只能是控制模型估计值。 */
    if (data->phase >= PHASE_LAUNCH && data->phase < PHASE_END
        && !telemetry_is_stationary(data)) {
        payload[1] |= TELEMETRY_FLAG_SPEED_ESTIMATED;
    }
    if (data->ballistic_valid) {
        /* 这两个字段原本预留给视觉坐标；速度方向比未发送的视觉坐标更能
           帮助地面站区分三轴运动，旧接收端仍可按 cx/cy 读取而不破坏帧长。 */
        const int16_t velocity_yaw = scaled_i16(data->velocity_yaw_rad, 1000.0f);
        const int16_t velocity_pitch = scaled_i16(data->velocity_pitch_rad, 1000.0f);
        payload[2] = (uint8_t)(velocity_yaw & 0xFF);
        payload[3] = (uint8_t)((uint16_t)velocity_yaw >> 8);
        payload[4] = (uint8_t)(velocity_pitch & 0xFF);
        payload[5] = (uint8_t)((uint16_t)velocity_pitch >> 8);
    }
    const int16_t rates[] = {
        scaled_i16(data->p, 1000.0f), scaled_i16(data->q, 1000.0f), scaled_i16(data->r, 1000.0f),
        scaled_i16(data->p_accel, 100.0f), scaled_i16(data->q_accel, 100.0f), scaled_i16(data->r_accel, 100.0f),
        scaled_i16(data->roll, 1000.0f), scaled_i16(data->pitch, 1000.0f), scaled_i16(data->yaw, 1000.0f),
        scaled_i16(data->ax, 100.0f), scaled_i16(data->ay, 100.0f), scaled_i16(data->az, 100.0f)
    };
    for (uint32_t i = 0U; i < 3U; ++i) {
        payload[6U + i * 2U] = (uint8_t)(rates[i] & 0xFF);
        payload[7U + i * 2U] = (uint8_t)((uint16_t)rates[i] >> 8U);
        payload[12U + i * 2U] = (uint8_t)(rates[3U + i] & 0xFF);
        payload[13U + i * 2U] = (uint8_t)((uint16_t)rates[3U + i] >> 8U);
        payload[18U + i * 2U] = (uint8_t)(rates[6U + i] & 0xFF);
        payload[19U + i * 2U] = (uint8_t)((uint16_t)rates[6U + i] >> 8U);
        payload[24U + i * 2U] = (uint8_t)(rates[9U + i] & 0xFF);
        payload[25U + i * 2U] = (uint8_t)((uint16_t)rates[9U + i] >> 8U);
    }
    for (uint32_t i = 0U; i < SERVO_COUNT; ++i) {
        payload[30U + i * 2U] = (uint8_t)(servos[i] & 0xFFU);
        payload[31U + i * 2U] = (uint8_t)(servos[i] >> 8U);
    }
    const uint16_t tgo = scaled_u16(data->tgo_s, 100.0f);
    const uint16_t flight_time = scaled_u16(data->flight_time_s, 100.0f);
    /* 静止时不发送模型下限，避免上位机把 5 m/s 误认为真实速度。 */
    const uint16_t speed = telemetry_is_stationary(data)
        ? 0U : scaled_u16(data->V_est, 100.0f);
    payload[38] = (uint8_t)tgo; payload[39] = (uint8_t)(tgo >> 8U);
    payload[40] = (uint8_t)flight_time; payload[41] = (uint8_t)(flight_time >> 8U);
    payload[42] = (uint8_t)speed; payload[43] = (uint8_t)(speed >> 8U);
    return send_payload(LORA_MSG_TELEMETRY, payload, sizeof(payload));
}

void lora_telemetry_init(void)
{
    sequence = 0U;
    next_keepalive_ms = 0U;
    next_telemetry_ms = 0U;
    pause_until_ms = 0U;
}

void lora_telemetry_pause(void)
{
    pause_until_ms = HAL_GetTick() + 500U;
}

void lora_telemetry_process(void)
{
    const uint32_t now = HAL_GetTick();
    if (!deadline_reached(now, pause_until_ms)) return;
    if (deadline_reached(now, next_keepalive_ms)) {
        if (send_keepalive()) next_keepalive_ms = now + KEEPALIVE_PERIOD_MS;
        else next_keepalive_ms = now + 50U;
    }

    const dart_data_t *data = dart_data_get();
    if (data == NULL || !deadline_reached(now, next_telemetry_ms)) return;
    imu_log_info_t log_info;
    imu_log_get_info(&log_info);
    const uint32_t period = log_info.state == IMU_LOG_RECORDING
                          || log_info.state == IMU_LOG_FINALIZING
                          ? LOGGING_TELEMETRY_PERIOD_MS : TELEMETRY_PERIOD_MS;
    next_telemetry_ms = now + (send_flight_telemetry(data) ? period : 50U);
}
