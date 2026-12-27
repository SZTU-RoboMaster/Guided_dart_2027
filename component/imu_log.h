#ifndef IMU_LOG_H__
#define IMU_LOG_H__

#include <stdbool.h>
#include <stdint.h>

#include "dart_data.h"

/* 原始 IMU 日志固定写入外挂 Flash 的独立区域，不与 OTA 槽位重叠。 */
#define IMU_LOG_RECORD_SIZE 64U
#define IMU_LOG_SAMPLE_RATE_HZ 200U

typedef enum {
    IMU_LOG_IDLE = 0U,
    IMU_LOG_RECORDING = 1U,
    IMU_LOG_READY = 2U,
    IMU_LOG_ERROR = 3U,
    IMU_LOG_FINALIZING = 4U
} imu_log_state_t;

typedef struct {
    uint32_t timestamp_ms;
    int16_t ax_cms2;
    int16_t ay_cms2;
    int16_t az_cms2;
    int16_t p_mrad_s;
    int16_t q_mrad_s;
    int16_t r_mrad_s;
    int16_t roll_mrad;
    int16_t pitch_mrad;
    int16_t yaw_mrad;
    int16_t velocity_yaw_mrad;
    int16_t velocity_pitch_mrad;
    uint16_t speed_cms;
    uint8_t phase;
    uint8_t flags;
    uint32_t sample_sequence;
    uint32_t sample_timestamp_ms;
    int16_t raw_sensor[7];
    uint32_t imu_read_failures;
    uint32_t control_overruns;
    uint16_t sample_flags;
    uint16_t crc16;
} __attribute__((packed)) imu_log_record_t;

typedef struct {
    imu_log_state_t state;
    uint16_t sample_rate_hz;
    uint16_t record_size;
    uint32_t record_count;
    uint32_t data_bytes;
} imu_log_info_t;

void imu_log_init(void);
bool imu_log_start(uint16_t sample_rate_hz);
bool imu_log_stop(void);
void imu_log_capture(const dart_data_t *data);
void imu_log_process(void);
void imu_log_get_info(imu_log_info_t *info);
bool imu_log_read(uint32_t offset, uint8_t *data, uint8_t length);

#endif /* IMU_LOG_H__ */
