#ifndef IMU_LOG_H__
#define IMU_LOG_H__

#include <stdbool.h>
#include <stdint.h>

#include "dart_data.h"

/* 完整飞行日志固定写入外挂 Flash 的独立区域。v4 起同时记录 IMU、
 * 控制指令、舵机输出、视觉快照和冲击状态。 */
#define IMU_LOG_RECORD_SIZE 128U
#define IMU_LOG_SAMPLE_RATE_HZ 200U
#define IMU_LOG_MAX_READ_LENGTH 2048U
#define IMU_LOG_BASE_ADDRESS 0x080000UL
#ifndef IMU_LOG_REGION_SIZE
#define IMU_LOG_REGION_SIZE 0x800000UL
#endif

typedef enum {
    IMU_LOG_IDLE = 0U,
    IMU_LOG_RECORDING = 1U,
    IMU_LOG_READY = 2U,
    IMU_LOG_ERROR = 3U,
    IMU_LOG_FINALIZING = 4U,
    IMU_LOG_CLEARING = 5U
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
    /* 以下为 v4 追加字段，v3 旧记录仍按 64 字节兼容读取。 */
    int16_t p_cmd_mrad_s;
    int16_t q_cmd_mrad_s;
    int16_t r_cmd_mrad_s;
    int16_t p_base_cmd_mrad_s;
    int16_t q_base_cmd_mrad_s;
    int16_t r_base_cmd_mrad_s;
    uint16_t servo_pulse_us[4];
    int16_t vision_cx;
    int16_t vision_cy;
    int16_t vision_vx_px_s;
    int16_t vision_vy_px_s;
    uint16_t vision_radius_px;
    uint16_t vision_area_px;
    uint16_t vision_distance_dm;
    uint16_t vision_capture_time_ms;
    uint8_t vision_frame_id;
    uint8_t vision_confidence;
    uint8_t vision_flags;
    uint8_t vision_state;
    uint16_t vision_age_ms;
    int16_t los_yaw_mrad;
    int16_t los_pitch_mrad;
    int16_t los_yaw_rate_mrad_s;
    int16_t los_pitch_rate_mrad_s;
    int16_t tgo_cs;
    uint16_t flight_time_cs;
    int16_t vision_fps_tenths;
    uint8_t control_flags;
    uint8_t reserved[7];
    uint16_t crc16;
} __attribute__((packed)) imu_log_record_t;

typedef struct {
    imu_log_state_t state;
    uint16_t sample_rate_hz;
    uint16_t record_size;
    uint32_t capacity_records;
    uint32_t record_count;
    uint32_t data_bytes;
    uint16_t generation;
    uint32_t clear_progress_sectors;
} imu_log_info_t;

void imu_log_init(void);
bool imu_log_start(uint16_t sample_rate_hz);
/* 在已提交日志后继续追加；没有旧日志时新建，旧格式日志则保持只读。 */
bool imu_log_resume(uint16_t sample_rate_hz);
bool imu_log_stop(void);
/* 异步清空整个日志区；记录中或提交中拒绝，完成后状态回到 IDLE。 */
bool imu_log_clear(void);
void imu_log_capture(const dart_data_t *data);
void imu_log_process(void);
void imu_log_get_info(imu_log_info_t *info);
bool imu_log_read(uint32_t offset, uint8_t *data, uint32_t length);

#endif /* IMU_LOG_H__ */
