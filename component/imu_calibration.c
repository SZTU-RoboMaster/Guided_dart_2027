#include "imu_calibration.h"
#include "external_flash.h"
#include "imu.h"
#include <stddef.h>
#include <stdint.h>

/* 参数区位于 OTA 槽位和活动槽位元数据之后，不与镜像擦除范围重叠。 */
#define IMU_CALIBRATION_ADDRESS 0x050000UL
#define IMU_CALIBRATION_MAGIC 0x43414C31UL
#define IMU_CALIBRATION_COMMIT 0xA55AA55AUL

typedef struct {
    uint32_t magic;
    float gyro_bias_x;
    float gyro_bias_y;
    float gyro_bias_z;
    uint32_t crc32;
    uint32_t commit;
} imu_calibration_record_t;

static uint32_t crc32(const uint8_t *data, uint32_t length)
{
    uint32_t value = 0xFFFFFFFFUL;
    for (uint32_t i = 0U; i < length; ++i) {
        value ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            value = (value & 1U) != 0U
                ? (value >> 1U) ^ 0xEDB88320UL
                : value >> 1U;
        }
    }
    return value ^ 0xFFFFFFFFUL;
}

static bool record_valid(const imu_calibration_record_t *record)
{
    return record->magic == IMU_CALIBRATION_MAGIC
        && record->commit == IMU_CALIBRATION_COMMIT
        && record->crc32 == crc32((const uint8_t *)record,
                                  (uint32_t)offsetof(imu_calibration_record_t, crc32));
}

bool imu_calibration_load(void)
{
    imu_calibration_record_t record;
    if (!external_flash_read(IMU_CALIBRATION_ADDRESS, &record, sizeof(record))
        || !record_valid(&record)) {
        return false;
    }
    imu_set_gyro_bias(record.gyro_bias_x, record.gyro_bias_y, record.gyro_bias_z);
    return true;
}

bool imu_calibration_run_and_save(void)
{
    /* 该函数只在 IDLE/ARMED 阶段由 LoRa 命令调用，阻塞采样期间不允许飞行。 */
    imu_calibrate_gyro_bias();
    if (!imu_gyro_bias_valid()) return false;

    imu_calibration_record_t record = {0};
    imu_get_gyro_bias(&record.gyro_bias_x, &record.gyro_bias_y, &record.gyro_bias_z);
    record.magic = IMU_CALIBRATION_MAGIC;
    record.commit = IMU_CALIBRATION_COMMIT;
    record.crc32 = crc32((const uint8_t *)&record,
                         (uint32_t)offsetof(imu_calibration_record_t, crc32));
    return external_flash_erase_sector(IMU_CALIBRATION_ADDRESS)
        && external_flash_write(IMU_CALIBRATION_ADDRESS, &record, sizeof(record));
}
