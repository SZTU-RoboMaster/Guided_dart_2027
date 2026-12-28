/* 用缩小的日志区模拟扇区跨越、循环覆盖、重启和旧数据隔离。 */
#include "imu_log.h"
#include "lora_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define TEST_FLASH_SIZE 0x90000U
#define TEST_SECTOR_SIZE 0x1000U

static uint8_t flash_memory[TEST_FLASH_SIZE];
static uint32_t tick_ms;
static uint32_t pending_erase;
static int erase_polls;

uint32_t HAL_GetTick(void) { return tick_ms; }
bool external_flash_init(void) { return true; }

bool external_flash_read(uint32_t address, void *data, uint32_t length)
{
    if (address + length > TEST_FLASH_SIZE || erase_polls != 0) return false;
    memcpy(data, flash_memory + address, length);
    return true;
}

bool external_flash_write(uint32_t address, const void *data, uint32_t length)
{
    if (address + length > TEST_FLASH_SIZE || erase_polls != 0) return false;
    const uint8_t *source = data;
    for (uint32_t i = 0; i < length; ++i) {
        assert((flash_memory[address + i] & source[i]) == source[i]);
        flash_memory[address + i] = source[i];
    }
    return true;
}

bool external_flash_erase_sector_async(uint32_t address)
{
    if (address % TEST_SECTOR_SIZE != 0 || address >= TEST_FLASH_SIZE
        || erase_polls != 0) return false;
    pending_erase = address;
    erase_polls = 3;
    return true;
}

bool external_flash_get_busy(bool *busy)
{
    if (erase_polls > 0 && --erase_polls == 0) {
        memset(flash_memory + pending_erase, 0xFF, TEST_SECTOR_SIZE);
    }
    *busy = erase_polls != 0;
    return true;
}

bool external_flash_wait_ready(void)
{
    bool busy;
    do {
        if (!external_flash_get_busy(&busy)) return false;
    } while (busy);
    return true;
}

bool external_flash_erase_sector(uint32_t address)
{
    return external_flash_erase_sector_async(address) && external_flash_wait_ready();
}

static void capture_samples(uint32_t count)
{
    dart_data_t data = {0};
    data.phase = PHASE_END;
    data.az = -9.80665f;
    for (uint32_t i = 0; i < count; ++i) {
        tick_ms += 5U;
        data.sample_timestamp_ms = tick_ms;
        data.sample_sequence = tick_ms / 5U;
        data.raw_sensor[0] = 1234;
        data.raw_sensor[6] = 128;
        imu_log_capture(&data);
        imu_log_process();
    }
}

static void finish_log(void)
{
    imu_log_info_t info;
    assert(imu_log_stop());
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_FINALIZING);
    for (uint32_t i = 0U; i < 512U; ++i) {
        tick_ms += 5U;
        imu_log_process();
        imu_log_get_info(&info);
        if (info.state == IMU_LOG_READY) return;
        assert(info.state == IMU_LOG_FINALIZING);
    }
    assert(false && "日志异步提交超时");
}

static uint32_t timestamp_at(uint32_t offset)
{
    uint8_t bytes[4];
    assert(imu_log_read(offset * IMU_LOG_RECORD_SIZE, bytes, sizeof(bytes)));
    uint32_t timestamp;
    memcpy(&timestamp, bytes, sizeof(timestamp));
    return timestamp;
}

int main(void)
{
    memset(flash_memory, 0xFF, sizeof(flash_memory));
    imu_log_init();
    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(300U);
    const uint32_t first_last_tick = tick_ms;
    finish_log();
    imu_log_info_t info;
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_READY && info.record_count == 108U);
    assert(info.record_size == 64U);
    uint8_t full_record[64];
    assert(imu_log_read(0U, full_record, 40U));
    assert(imu_log_read(40U, full_record + 40U, 24U));
    imu_log_record_t restored;
    memcpy(&restored, full_record, sizeof(restored));
    assert(restored.raw_sensor[0] == 1234 && restored.raw_sensor[6] == 128);
    assert(restored.sample_sequence == restored.timestamp_ms / 5U);
    assert(restored.crc16 == lora_protocol_crc16(full_record, 62U));
    assert(timestamp_at(0U) == first_last_tick - 107U * 5U
           && timestamp_at(107U) == first_last_tick);

    imu_log_init();
    imu_log_get_info(&info);
    assert(info.record_count == 108U && timestamp_at(0U) == 965U);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(302U);
    const uint32_t second_last_tick = tick_ms;
    imu_log_init();
    imu_log_get_info(&info);
    /* 掉电前尚在 RAM 的末尾两帧不能伪装成已经持久化。 */
    assert(info.state == IMU_LOG_READY && info.record_count == 108U);
    assert(timestamp_at(0U) == second_last_tick - 109U * 5U
           && timestamp_at(107U) == second_last_tick - 2U * 5U);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(600U);
    const uint32_t third_last_tick = tick_ms;
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 88U);
    assert(timestamp_at(0U) == third_last_tick - 87U * 5U
           && timestamp_at(87U) == third_last_tick);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(8U);
    const uint32_t fourth_last_tick = tick_ms;
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 8U && timestamp_at(7U) == fourth_last_tick);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    /* 日志加宽后仍只使用 8 KB RAM，完整缓冲可异步写完。 */
    dart_data_t data = {0};
    data.phase = PHASE_GUIDE;
    for (uint32_t i = 0U; i < 128U; ++i) {
        tick_ms += 5U;
        data.sample_timestamp_ms = tick_ms;
        imu_log_capture(&data);
    }
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 128U);

    /* 模拟旧版格式留下的 V2 日志，重启后必须仍按 32 字节读取且不擦除。 */
    memset(flash_memory, 0xFF, sizeof(flash_memory));
    const uint32_t legacy_header[] = {0x474F4C49U, 0x00200002U, 200U, 1U, 32U, 1U, 0xA55AA55AU};
    memcpy(flash_memory + 0x80000U, legacy_header, sizeof(legacy_header));
    uint8_t legacy_record[32] = {0};
    legacy_record[0] = 123U;
    const uint16_t legacy_crc = lora_protocol_crc16(legacy_record, 30U);
    memcpy(legacy_record + 30U, &legacy_crc, sizeof(legacy_crc));
    memcpy(flash_memory + 0x81000U, legacy_record, sizeof(legacy_record));
    imu_log_init();
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_READY && info.record_size == 32U && info.data_bytes == 32U);
    uint8_t legacy_readback[32];
    assert(imu_log_read(0U, legacy_readback, sizeof(legacy_readback)));
    assert(memcmp(legacy_record, legacy_readback, sizeof(legacy_record)) == 0);
    assert(!imu_log_start(100U));
    puts("IMU circular log tests passed");
    return 0;
}
