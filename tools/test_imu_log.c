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
static int program_polls;
static const uint16_t test_pulses[4] = {1100U, 1200U, 1300U, 1400U};

uint32_t HAL_GetTick(void) { return tick_ms; }
void servo_get_pulse_us(uint16_t pulse_out[4])
{
    memcpy(pulse_out, test_pulses, sizeof(test_pulses));
}
bool external_flash_init(void) { return true; }

bool external_flash_read(uint32_t address, void *data, uint32_t length)
{
    if (address + length > TEST_FLASH_SIZE || erase_polls != 0 || program_polls != 0) return false;
    memcpy(data, flash_memory + address, length);
    return true;
}

bool external_flash_write(uint32_t address, const void *data, uint32_t length)
{
    if (address + length > TEST_FLASH_SIZE || erase_polls != 0 || program_polls != 0) return false;
    const uint8_t *source = data;
    for (uint32_t i = 0; i < length; ++i) {
        assert((flash_memory[address + i] & source[i]) == source[i]);
        flash_memory[address + i] = source[i];
    }
    return true;
}

bool external_flash_write_page_async(uint32_t address, const void *data, uint32_t length)
{
    if (data == NULL || length == 0U || address + length > TEST_FLASH_SIZE
        || address % 256U + length > 256U
        || erase_polls != 0 || program_polls != 0) return false;
    const uint8_t *source = data;
    for (uint32_t i = 0; i < length; ++i) {
        assert((flash_memory[address + i] & source[i]) == source[i]);
        flash_memory[address + i] = source[i];
    }
    /* 页数据在命令期间即进入 Flash 缓存，随后用若干次轮询模拟写周期。 */
    /* W25Q 页编程最长约 3 ms；下一次 5 ms 轮询时应已完成。 */
    program_polls = 1;
    return true;
}

bool external_flash_erase_sector_async(uint32_t address)
{
    if (address % TEST_SECTOR_SIZE != 0 || address >= TEST_FLASH_SIZE
        || erase_polls != 0 || program_polls != 0) return false;
    pending_erase = address;
    erase_polls = 3;
    return true;
}

bool external_flash_get_busy(bool *busy)
{
    if (erase_polls > 0 && --erase_polls == 0) {
        memset(flash_memory + pending_erase, 0xFF, TEST_SECTOR_SIZE);
    }
    if (erase_polls == 0 && program_polls > 0) --program_polls;
    *busy = erase_polls != 0 || program_polls != 0;
    return true;
}

static void flash_finish_pending_program(void)
{
    /* 模拟板子掉电后 Flash 仍在完成页编程，重新上电时 WIP 才归零。 */
    bool busy;
    while (program_polls > 0) {
        assert(external_flash_get_busy(&busy));
    }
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
    data.p_cmd = 1.25f;
    data.q_cmd = -2.5f;
    data.r_cmd = 0.5f;
    data.p_cmd_base = 0.25f;
    data.q_cmd_base = -0.5f;
    data.r_cmd_base = 0.75f;
    data.vision_cx = 123;
    data.vision_cy = -45;
    data.vision_vx_px_s = -321;
    data.vision_vy_px_s = 654;
    data.vision_radius_px = 17U;
    data.vision_area_px = 900U;
    data.vision_distance_dm = 125U;
    data.vision_capture_time_ms = 4321U;
    data.vision_frame_id = 77U;
    data.vision_confidence = 88U;
    data.vision_flags = 0x80U;
    data.vision_state = 0x0FU;
    data.vision_age_ms = 50U;
    data.los_yaw = 0.125f;
    data.los_pitch = -0.25f;
    data.los_yaw_rate = 0.5f;
    data.los_pitch_rate = -0.75f;
    data.tgo_s = 1.5f;
    data.flight_time_s = 1.25f;
    data.vision_fps = 20.5f;
    data.control_flags = 0x03U;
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
    assert(info.state == IMU_LOG_READY && info.record_count == 44U);
    assert(info.record_size == 128U && info.capacity_records == 64U);
    uint8_t full_record[128];
    assert(imu_log_read(0U, full_record, 40U));
    assert(imu_log_read(40U, full_record + 40U, 88U));
    imu_log_record_t restored;
    memcpy(&restored, full_record, sizeof(restored));
    assert(restored.raw_sensor[0] == 1234 && restored.raw_sensor[6] == 128);
    assert(restored.sample_sequence == restored.timestamp_ms / 5U);
    assert(restored.crc16 == lora_protocol_crc16(full_record, 126U));
    assert(restored.p_cmd_mrad_s == 1250 && restored.q_cmd_mrad_s == -2500
           && restored.r_cmd_mrad_s == 500);
    assert(restored.p_base_cmd_mrad_s == 250 && restored.q_base_cmd_mrad_s == -500
           && restored.r_base_cmd_mrad_s == 750);
    assert(restored.servo_pulse_us[0] == 1100U && restored.servo_pulse_us[3] == 1400U);
    assert(restored.vision_cx == 123 && restored.vision_cy == -45
           && restored.vision_vx_px_s == -321 && restored.vision_vy_px_s == 654);
    assert(restored.vision_radius_px == 17U && restored.vision_area_px == 900U
           && restored.vision_distance_dm == 125U);
    assert(restored.vision_capture_time_ms == 4321U && restored.vision_frame_id == 77U
           && restored.vision_confidence == 88U && restored.vision_flags == 0x80U);
    assert(restored.vision_state == 0x0FU && restored.vision_age_ms == 50U);
    assert(restored.los_yaw_mrad == 125 && restored.los_pitch_mrad == -250
           && restored.los_yaw_rate_mrad_s == 500
           && restored.los_pitch_rate_mrad_s == -750);
    assert(restored.tgo_cs == 150 && restored.flight_time_cs == 125
           && restored.vision_fps_tenths == 205 && restored.control_flags == 0x03U);
    assert(timestamp_at(0U) == first_last_tick - 43U * 5U
           && timestamp_at(43U) == first_last_tick);

    imu_log_init();
    imu_log_get_info(&info);
    assert(info.record_count == 44U && timestamp_at(0U) == 1285U);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(302U);
    const uint32_t second_last_tick = tick_ms;
    flash_finish_pending_program();
    imu_log_init();
    imu_log_get_info(&info);
    /* 掉电前尚在 RAM 的末尾两帧不能伪装成已经持久化。 */
    assert(info.state == IMU_LOG_READY && info.record_count == 46U);
    assert(timestamp_at(0U) == second_last_tick - 45U * 5U
           && timestamp_at(45U) == second_last_tick);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(600U);
    const uint32_t third_last_tick = tick_ms;
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 56U);
    assert(timestamp_at(0U) == third_last_tick - 55U * 5U
           && timestamp_at(55U) == third_last_tick);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(8U);
    const uint32_t fourth_last_tick = tick_ms;
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 8U && timestamp_at(7U) == fourth_last_tick);

    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    /* v4 日志使用 12 KB RAM 缓冲，完整缓冲可异步写完。 */
    dart_data_t data = {0};
    data.phase = PHASE_GUIDE;
    for (uint32_t i = 0U; i < 128U; ++i) {
        tick_ms += 5U;
        data.sample_timestamp_ms = tick_ms;
        imu_log_capture(&data);
        imu_log_process();
    }
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 64U && info.record_size == 128U);

    /* 多次发射应接着旧记录写；写满后才按扇区覆盖最旧记录，并支持掉电扫描恢复。 */
    memset(flash_memory, 0xFF, sizeof(flash_memory));
    tick_ms = 0U;
    imu_log_init();
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(10U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_READY && info.record_count == 10U);
    const uint16_t append_generation = info.generation;
    const uint32_t append_first_tick = timestamp_at(0U);
    assert(append_first_tick == 5U);

    imu_log_init();
    imu_log_get_info(&info);
    assert(info.record_count == 10U);
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    const uint32_t second_batch_last = tick_ms + 5U * 5U;
    capture_samples(5U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 15U && info.generation == append_generation);
    assert(timestamp_at(0U) == append_first_tick
           && timestamp_at(14U) == second_batch_last);

    /* 追加途中掉电：正在页写队列中的最后一帧不会伪装为已持久化。 */
    imu_log_init();
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    const uint32_t third_batch_last = tick_ms + 5U * 8U;
    capture_samples(8U);
    flash_finish_pending_program();
    imu_log_init();
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_READY && info.record_count == 22U);
    assert(timestamp_at(0U) == append_first_tick
           && timestamp_at(21U) == third_batch_last - 5U);

    /* 22 + 70 > 64：日志写满后丢弃的是最旧扇区，而不是清空整份旧日志。 */
    const uint32_t ring_batch_start = tick_ms;
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(70U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 60U);
    assert(timestamp_at(0U) == ring_batch_start + 11U * 5U
           && timestamp_at(59U) == ring_batch_start + 70U * 5U);
    imu_log_init();
    imu_log_get_info(&info);
    assert(info.record_count == 60U
           && timestamp_at(0U) == ring_batch_start + 11U * 5U);

    /* 满状态继续追加：覆盖下一个最旧扇区，最新记录仍接在末尾。 */
    const uint32_t tail_batch_last = tick_ms + 5U * 5U;
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(5U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 33U);
    assert(timestamp_at(0U) == ring_batch_start + 43U * 5U
           && timestamp_at(32U) == tail_batch_last);

    /* 真实重启会把 HAL 毫秒计数归零；续写时间轴仍须接在旧记录之后。 */
    tick_ms = 0U;
    imu_log_init();
    imu_log_get_info(&info);
    assert(info.record_count == 33U && timestamp_at(32U) == tail_batch_last);
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(3U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.record_count == 36U);
    assert(timestamp_at(33U) == tail_batch_last + 5U
           && timestamp_at(35U) == tail_batch_last + 15U);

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
    assert(!imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    assert(!imu_log_start(100U));

    /* 记录中的日志不允许清空；提交完成后异步擦除整个日志区。 */
    assert(imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(8U);
    assert(!imu_log_clear());
    finish_log();
    assert(imu_log_clear());
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_CLEARING && info.clear_progress_sectors == 0U);
    assert(!imu_log_start(IMU_LOG_SAMPLE_RATE_HZ));
    assert(!imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    for (uint32_t poll = 0U; poll < 64U && info.state == IMU_LOG_CLEARING; ++poll) {
        tick_ms += 5U;
        imu_log_process();
        imu_log_get_info(&info);
    }
    assert(info.state == IMU_LOG_IDLE && info.record_count == 0U && info.data_bytes == 0U);
    assert(info.clear_progress_sectors == IMU_LOG_REGION_SIZE / TEST_SECTOR_SIZE);
    uint8_t blank_sector[TEST_SECTOR_SIZE];
    memset(blank_sector, 0xFF, sizeof(blank_sector));
    for (uint32_t sector = 0U; sector < IMU_LOG_REGION_SIZE / TEST_SECTOR_SIZE; ++sector) {
        assert(memcmp(flash_memory + IMU_LOG_BASE_ADDRESS + sector * TEST_SECTOR_SIZE,
                      blank_sector, sizeof(blank_sector)) == 0);
    }
    /* 清空完成后仍能开启全新会话，不从旧记录继续写。 */
    assert(imu_log_resume(IMU_LOG_SAMPLE_RATE_HZ));
    capture_samples(3U);
    finish_log();
    imu_log_get_info(&info);
    assert(info.state == IMU_LOG_READY && info.record_count == 3U && info.record_size == 128U);
    puts("IMU circular log tests passed");
    return 0;
}
