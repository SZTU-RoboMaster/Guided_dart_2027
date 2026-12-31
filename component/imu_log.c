#include "imu_log.h"

#include "external_flash.h"
#include "lora_protocol.h"
#include "servo.h"
#include "main.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define IMU_LOG_MAGIC 0x474F4C49UL
#define IMU_LOG_VERSION 4U
#define IMU_LOG_DATA_ADDRESS (IMU_LOG_BASE_ADDRESS + 0x1000UL)
#define IMU_LOG_SECTOR_SIZE 0x1000UL
/* 96 条 × 128 字节 = 12 KB，可覆盖从 200 Hz 采样到最坏 400 ms 扇区擦除的时间。 */
#define IMU_LOG_BUFFER_RECORDS 96U
#define IMU_LOG_BATCH_RECORDS (256U / IMU_LOG_RECORD_SIZE)
#define IMU_LOG_MAX_RECORDS ((IMU_LOG_REGION_SIZE - 0x1000UL) / IMU_LOG_RECORD_SIZE)
#define IMU_LOG_SECTOR_RECORDS (IMU_LOG_SECTOR_SIZE / IMU_LOG_RECORD_SIZE)
#define IMU_LOG_REGION_SECTORS (IMU_LOG_REGION_SIZE / IMU_LOG_SECTOR_SIZE)
#define IMU_LOG_ERASE_TIMEOUT_MS   500U
#define IMU_LOG_PROGRAM_TIMEOUT_MS  20U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint16_t sample_rate_hz;
    uint16_t reserved;
    uint32_t record_count;
    uint32_t data_bytes;
    uint32_t crc32_placeholder;
    uint32_t commit;
} __attribute__((packed)) imu_log_header_t;

_Static_assert(sizeof(imu_log_record_t) == IMU_LOG_RECORD_SIZE,
               "完整飞行日志记录长度必须保持 128 字节");
_Static_assert(offsetof(imu_log_record_t, crc16) == IMU_LOG_RECORD_SIZE - 2U,
               "CRC16 必须是飞行日志记录的最后两个字节");

#define IMU_LOG_COMMIT 0xA55AA55AUL

static imu_log_state_t state;
static uint16_t sample_rate_hz;
/* 旧格式日志只读，新采集始终写入 128 字节记录。 */
static uint16_t stored_record_size = IMU_LOG_RECORD_SIZE;
static uint32_t stored_capacity = IMU_LOG_MAX_RECORDS;
static uint32_t record_count;
static uint32_t write_index;
static uint16_t session_generation;
static imu_log_record_t buffer[IMU_LOG_BUFFER_RECORDS];
static uint16_t buffer_count;
static bool erase_pending;
static bool header_pending;
static bool program_pending;
static uint32_t io_start_ms;
static bool sector_ready;
static uint8_t finish_step;
static uint32_t timestamp_anchor;
static uint32_t timestamp_offset;
static bool timestamp_anchor_pending;
static uint32_t clear_next_sector;
static uint32_t clear_progress_sectors;

static int16_t scaled_i16(float value, float scale)
{
    const float scaled = value * scale;
    if (scaled > 32767.0f) return INT16_MAX;
    if (scaled < -32768.0f) return INT16_MIN;
    return (int16_t)scaled;
}

static uint16_t scaled_u16(float value, float scale)
{
    if (!(value > 0.0f)) return 0U;
    const float scaled = value * scale;
    return scaled >= 65535.0f ? UINT16_MAX : (uint16_t)scaled;
}

static bool write_header_start(void)
{
    const imu_log_header_t header = {
        IMU_LOG_MAGIC, IMU_LOG_VERSION, IMU_LOG_RECORD_SIZE, sample_rate_hz,
        session_generation, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX
    };
    return external_flash_write_page_async(IMU_LOG_BASE_ADDRESS, &header, sizeof(header));
}

static bool write_header_finish_step(uint8_t step)
{
    const uint32_t offsets[4] = {
        offsetof(imu_log_header_t, record_count),
        offsetof(imu_log_header_t, data_bytes),
        offsetof(imu_log_header_t, crc32_placeholder),
        offsetof(imu_log_header_t, commit)
    };
    const uint32_t values[4] = {
        record_count, record_count * IMU_LOG_RECORD_SIZE, write_index, IMU_LOG_COMMIT
    };
    /* 提交标志最后写入；每轮主循环只编程一个字段，避免连续页写占用控制周期。 */
    return step < 4U && external_flash_write_page_async(IMU_LOG_BASE_ADDRESS + offsets[step],
                                                        &values[step], sizeof(values[step]));
}

static uint32_t scan_record_count(uint32_t limit, bool tagged)
{
    /* 每次只扫描 4 条，避免扩大后的记录让启动扫描占用过多栈空间。 */
    uint8_t records[4U * IMU_LOG_RECORD_SIZE];
    uint32_t boundary = 0U;
    uint32_t previous_tick = 0U;
    uint32_t first_invalid = limit;
    uint32_t resumed_valid = limit;
    bool previous_valid = false;
    for (uint32_t count = 0U; count < limit; count += 4U) {
        const uint32_t batch = limit - count < 4U ? limit - count : 4U;
        if (!external_flash_read(IMU_LOG_DATA_ADDRESS + count * stored_record_size,
                                 records, batch * stored_record_size)) return 0U;
        for (uint32_t i = 0U; i < batch; ++i) {
            const uint32_t index = count + i;
            const uint8_t *record = records + i * stored_record_size;
            uint32_t timestamp;
            uint16_t expected;
            memcpy(&timestamp, record, sizeof(timestamp));
            memcpy(&expected, record + stored_record_size - 2U, sizeof(expected));
            const uint16_t crc = lora_protocol_crc16(record, stored_record_size - 2U);
            const uint16_t generation = (uint16_t)(record[28] >> 4U)
                                      | ((uint16_t)(record[29] >> 3U) << 4U);
            const bool valid = expected == crc
                            && (!tagged || generation == session_generation);
            if (!valid) {
                if (first_invalid == limit) first_invalid = index;
                previous_valid = false;
                continue;
            }
            if (first_invalid != limit && resumed_valid == limit) resumed_valid = index;
            if (previous_valid && timestamp - previous_tick > 0x80000000UL) {
                boundary = index;
            }
            previous_tick = timestamp;
            previous_valid = true;
        }
    }
    if (first_invalid != limit) {
        write_index = first_invalid;
        return resumed_valid == limit ? first_invalid
                                      : limit - resumed_valid + first_invalid;
    }
    write_index = boundary;
    return limit;
}

static bool flush_buffer(void)
{
    if (buffer_count == 0U) return true;
    const uint32_t address = IMU_LOG_DATA_ADDRESS + write_index * IMU_LOG_RECORD_SIZE;
    const uint32_t sector_room = IMU_LOG_SECTOR_RECORDS
                               - write_index % IMU_LOG_SECTOR_RECORDS;
    const uint32_t page_room = (256U - (address % 256U)) / IMU_LOG_RECORD_SIZE;
    uint32_t count = buffer_count;
    if (count > IMU_LOG_BATCH_RECORDS) count = IMU_LOG_BATCH_RECORDS;
    if (count > sector_room) count = sector_room;
    if (count > page_room) count = page_room;
    const uint32_t length = count * IMU_LOG_RECORD_SIZE;
    if (!external_flash_write_page_async(address, buffer, length)) return false;
    program_pending = true;
    io_start_ms = HAL_GetTick();
    record_count = record_count + count > IMU_LOG_MAX_RECORDS
                 ? IMU_LOG_MAX_RECORDS : record_count + count;
    write_index = (write_index + count) % IMU_LOG_MAX_RECORDS;
    buffer_count -= (uint16_t)count;
    if (buffer_count > 0U) {
        memmove(buffer, buffer + count, (uint32_t)buffer_count * IMU_LOG_RECORD_SIZE);
    }
    if (write_index % IMU_LOG_SECTOR_RECORDS == 0U) sector_ready = false;
    return true;
}

void imu_log_init(void)
{
    state = IMU_LOG_IDLE;
    sample_rate_hz = IMU_LOG_SAMPLE_RATE_HZ;
    stored_record_size = IMU_LOG_RECORD_SIZE;
    stored_capacity = IMU_LOG_MAX_RECORDS;
    record_count = 0U;
    write_index = 0U;
    session_generation = 0U;
    buffer_count = 0U;
    erase_pending = false;
    header_pending = false;
    program_pending = false;
    io_start_ms = 0U;
    sector_ready = false;
    finish_step = 0U;
    timestamp_offset = 0U;
    timestamp_anchor_pending = false;
    clear_next_sector = 0U;
    clear_progress_sectors = 0U;

    imu_log_header_t header;
    if (!external_flash_read(IMU_LOG_BASE_ADDRESS, &header, sizeof(header))) return;
    const uint16_t supported_record_size =
        header.version <= 2U ? 32U : (header.version == 3U ? 64U : IMU_LOG_RECORD_SIZE);
    if (header.magic != IMU_LOG_MAGIC
        || header.version < 1U || header.version > IMU_LOG_VERSION
        || header.record_size != supported_record_size
        || header.sample_rate_hz != IMU_LOG_SAMPLE_RATE_HZ) return;

    sample_rate_hz = header.sample_rate_hz;
    stored_record_size = header.record_size;
    session_generation = header.version >= 2U ? header.reserved : 0U;
    const uint32_t limit = header.version == 1U ? 0x03F000UL / stored_record_size
                            : (IMU_LOG_REGION_SIZE - 0x1000UL) / stored_record_size;
    stored_capacity = limit;
    if (header.commit == IMU_LOG_COMMIT && header.record_count > 0U
        && header.record_count <= limit
        && header.data_bytes == header.record_count * stored_record_size
        && (header.version == 1U || header.crc32_placeholder < limit)) {
        record_count = header.record_count;
        write_index = header.version == 1U ? record_count : header.crc32_placeholder;
    } else {
        /* 断电后按本次采集标记找回有效记录；循环写满时按时间戳定位首帧。 */
        record_count = scan_record_count(limit, header.version >= 2U);
        if (header.version == 1U) write_index = record_count;
    }
    if (record_count > 0U) state = IMU_LOG_READY;
    if (record_count > 0U) {
        /* 记下末尾时间戳；发射后续写时用它抵消重启后的毫秒计数归零。 */
        const uint32_t last_index = (write_index + stored_capacity - 1U)
                                  % stored_capacity;
        uint32_t timestamp;
        if (external_flash_read(IMU_LOG_DATA_ADDRESS + last_index * stored_record_size,
                                &timestamp, sizeof(timestamp))) {
            timestamp_anchor = timestamp;
            timestamp_anchor_pending = true;
        }
    }
}

bool imu_log_start(uint16_t requested_rate_hz)
{
    /* 无线 ACK 丢失后重发 START 不得再次擦除已经记录的数据。 */
    if (state == IMU_LOG_RECORDING) return requested_rate_hz == sample_rate_hz;
    if (state == IMU_LOG_CLEARING || state == IMU_LOG_FINALIZING
        || requested_rate_hz != IMU_LOG_SAMPLE_RATE_HZ) return false;
    /* 上电时已探测 Flash；运行期只快速检查忙状态，故障时不能阻塞飞控。 */
    bool busy;
    if (!external_flash_get_busy(&busy) || busy) return false;
    if (!external_flash_erase_sector_async(IMU_LOG_BASE_ADDRESS)) return false;
    program_pending = false;
    io_start_ms = HAL_GetTick();
    session_generation = (uint16_t)((session_generation + 1U) & 0x01FFU);
    sample_rate_hz = requested_rate_hz;
    stored_record_size = IMU_LOG_RECORD_SIZE;
    stored_capacity = IMU_LOG_MAX_RECORDS;
    record_count = 0U;
    write_index = 0U;
    buffer_count = 0U;
    erase_pending = false;
    header_pending = true;
    sector_ready = false;
    finish_step = 0U;
    timestamp_offset = 0U;
    timestamp_anchor_pending = false;
    clear_next_sector = 0U;
    clear_progress_sectors = 0U;
    state = IMU_LOG_RECORDING;
    return true;
}

bool imu_log_resume(uint16_t requested_rate_hz)
{
    if (state == IMU_LOG_RECORDING) return requested_rate_hz == sample_rate_hz;
    if (state == IMU_LOG_CLEARING || state == IMU_LOG_FINALIZING
        || requested_rate_hz != IMU_LOG_SAMPLE_RATE_HZ) return false;
    if (state == IMU_LOG_ERROR) return false;
    if (state != IMU_LOG_READY) return imu_log_start(requested_rate_hz);
    if (record_count == 0U) return imu_log_start(requested_rate_hz);
    /* 旧版记录的尺寸不同，继续追加前必须先由用户导出旧格式日志。 */
    if (stored_record_size != IMU_LOG_RECORD_SIZE) return false;
    bool busy;
    if (!external_flash_get_busy(&busy) || busy) return false;
    /* 保留旧记录、写指针和场次标记；仅重新标记文件头，掉电后仍可整段扫描恢复。 */
    if (!external_flash_erase_sector_async(IMU_LOG_BASE_ADDRESS)) return false;
    program_pending = false;
    io_start_ms = HAL_GetTick();
    sample_rate_hz = requested_rate_hz;
    buffer_count = 0U;
    erase_pending = false;
    header_pending = true;
    sector_ready = false;
    finish_step = 0U;
    state = IMU_LOG_RECORDING;
    return true;
}

bool imu_log_stop(void)
{
    if (state == IMU_LOG_READY || state == IMU_LOG_FINALIZING) return true;
    if (state != IMU_LOG_RECORDING) return false;
    state = IMU_LOG_FINALIZING;
    return true;
}

bool imu_log_clear(void)
{
    if (state == IMU_LOG_RECORDING || state == IMU_LOG_FINALIZING
        || state == IMU_LOG_CLEARING) return false;
    bool busy;
    if (!external_flash_get_busy(&busy) || busy) return false;
    if (!external_flash_erase_sector_async(IMU_LOG_BASE_ADDRESS)) return false;
    program_pending = false;
    io_start_ms = HAL_GetTick();
    sample_rate_hz = IMU_LOG_SAMPLE_RATE_HZ;
    stored_record_size = IMU_LOG_RECORD_SIZE;
    stored_capacity = IMU_LOG_MAX_RECORDS;
    record_count = 0U;
    write_index = 0U;
    buffer_count = 0U;
    erase_pending = false;
    header_pending = false;
    sector_ready = false;
    finish_step = 0U;
    timestamp_offset = 0U;
    timestamp_anchor_pending = false;
    clear_next_sector = 1U;
    clear_progress_sectors = 0U;
    /* 整个日志区按扇区异步擦除，主循环和 200 Hz 控制不受长时间阻塞。 */
    state = IMU_LOG_CLEARING;
    return true;
}

void imu_log_capture(const dart_data_t *data)
{
    if (state != IMU_LOG_RECORDING || data == NULL) return;
    if (buffer_count >= IMU_LOG_BUFFER_RECORDS) {
        /* Flash 长时间不可写时明确报错，不能静默丢帧后仍声称日志完整。 */
        state = IMU_LOG_ERROR;
        return;
    }
    imu_log_record_t *record = &buffer[buffer_count];
    memset(record, 0, sizeof(*record));
    if (timestamp_anchor_pending) {
        /* 续写时让日志时间轴保持单调，原始采样时间戳仍保留在 sample_timestamp_ms。 */
        const uint32_t interval_ms = 1000U / sample_rate_hz;
        if (data->sample_timestamp_ms <= timestamp_anchor) {
            timestamp_offset = timestamp_anchor + interval_ms
                             - data->sample_timestamp_ms;
        }
        timestamp_anchor_pending = false;
    }
    record->timestamp_ms = data->sample_timestamp_ms + timestamp_offset;
    record->ax_cms2 = scaled_i16(data->ax, 100.0f);
    record->ay_cms2 = scaled_i16(data->ay, 100.0f);
    record->az_cms2 = scaled_i16(data->az, 100.0f);
    record->p_mrad_s = scaled_i16(data->p, 1000.0f);
    record->q_mrad_s = scaled_i16(data->q, 1000.0f);
    record->r_mrad_s = scaled_i16(data->r, 1000.0f);
    record->roll_mrad = scaled_i16(data->roll, 1000.0f);
    record->pitch_mrad = scaled_i16(data->pitch, 1000.0f);
    record->yaw_mrad = scaled_i16(data->yaw, 1000.0f);
    record->velocity_yaw_mrad = scaled_i16(data->velocity_yaw_rad, 1000.0f);
    record->velocity_pitch_mrad = scaled_i16(data->velocity_pitch_rad, 1000.0f);
    record->speed_cms = scaled_u16(data->V_est, 100.0f);
    record->phase = ((uint8_t)data->phase & 0x0FU)
                  | (uint8_t)((session_generation & 0x0FU) << 4U);
    record->flags = (data->ref_valid ? 0x01U : 0U)
                  | (data->ballistic_valid ? 0x02U : 0U)
                  | (data->impact_detected ? 0x04U : 0U)
                  | (uint8_t)((session_generation >> 4U) << 3U);
    record->sample_sequence = data->sample_sequence;
    record->sample_timestamp_ms = data->sample_timestamp_ms;
    memcpy(record->raw_sensor, data->raw_sensor, sizeof(record->raw_sensor));
    record->imu_read_failures = data->imu_read_failures;
    record->control_overruns = data->control_overruns;
    record->sample_flags = data->sample_flags;
    record->p_cmd_mrad_s = scaled_i16(data->p_cmd, 1000.0f);
    record->q_cmd_mrad_s = scaled_i16(data->q_cmd, 1000.0f);
    record->r_cmd_mrad_s = scaled_i16(data->r_cmd, 1000.0f);
    record->p_base_cmd_mrad_s = scaled_i16(data->p_cmd_base, 1000.0f);
    record->q_base_cmd_mrad_s = scaled_i16(data->q_cmd_base, 1000.0f);
    record->r_base_cmd_mrad_s = scaled_i16(data->r_cmd_base, 1000.0f);
    uint16_t servos[SERVO_COUNT] = {0U};
    servo_get_pulse_us(servos);
    for (uint32_t index = 0U; index < SERVO_COUNT; ++index) {
        record->servo_pulse_us[index] = servos[index];
    }
    record->vision_cx = data->vision_cx;
    record->vision_cy = data->vision_cy;
    record->vision_vx_px_s = data->vision_vx_px_s;
    record->vision_vy_px_s = data->vision_vy_px_s;
    record->vision_radius_px = data->vision_radius_px;
    record->vision_area_px = data->vision_area_px;
    record->vision_distance_dm = data->vision_distance_dm;
    record->vision_capture_time_ms = data->vision_capture_time_ms;
    record->vision_frame_id = data->vision_frame_id;
    record->vision_confidence = data->vision_confidence;
    record->vision_flags = data->vision_flags;
    record->vision_state = data->vision_state;
    record->vision_age_ms = data->vision_age_ms;
    record->los_yaw_mrad = scaled_i16(data->los_yaw, 1000.0f);
    record->los_pitch_mrad = scaled_i16(data->los_pitch, 1000.0f);
    record->los_yaw_rate_mrad_s =
        scaled_i16(data->los_yaw_rate, 1000.0f);
    record->los_pitch_rate_mrad_s =
        scaled_i16(data->los_pitch_rate, 1000.0f);
    record->tgo_cs = scaled_i16(data->tgo_s, 100.0f);
    record->flight_time_cs = scaled_u16(data->flight_time_s, 100.0f);
    record->vision_fps_tenths = scaled_i16(data->vision_fps, 10.0f);
    record->control_flags = data->control_flags;
    record->crc16 = lora_protocol_crc16((const uint8_t *)record,
                                        offsetof(imu_log_record_t, crc16));
    ++buffer_count;
}

void imu_log_process(void)
{
    if (state == IMU_LOG_CLEARING) {
        bool busy;
        if (!external_flash_get_busy(&busy)) { state = IMU_LOG_ERROR; return; }
        if (busy) {
            if (HAL_GetTick() - io_start_ms > IMU_LOG_ERASE_TIMEOUT_MS) state = IMU_LOG_ERROR;
            return;
        }
        ++clear_progress_sectors;
        if (clear_next_sector >= IMU_LOG_REGION_SECTORS) {
            state = IMU_LOG_IDLE;
            return;
        }
        if (!external_flash_erase_sector_async(
                IMU_LOG_BASE_ADDRESS + clear_next_sector * IMU_LOG_SECTOR_SIZE)) {
            state = IMU_LOG_ERROR;
            return;
        }
        io_start_ms = HAL_GetTick();
        ++clear_next_sector;
        return;
    }
    if (state != IMU_LOG_RECORDING && state != IMU_LOG_FINALIZING) return;
    /* 页编程进行中：只轮询 WIP，避免任何并发 SPI 操作。 */
    if (program_pending) {
        bool busy;
        if (!external_flash_get_busy(&busy)) { state = IMU_LOG_ERROR; return; }
        if (busy) {
            if (HAL_GetTick() - io_start_ms > IMU_LOG_PROGRAM_TIMEOUT_MS) state = IMU_LOG_ERROR;
            return;
        }
        program_pending = false;
        if (state == IMU_LOG_FINALIZING && finish_step >= 4U) {
            state = IMU_LOG_READY;
            return;
        }
        /*
         * W25Q 页写时间小于 5 ms 飞控周期。确认 WIP 已结束后在本轮继续
         * 发出下一页，不空等一个周期；每次调用仍只启动一页，吞吐可达到
         * 400 条/秒，覆盖 200 Hz 采样并为扇区擦除留出回补余量。
         */
    }
    if (header_pending) {
        bool busy;
        if (!external_flash_get_busy(&busy)) { state = IMU_LOG_ERROR; return; }
        if (busy) {
            if (HAL_GetTick() - io_start_ms > IMU_LOG_ERASE_TIMEOUT_MS) state = IMU_LOG_ERROR;
            return;
        }
        header_pending = false;
        if (!write_header_start()) { state = IMU_LOG_ERROR; return; }
        program_pending = true;
        io_start_ms = HAL_GetTick();
        return;
    }
    if (erase_pending) {
        bool busy;
        if (!external_flash_get_busy(&busy)) { state = IMU_LOG_ERROR; return; }
        if (busy) {
            if (HAL_GetTick() - io_start_ms > IMU_LOG_ERASE_TIMEOUT_MS) state = IMU_LOG_ERROR;
            return;
        }
        erase_pending = false;
        sector_ready = true;
        /* 本轮只确认擦除完成，下一轮主循环再发页写，平滑单次耗时。 */
        return;
    }
    if (buffer_count > 0U && write_index % IMU_LOG_SECTOR_RECORDS == 0U && !sector_ready) {
        erase_pending = external_flash_erase_sector_async(
            IMU_LOG_DATA_ADDRESS + write_index * IMU_LOG_RECORD_SIZE);
        if (!erase_pending) {
            state = IMU_LOG_ERROR;
        } else {
            io_start_ms = HAL_GetTick();
            if (record_count == IMU_LOG_MAX_RECORDS) {
                record_count -= IMU_LOG_SECTOR_RECORDS;
            }
        }
        return;
    }
    if (buffer_count > 0U
        && (buffer_count >= IMU_LOG_BATCH_RECORDS || state == IMU_LOG_FINALIZING)) {
        if (!flush_buffer()) state = IMU_LOG_ERROR;
        return;
    }
    if (state != IMU_LOG_FINALIZING) return;
    if (!write_header_finish_step(finish_step)) {
        state = IMU_LOG_ERROR;
        return;
    }
    ++finish_step;
    program_pending = true;
    io_start_ms = HAL_GetTick();
}

void imu_log_get_info(imu_log_info_t *info)
{
    if (info == NULL) return;
    info->state = state;
    info->sample_rate_hz = sample_rate_hz;
    info->record_size = stored_record_size;
    info->capacity_records = stored_capacity;
    info->record_count = record_count + buffer_count > stored_capacity
                       ? stored_capacity : record_count + buffer_count;
    info->data_bytes = info->record_count * stored_record_size;
    info->generation = session_generation;
    info->clear_progress_sectors = clear_progress_sectors;
}

bool imu_log_read(uint32_t offset, uint8_t *data, uint32_t length)
{
    if (state != IMU_LOG_READY || data == NULL || length == 0U
        || length > IMU_LOG_MAX_READ_LENGTH) return false;
    if (offset >= record_count * stored_record_size
        || length > record_count * stored_record_size - offset) return false;
    const uint32_t oldest = (write_index + stored_capacity - record_count) % stored_capacity;
    const uint32_t physical = (oldest * stored_record_size + offset)
                            % (stored_capacity * stored_record_size);
    const uint32_t remaining = stored_capacity * stored_record_size - physical;
    const uint32_t first = length < remaining ? length : remaining;
    return external_flash_read(IMU_LOG_DATA_ADDRESS + physical, data, first)
        && (first == length || external_flash_read(IMU_LOG_DATA_ADDRESS,
                                                  data + first, length - first));
}
