#include "flight_log_dap.h"
#include "imu_log.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

/* 上位机直接按本结构布局读写 SRAM；字段顺序和宽度不能随意改动。 */
typedef struct {
    volatile uint32_t magic;
    volatile uint32_t abi_version;
    volatile uint32_t mailbox_bytes;
    volatile uint32_t window_address;
    volatile uint32_t window_bytes;
    volatile uint32_t record_size;
    volatile uint32_t capacity_records;
    volatile uint32_t state;
    volatile uint32_t record_count;
    volatile uint32_t data_bytes;
    volatile uint32_t sample_rate_hz;
    volatile uint32_t generation;
    volatile uint32_t command;
    volatile uint32_t argument0;
    volatile uint32_t argument1;
    volatile uint32_t request_sequence;
    volatile uint32_t ack_sequence;
    volatile uint32_t status;
    volatile uint32_t value;
    volatile uint32_t log_base_address;
    volatile uint32_t flash_region_bytes;
    volatile uint32_t reserved[3];
} flight_log_dap_mailbox_t;

_Static_assert(sizeof(flight_log_dap_mailbox_t) == 96U,
               "DAP 邮箱布局必须与上位机一致");
_Static_assert(offsetof(flight_log_dap_mailbox_t, request_sequence) == 60U,
               "DAP 邮箱请求序号偏移错误");

typedef enum {
    FLIGHT_LOG_DAP_CMD_READ = 1U,
    FLIGHT_LOG_DAP_CMD_START = 2U,
    FLIGHT_LOG_DAP_CMD_STOP = 3U,
    FLIGHT_LOG_DAP_CMD_REFRESH = 4U,
    FLIGHT_LOG_DAP_CMD_CLEAR = 5U,
} flight_log_dap_command_t;

typedef enum {
    FLIGHT_LOG_DAP_OK = 0U,
    FLIGHT_LOG_DAP_BAD_COMMAND = 1U,
    FLIGHT_LOG_DAP_BAD_ARGUMENT = 2U,
    FLIGHT_LOG_DAP_BUSY = 3U,
    FLIGHT_LOG_DAP_READ_FAILED = 4U,
    FLIGHT_LOG_DAP_START_FAILED = 5U,
    FLIGHT_LOG_DAP_STOP_FAILED = 6U,
    FLIGHT_LOG_DAP_CLEAR_FAILED = 7U,
} flight_log_dap_status_t;

static flight_log_dap_mailbox_t mailbox;
static uint8_t read_window[FLIGHT_LOG_DAP_WINDOW_SIZE];
static uint32_t stable_request;
static uint32_t completed_request;

static void refresh_info(void)
{
    imu_log_info_t info;
    imu_log_get_info(&info);
    mailbox.state = (uint32_t)info.state;
    mailbox.record_size = info.record_size;
    mailbox.capacity_records = info.capacity_records;
    mailbox.record_count = info.record_count;
    mailbox.data_bytes = info.data_bytes;
    mailbox.sample_rate_hz = info.sample_rate_hz;
    mailbox.generation = info.generation;
    /* 清空进行中复用 value 回报已擦除扇区数，供主机显示进度。 */
    if (info.state == IMU_LOG_CLEARING) mailbox.value = info.clear_progress_sectors;
}

void flight_log_dap_init(void)
{
    memset(&mailbox, 0, sizeof(mailbox));
    memset(read_window, 0, sizeof(read_window));
    stable_request = 0U;
    completed_request = 0U;
    mailbox.abi_version = FLIGHT_LOG_DAP_ABI_VERSION;
    mailbox.mailbox_bytes = sizeof(mailbox);
    mailbox.window_address = (uint32_t)(uintptr_t)read_window;
    mailbox.window_bytes = sizeof(read_window);
    mailbox.log_base_address = IMU_LOG_BASE_ADDRESS;
    mailbox.flash_region_bytes = IMU_LOG_REGION_SIZE;
    refresh_info();
    __DMB();
    /* 最后开放 magic，避免上位机扫描到尚未初始化的邮箱。 */
    mailbox.magic = FLIGHT_LOG_DAP_MAGIC;
    __DMB();
}

void flight_log_dap_process(void)
{
    if (mailbox.magic != FLIGHT_LOG_DAP_MAGIC) return;
    const uint32_t request = mailbox.request_sequence;
    if (request == completed_request) {
        refresh_info();
        return;
    }
    /* 新序号要连续看到两次再执行，避免 SWD 写入过程中读到暂态参数。 */
    if (request != stable_request) {
        stable_request = request;
        return;
    }

    const uint32_t command = mailbox.command;
    uint32_t status = FLIGHT_LOG_DAP_OK;
    uint32_t value = 0U;
    switch (command) {
    case FLIGHT_LOG_DAP_CMD_READ: {
        const uint32_t offset = mailbox.argument0;
        const uint32_t length = mailbox.argument1;
        if (length == 0U || length > sizeof(read_window)
            || offset > mailbox.data_bytes
            || length > mailbox.data_bytes - offset) {
            status = FLIGHT_LOG_DAP_BAD_ARGUMENT;
        } else if (!imu_log_read(offset, read_window, length)) {
            status = FLIGHT_LOG_DAP_READ_FAILED;
        } else {
            value = length;
        }
        break;
    }
    case FLIGHT_LOG_DAP_CMD_START:
        if (!imu_log_start(IMU_LOG_SAMPLE_RATE_HZ)) {
            status = FLIGHT_LOG_DAP_START_FAILED;
        }
        break;
    case FLIGHT_LOG_DAP_CMD_STOP:
        if (!imu_log_stop()) {
            status = FLIGHT_LOG_DAP_STOP_FAILED;
        }
        break;
    case FLIGHT_LOG_DAP_CMD_REFRESH:
        break;
    case FLIGHT_LOG_DAP_CMD_CLEAR:
        if (!imu_log_clear()) {
            status = FLIGHT_LOG_DAP_CLEAR_FAILED;
        }
        break;
    default:
        status = FLIGHT_LOG_DAP_BAD_COMMAND;
        break;
    }

    refresh_info();
    mailbox.status = status;
    mailbox.value = value;
    completed_request = request;
    __DMB();
    mailbox.ack_sequence = request;
    __DMB();
}
