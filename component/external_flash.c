/**
 * @file    external_flash.c
 * @brief   W25Q128 的 SPI2 最小读、页写和 4 KB 扇区擦除驱动。
 * @details Bootloader 使用它保存 OTA A/B 镜像、活动元数据和会话检查点；
 *          App 复用同一接口保存校准参数和原始 IMU 日志。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 * @note    地址是芯片内 24 位偏移；写入前由调用方确定目标区域已擦除。
 */
#include "external_flash.h"
#include "spi.h"
#include "gpio.h"
#include "stm32g4xx_hal.h"

#define FLASH_CS_PORT GPIOB
#define FLASH_CS_PIN  GPIO_PIN_12
#define FLASH_SIZE_BYTES (16UL * 1024UL * 1024UL)
#define W25Q_PAGE_SIZE 256UL

static bool ready;

static void select_flash(void) { HAL_GPIO_WritePin(FLASH_CS_PORT, FLASH_CS_PIN, GPIO_PIN_RESET); }
static void deselect_flash(void) { HAL_GPIO_WritePin(FLASH_CS_PORT, FLASH_CS_PIN, GPIO_PIN_SET); }

static bool transfer(const uint8_t *tx, uint8_t *rx, uint16_t length)
{
    return HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)tx, rx, length, 100U) == HAL_OK;
}

static bool write_enable(void)
{
    const uint8_t command = 0x06U;
    select_flash();
    const bool ok = HAL_SPI_Transmit(&hspi2, (uint8_t *)&command, 1U, 100U) == HAL_OK;
    deselect_flash();
    return ok;
}

bool external_flash_get_busy(bool *busy)
{
    if (!ready || busy == 0) return false;
    const uint8_t command[2] = {0x05U, 0x00U};
    uint8_t response[2] = {0};
    select_flash();
    const bool ok = transfer(command, response, sizeof(command));
    deselect_flash();
    if (ok) *busy = (response[1] & 0x01U) != 0U;
    return ok;
}

bool external_flash_wait_ready(void)
{
    /* 状态寄存器 bit0 为忙标志；最多等待约 2 秒，避免芯片故障卡死。 */
    for (uint32_t retry = 0U; retry < 2000U; ++retry) {
        bool busy;
        if (!external_flash_get_busy(&busy)) return false;
        if (!busy) return true;
        HAL_Delay(1U);
    }
    return false;
}

bool external_flash_read_jedec(uint32_t *jedec)
{
    if (jedec == 0) return false;
    const uint8_t command = 0x9FU;
    uint8_t id[3] = {0};
    select_flash();
    const bool ok = HAL_SPI_Transmit(&hspi2, (uint8_t *)&command, 1U, 100U) == HAL_OK
                 && HAL_SPI_Receive(&hspi2, id, sizeof(id), 100U) == HAL_OK;
    deselect_flash();
    if (!ok) return false;
    *jedec = ((uint32_t)id[0] << 16U) | ((uint32_t)id[1] << 8U) | id[2];
    return true;
}

bool external_flash_init(void)
{
    /* 复位可能撞上尚未完成的异步扇区擦除，短暂重试后再判定器件缺失。 */
    uint32_t jedec = 0U;
    for (uint32_t retry = 0U; retry < 500U; ++retry) {
        ready = external_flash_read_jedec(&jedec)
             && (jedec != 0U) && (jedec != 0xFFFFFFUL);
        if (ready) return true;
        HAL_Delay(1U);
    }
    return false;
}

bool external_flash_read(uint32_t address, void *data, uint32_t length)
{
    /* 边界检查先于 SPI 命令，防止越过 16 MB 芯片地址空间。 */
    if (!ready || data == 0 || length == 0U || address >= FLASH_SIZE_BYTES
        || length > FLASH_SIZE_BYTES - address) return false;
    uint8_t command[4] = {0x03U, (uint8_t)(address >> 16U), (uint8_t)(address >> 8U), (uint8_t)address};
    select_flash();
    const bool ok = HAL_SPI_Transmit(&hspi2, command, sizeof(command), 100U) == HAL_OK
                 && HAL_SPI_Receive(&hspi2, data, (uint16_t)length, 100U) == HAL_OK;
    deselect_flash();
    return ok;
}

bool external_flash_erase_sector(uint32_t address)
{
    /* 0x20 是 4 KB 扇区擦除；调用方应传入 4 KB 对齐地址。 */
    return external_flash_erase_sector_async(address) && external_flash_wait_ready();
}

bool external_flash_erase_sector_async(uint32_t address)
{
    if (!ready || address >= FLASH_SIZE_BYTES) return false;
    if (!write_enable()) return false;
    uint8_t command[4] = {0x20U, (uint8_t)(address >> 16U), (uint8_t)(address >> 8U), (uint8_t)address};
    select_flash();
    const bool ok = HAL_SPI_Transmit(&hspi2, command, sizeof(command), 100U) == HAL_OK;
    deselect_flash();
    return ok;
}

bool external_flash_write(uint32_t address, const void *data, uint32_t length)
{
    /* W25Q 页编程不能跨 256 字节页边界，按当前地址剩余页空间拆分。 */
    if (!ready || data == 0 || length == 0U || address >= FLASH_SIZE_BYTES
        || length > FLASH_SIZE_BYTES - address) return false;
    const uint8_t *source = (const uint8_t *)data;
    while (length != 0U) {
        const uint32_t page_offset = address % W25Q_PAGE_SIZE;
        const uint32_t count = (length < W25Q_PAGE_SIZE - page_offset) ? length : W25Q_PAGE_SIZE - page_offset;
        if (!write_enable()) return false;
        uint8_t command[4] = {0x02U, (uint8_t)(address >> 16U), (uint8_t)(address >> 8U), (uint8_t)address};
        select_flash();
        const bool ok = HAL_SPI_Transmit(&hspi2, command, sizeof(command), 100U) == HAL_OK
                     && HAL_SPI_Transmit(&hspi2, (uint8_t *)source, (uint16_t)count, 100U) == HAL_OK;
        deselect_flash();
        if (!ok || !external_flash_wait_ready()) return false;
        address += count;
        source += count;
        length -= count;
    }
    return true;
}
