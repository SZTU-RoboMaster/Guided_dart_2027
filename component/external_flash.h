/**
 * @file    external_flash.h
 * @brief   外挂 W25Q128 参数与日志存储接口。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 * @note    erase_sector 会清除整块 4 KB；调用方负责区域归属与对齐。
 */
#ifndef EXTERNAL_FLASH_H
#define EXTERNAL_FLASH_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 读取 JEDEC ID；成功时写入 24 位厂商/器件标识。 */
bool external_flash_read_jedec(uint32_t *jedec);
/** @brief 探测外挂 Flash；后续读写前须先调用。 */
bool external_flash_init(void);
/** @brief 从芯片偏移地址读取指定长度，不修改 Flash。 */
bool external_flash_read(uint32_t address, void *data, uint32_t length);
/** @brief 在已擦除区域页编程；跨页数据自动拆分。 */
bool external_flash_write(uint32_t address, const void *data, uint32_t length);
/** @brief 发起单页（不跨 256 字节页边界）页编程后立即返回，由调用方轮询 WIP。 */
bool external_flash_write_page_async(uint32_t address, const void *data, uint32_t length);
/** @brief 擦除包含 address 的 4 KB 扇区；必须由调用方确认不会覆盖其他数据。 */
bool external_flash_erase_sector(uint32_t address);
/** @brief 发起扇区擦除后立即返回；采集期间由主循环轮询完成状态。 */
bool external_flash_erase_sector_async(uint32_t address);
/** @brief 查询芯片是否仍在擦写；通信失败时返回 false。 */
bool external_flash_get_busy(bool *busy);
/** @brief 等待已发起的擦写完成，最多等待约 2 秒。 */
bool external_flash_wait_ready(void);

#endif
