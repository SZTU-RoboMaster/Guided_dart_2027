#ifndef FLIGHT_LOG_DAP_H
#define FLIGHT_LOG_DAP_H

#include <stdint.h>

/* 无线 CMSIS-DAP 通过 SRAM 邮箱读取完整飞行日志，不依赖 LoRa。 */
#define FLIGHT_LOG_DAP_MAGIC 0x47444C31UL
#define FLIGHT_LOG_DAP_ABI_VERSION 1U
#define FLIGHT_LOG_DAP_WINDOW_SIZE 2048U

void flight_log_dap_init(void);
void flight_log_dap_process(void);

#endif
