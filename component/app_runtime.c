/**
 * @file    app_runtime.c
 * @brief   App 层启动与主循环服务编排。
 * @details 主循环优先执行 200 Hz 飞控；日志写入与 DMA 遥测全程运行，
 *          阻塞型地面服务只在非飞行阶段处理。
 * @author  Guided Dart 项目维护者
 * @date    2026-10-07
 * @version 1.0
 */

#include "app_runtime.h"
#include "lora_runtime_config.h"
#include "lora_service.h"
#include "lora_param.h"
#include "lora_telemetry.h"
#include "external_flash.h"
#include "imu_log.h"
#include "flight_log_dap.h"

void app_runtime_init(void)
{
    /* LoRa 服务先于视觉和 IMU 初始化，确保上电即可收发。 */
    lora_runtime_config_init();
    /* 外挂 Flash 只做能力探测，探测失败不影响 LoRa 和控制启动。 */
    (void)external_flash_init();
    imu_log_init();
    flight_log_dap_init();
    lora_service_init();
    dart_control_init();
    lora_telemetry_init();
}

void app_runtime_process(void)
{
    /* 200 Hz 飞控周期最高优先级执行。 */
    dart_control_process();
    const dart_data_t *data = dart_data_get();
    const bool in_flight = (data != 0)
                        && (data->phase >= PHASE_LAUNCH)
                        && (data->phase < PHASE_END);
    /* 飞行与地面均可运行非阻塞日志写盘和 DMA 遥测。 */
    imu_log_process();
    lora_telemetry_process();
    if (!in_flight) {
        /* 仅在地面（IDLE / ARMED / END）处理无线调参、指令应答与 DAP 日志导出。 */
        lora_service_process();
        flight_log_dap_process();
        lora_param_process();
    }
}
