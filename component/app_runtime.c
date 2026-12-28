/**
 * @file    app_runtime.c
 * @brief   App 层启动与主循环服务编排。
 * @details 主循环优先处理 LoRa 收包，再执行飞控、日志写入及遥测。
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
    /* 无线接收优先运行，不被周期性遥测发送占用串口。 */
    lora_service_process();
    dart_control_process();
    /* 日志写入放在主循环批处理，不阻塞 200 Hz 控制周期。 */
    imu_log_process();
    flight_log_dap_process();
    lora_param_process();
    lora_telemetry_process();
}
