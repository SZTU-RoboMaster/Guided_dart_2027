/**
 * @file    app_runtime.h
 * @brief   App 层启动与主循环服务编排。
 */
#ifndef APP_RUNTIME_H__
#define APP_RUNTIME_H__

#include "dart_control.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化运行期参数、LoRa 服务和飞控控制器。 */
void app_runtime_init(void);

/* 处理 LoRa 服务和飞控服务。 */
void app_runtime_process(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_RUNTIME_H__ */
