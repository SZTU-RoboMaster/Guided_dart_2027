#ifndef LORA_RUNTIME_CONFIG_H
#define LORA_RUNTIME_CONFIG_H

#include <stdint.h>

/* 可通过 LoRa 临时调整的飞控参数。设备复位后恢复编译期默认值。 */
typedef struct {
    float camera_yaw_offset_rad;
    float camera_pitch_offset_rad;
    float guidance_nav_ratio;
    float guidance_pitch_bias_rate;
    float guidance_rate_limit;
} lora_runtime_config_t;

void lora_runtime_config_init(void);
const lora_runtime_config_t *lora_runtime_config_get(void);
int lora_runtime_config_set(uint8_t id, float value);
int lora_runtime_config_get_value(uint8_t id, float *value);

#endif
