#include "lora_runtime_config.h"
#include "dart_config.h"

static lora_runtime_config_t config;

void lora_runtime_config_init(void)
{
    config.camera_yaw_offset_rad = DART_CAMERA_YAW_OFFSET_RAD;
    config.camera_pitch_offset_rad = DART_CAMERA_PITCH_OFFSET_RAD;
    config.guidance_nav_ratio = DART_GUIDANCE_NAV_RATIO;
    config.guidance_pitch_bias_rate = DART_GUIDANCE_PITCH_BIAS_RATE;
    config.guidance_rate_limit = DART_GUIDANCE_RATE_LIMIT;
}

const lora_runtime_config_t *lora_runtime_config_get(void)
{
    return &config;
}

int lora_runtime_config_set(uint8_t id, float value)
{
    switch (id) {
    case 1U:
        if (value < -1.0f || value > 1.0f) return -1;
        config.camera_yaw_offset_rad = value;
        return 0;
    case 2U:
        if (value < -1.0f || value > 1.0f) return -1;
        config.camera_pitch_offset_rad = value;
        return 0;
    case 3U:
        if (value < 1.0f || value > 25.0f) return -1;
        config.guidance_nav_ratio = value;
        return 0;
    case 4U:
        if (value < -2.0f || value > 2.0f) return -1;
        config.guidance_pitch_bias_rate = value;
        return 0;
    case 5U:
        if (value < 0.5f || value > 10.0f) return -1;
        config.guidance_rate_limit = value;
        return 0;
    default:
        return -1;
    }
}

int lora_runtime_config_get_value(uint8_t id, float *value)
{
    if (value == 0) return -1;
    switch (id) {
    case 1U: *value = config.camera_yaw_offset_rad; break;
    case 2U: *value = config.camera_pitch_offset_rad; break;
    case 3U: *value = config.guidance_nav_ratio; break;
    case 4U: *value = config.guidance_pitch_bias_rate; break;
    case 5U: *value = config.guidance_rate_limit; break;
    default: return -1;
    }
    return 0;
}
