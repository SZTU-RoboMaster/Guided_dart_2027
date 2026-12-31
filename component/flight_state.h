#ifndef FLIGHT_STATE_H
#define FLIGHT_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PHASE_IDLE = 0,       //
    PHASE_ARMED,          //等待发射，舵机保持中位
    PHASE_LAUNCH,         //加速度触发阈值后进入短暂屏蔽状态
    PHASE_STABILIZE,      //自稳状态
    PHASE_ACQUIRE,        //收到合格帧后，多帧确认
    PHASE_GUIDE,          //视觉制导
    PHASE_COAST,          //短时丢失目标，衰减状态
    PHASE_FAILSAFE,       //长时丢失目标，停止追踪
    PHASE_END             //撞击触发停止阈值
} flight_phase_t;

typedef struct {
    flight_phase_t phase;
    flight_phase_t previous_phase;
    float flight_time_s;
    float phase_time_s;
    float launch_confirm_s;
    uint8_t consecutive_valid_frames;
    bool impact_detected;
    bool initialized;
} flight_state_t;

void flight_state_init(flight_state_t *fs);
void flight_state_arm(flight_state_t *fs);
void flight_state_update(flight_state_t *fs, float accel_mag, float dt);
void flight_state_update_with_launch_accel(flight_state_t *fs,
                                           float launch_accel_x,
                                           float accel_mag,
                                           float dt);
void flight_state_vision_event(flight_state_t *fs,
                               bool new_frame,
                               bool target_valid,
                               uint8_t confidence,
                               uint32_t frame_age_ms);
flight_phase_t flight_state_get_phase(const flight_state_t *fs);
bool flight_state_is_flying(const flight_state_t *fs);
const char *flight_phase_name(flight_phase_t phase);

#endif
