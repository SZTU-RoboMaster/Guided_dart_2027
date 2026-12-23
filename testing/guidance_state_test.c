#include "guidance.h"
#include "dart_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failure_count;

static void check_near(const char *name, float actual, float expected, float tolerance)
{
    if (!isfinite(actual) || fabsf(actual - expected) > tolerance) {
        fprintf(stderr, "%s：实际 %.8f，期望 %.8f\n", name, actual, expected);
        failure_count++;
    }
}

static void check_true(const char *name, int condition)
{
    if (!condition) {
        fprintf(stderr, "%s\n", name);
        failure_count++;
    }
}

static vision_frame_t make_frame(void)
{
    vision_frame_t frame = {0};
    frame.cx = (int16_t)DART_CAMERA_CX_PX;
    frame.cy = (int16_t)DART_CAMERA_CY_PX;
    frame.radius_px = 3U;
    frame.distance_dm = 100U;
    frame.confidence = 60U;
    frame.flags = VISION_FLAG_VALID;
    return frame;
}

static void update(guidance_t *g, const vision_frame_t *frame,
                   float roll, float p, float q, float r,
                   float dt, uint32_t age_ms, uint32_t now_ms,
                   guidance_output_t *out)
{
    check_true("有效观测必须更新成功", guidance_update(g, frame, roll, p, p, q, r,
        18.0f, 0.0f, 0.0f, false, 0.0f, dt, age_ms, now_ms, out));
}

static void test_stationary_bearing(void)
{
    const float periods[] = {0.015f, 0.035f};
    const float rates[] = {-0.3f, 0.3f};
    for (unsigned period = 0; period < 2U; ++period) {
        for (unsigned direction = 0; direction < 2U; ++direction) {
            for (int pitch_axis = 0; pitch_axis < 2; ++pitch_axis) {
                guidance_t g;
                guidance_output_t out, held;
                vision_frame_t frame = make_frame();
                const float dt = periods[period];
                const float rate = rates[direction];
                guidance_init(&g);
                for (int i = 0; i <= 20; ++i) {
                    /* 目标惯性方位固定，图像运动完全由机体转动引起。 */
                    const float angle = rate * (float)i * dt;
                    if (pitch_axis) {
                        frame.cy = (int16_t)lroundf(DART_CAMERA_CY_PX
                                                 + DART_CAMERA_FY_PX * tanf(angle));
                        const float y = ((float)frame.cy - DART_CAMERA_CY_PX) / DART_CAMERA_FY_PX;
                        frame.vy_px_s = (int16_t)lroundf(DART_CAMERA_FY_PX * rate * (1.0f + y * y));
                    } else {
                        frame.cx = (int16_t)lroundf(DART_CAMERA_CX_PX
                                                 - DART_CAMERA_FX_PX * tanf(angle));
                        const float x = ((float)frame.cx - DART_CAMERA_CX_PX) / DART_CAMERA_FX_PX;
                        frame.vx_px_s = (int16_t)lroundf(-DART_CAMERA_FX_PX * rate * (1.0f + x * x));
                    }
                    update(&g, &frame, 0.0f, 0.0f,
                        pitch_axis ? rate : 0.0f, pitch_axis ? 0.0f : rate,
                        dt, 0U, 1000U + (uint32_t)lroundf((float)i * dt * 1000.0f), &out);
                }
                const float relative_rate = pitch_axis ? g.pitch_filter.rate : g.yaw_filter.rate;
                /* 高频位置残差会因整数像素量化而波动，惯性速率须独立保持接近零。 */
                check_near("相对滤波速率保留机体造成的图像运动", relative_rate,
                           pitch_axis ? rate : -rate, 0.03f);
                check_near("机体转动不制造惯性偏航速率", out.los_yaw_rate, 0.0f, 0.005f);
                check_near("机体转动不制造惯性俯仰速率", out.los_pitch_rate, 0.0f, 0.005f);
                check_near("机体匀速转动不制造惯性偏航加速度", g.yaw_lam_dd, 0.0f, 0.03f);
                check_near("机体匀速转动不制造惯性俯仰加速度", g.pitch_lam_dd, 0.0f, 0.03f);
                guidance_hold(&g, 0.0f, 5U, &held);
                check_near("普通保持输出惯性偏航速率", held.los_yaw_rate, out.los_yaw_rate, 1.0e-6f);
                check_near("普通保持输出惯性俯仰速率", held.los_pitch_rate, out.los_pitch_rate, 1.0e-6f);
                guidance_reset_target(&g);
                check_near("重置清除惯性偏航速率", g.yaw_los_rate, 0.0f, 1.0e-6f);
                check_near("重置清除惯性俯仰速率", g.pitch_los_rate, 0.0f, 1.0e-6f);
            }
        }
    }
}

static void test_real_los_motion(void)
{
    guidance_t g;
    guidance_output_t out;
    vision_frame_t frame = make_frame();
    const float rate = 0.12f;
    guidance_init(&g);
    for (unsigned i = 0; i <= 20U; ++i) {
        const float angle = rate * (float)i * 0.035f;
        frame.cx = (int16_t)lroundf(DART_CAMERA_CX_PX + DART_CAMERA_FX_PX * tanf(angle));
        const float x = ((float)frame.cx - DART_CAMERA_CX_PX) / DART_CAMERA_FX_PX;
        frame.vx_px_s = (int16_t)lroundf(DART_CAMERA_FX_PX * rate * (1.0f + x * x));
        update(&g, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.035f, 0U, 1000U + i * 35U, &out);
    }
    check_near("真实视线运动仍进入惯性速率", out.los_yaw_rate, rate, 0.005f);
    const float previous_angle = out.los_yaw;
    guidance_predict_hold(&g, 0.0f, 0.0f, 0.0f, 0.0f,
                          0.0f, 0.0f, false, 5U, 1705U, &out);
    check_true("正常帧间继续推进移动目标的视线角", out.los_yaw > previous_angle);
    check_near("正常预测保持原置信度权限", out.authority,
               DART_GUIDANCE_CONF_SCALE_MIN, 1.0e-6f);
}

static void test_changing_body_rate(void)
{
    for (int pitch_axis = 0; pitch_axis < 2; ++pitch_axis) {
        guidance_t g;
        guidance_output_t out;
        vision_frame_t frame = make_frame();
        float angle = 0.0f;
        guidance_init(&g);
        for (unsigned i = 0; i < 40U; ++i) {
            const float rate = i < 10U ? 0.0f : (i < 25U ? 0.3f : -0.2f);
            angle += rate * 0.015f;
            if (pitch_axis) {
                frame.cy = (int16_t)lroundf(DART_CAMERA_CY_PX + DART_CAMERA_FY_PX * tanf(angle));
                const float y = ((float)frame.cy - DART_CAMERA_CY_PX) / DART_CAMERA_FY_PX;
                frame.vy_px_s = (int16_t)lroundf(DART_CAMERA_FY_PX * rate * (1.0f + y * y));
            } else {
                frame.cx = (int16_t)lroundf(DART_CAMERA_CX_PX - DART_CAMERA_FX_PX * tanf(angle));
                const float x = ((float)frame.cx - DART_CAMERA_CX_PX) / DART_CAMERA_FX_PX;
                frame.vx_px_s = (int16_t)lroundf(-DART_CAMERA_FX_PX * rate * (1.0f + x * x));
            }
            update(&g, &frame, 0.0f, 0.0f,
                pitch_axis ? rate : 0.0f, pitch_axis ? 0.0f : rate,
                0.015f, 0U, 1000U + i * 15U, &out);
            check_near("机体变速转动不被当成目标偏航运动", out.los_yaw_rate, 0.0f, 0.003f);
            check_near("机体变速转动不被当成目标俯仰运动", out.los_pitch_rate, 0.0f, 0.003f);
            check_near("机体变速转动不制造惯性偏航加速度", g.yaw_lam_dd, 0.0f, 0.03f);
            check_near("机体变速转动不制造惯性俯仰加速度", g.pitch_lam_dd, 0.0f, 0.03f);
        }
    }
}

static void test_capture_roll(void)
{
    const float roll_rates[] = {-1.0f, 1.0f};
    for (unsigned i = 0; i < 2U; ++i) {
        guidance_t g;
        guidance_output_t out;
        vision_frame_t frame = make_frame();
        frame.cx += 32;
        frame.cy += 24;
        const float roll = 0.4f;
        const float p = roll_rates[i];
        const float observation_age = DART_CAMERA_PIPELINE_DELAY_S + 0.020f;
        float capture_roll = roll;
#if DART_ROLL_PHASE_LEAD_ENABLE
        capture_roll -= p * observation_age;
#endif
        const float x = ((float)frame.cx - DART_CAMERA_CX_PX) / DART_CAMERA_FX_PX;
        const float y = ((float)frame.cy - DART_CAMERA_CY_PX) / DART_CAMERA_FY_PX;
        const float expected_yaw = atanf(cosf(capture_roll) * x - sinf(capture_roll) * y)
                                 + DART_CAMERA_YAW_OFFSET_RAD;
        const float expected_pitch = atanf(sinf(capture_roll) * x + cosf(capture_roll) * y)
                                   + DART_CAMERA_PITCH_OFFSET_RAD;
        guidance_init(&g);
        update(&g, &frame, roll, p, 0.0f, 0.0f, 0.035f, 20U, 1000U, &out);
        check_near("偏航使用过去的采集滚转角且不含舵机延迟", out.los_yaw, expected_yaw, 1.0e-6f);
        check_near("俯仰使用过去的采集滚转角且不含舵机延迟", out.los_pitch, expected_pitch, 1.0e-6f);
        check_near("执行预测仍包含舵机延迟", out.total_delay_s,
                   observation_age + DART_SERVO_DELAY_S, 1.0e-6f);
    }
}

static void test_rotated_gyro_compensation(void)
{
    const float rolls[] = {0.0f, 0.65f, 1.57079632679f, -1.57079632679f};
    for (unsigned i = 0; i < 4U; ++i) {
        guidance_t g;
        guidance_output_t out;
        vision_frame_t frame = make_frame();
        frame.cx += 32;
        frame.cy -= 24;
        const float x = ((float)frame.cx - DART_CAMERA_CX_PX) / DART_CAMERA_FX_PX;
        const float y = ((float)frame.cy - DART_CAMERA_CY_PX) / DART_CAMERA_FY_PX;
        const float p = 0.7f, q = -0.2f, r = 0.3f;
        /* 用固定空间方向在转动相机中的投影运动生成观测，独立于实现中的补偿函数。 */
        frame.vx_px_s = (int16_t)lroundf(DART_CAMERA_FX_PX
            * (p * y - r * (1.0f + x * x) + q * x * y));
        frame.vy_px_s = (int16_t)lroundf(DART_CAMERA_FY_PX
            * (-p * x + q * (1.0f + y * y) - r * x * y));
        guidance_init(&g);
        update(&g, &frame, rolls[i], p, q, r, 0.035f, 0U, 1000U, &out);
        check_near("滚转后陀螺补偿不产生假偏航速率", out.los_yaw_rate, 0.0f, 0.003f);
        check_near("滚转后陀螺补偿不产生假俯仰速率", out.los_pitch_rate, 0.0f, 0.003f);
    }

    /* 检查新帧和预测对同一滚转坐标系使用相同的机体转动项。 */
    guidance_t g;
    guidance_output_t fresh, predicted;
    vision_frame_t frame = make_frame();
    frame.vx_px_s = -96;
    const float roll = 1.57079632679f;
    guidance_init(&g);
    update(&g, &frame, roll, 0.0f, 0.0f, 0.3f, 0.035f, 0U, 1000U, &fresh);
    guidance_predict_hold(&g, roll, 0.0f, 0.0f, 0.3f,
                          0.0f, 0.0f, false, 5U, 1005U, &predicted);
    check_near("滚转后预测的偏航位置不串轴", predicted.los_yaw, fresh.los_yaw, 1.0e-5f);
    check_near("滚转后预测的俯仰位置沿正确轴推进", predicted.los_pitch,
               fresh.los_pitch - 0.3f * (DART_CAMERA_PIPELINE_DELAY_S + 0.005f), 1.0e-5f);
}

static void test_normal_frame_prediction(void)
{
    guidance_t g;
    guidance_output_t fresh, predicted;
    vision_frame_t frame = make_frame();
    frame.cx += 32;
    frame.cy += 24;
    guidance_init(&g);
    for (uint32_t cycle = 0U; cycle < 4U; ++cycle) {
        const uint32_t now_ms = 1000U + cycle * 35U;
        update(&g, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.035f, 0U, now_ms, &fresh);
        for (uint32_t age_ms = 5U; age_ms <= 30U; age_ms += 5U) {
            guidance_predict_hold(&g, 0.0f, 0.0f, 0.0f, 0.0f,
                                  0.0f, 0.0f, false, age_ms, now_ms + age_ms, &predicted);
            check_near("连续正常帧间不衰减控制权限", predicted.authority, fresh.authority, 1.0e-6f);
            check_near("连续正常帧间俯仰基础指令不塌陷", predicted.q_cmd, fresh.q_cmd, 1.0e-6f);
            check_near("连续正常帧间偏航基础指令不塌陷", predicted.r_cmd, fresh.r_cmd, 1.0e-6f);
        }
    }
    const uint32_t last_frame_ms = 1105U;
    for (uint32_t age_ms = 35U; age_ms <= DART_VISION_FRESH_MS; age_ms += 5U) {
        guidance_predict_hold(&g, 0.0f, 0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f, false, age_ms, last_frame_ms + age_ms, &predicted);
        check_near("新鲜窗口边界仍不衰减", predicted.authority, fresh.authority, 1.0e-6f);
    }
    float previous_authority = predicted.authority;
    uint32_t first_exit_ms = 0U;
    for (uint32_t age_ms = DART_VISION_FRESH_MS + 5U; age_ms <= 200U; age_ms += 5U) {
        guidance_predict_hold(&g, 0.0f, 0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f, false, age_ms, last_frame_ms + age_ms, &predicted);
        check_true("超过新鲜窗口后衰减权限单调下降", predicted.authority < previous_authority);
        previous_authority = predicted.authority;
        if (!g.predict_initialized) {
            first_exit_ms = age_ms;
            check_near("预测退出后俯仰归零", predicted.q_cmd, 0.0f, 1.0e-6f);
            check_near("预测退出后偏航归零", predicted.r_cmd, 0.0f, 1.0e-6f);
            break;
        }
    }
    check_true("误差硬上限仍在原有约 155 ms 处退出", first_exit_ms == 155U);

    update(&g, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.035f, 0U, 2000U, &fresh);
    guidance_predict_hold(&g, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false,
        5U, 2000U + DART_GUIDANCE_PREDICT_MAX_STEP_MS + 1U, &predicted);
    check_true("控制周期间隔保护仍有效", !g.predict_initialized);
    check_near("控制间隔超限后权限归零", predicted.authority, 0.0f, 1.0e-6f);
}

int main(void)
{
    test_stationary_bearing();
    test_real_los_motion();
    test_changing_body_rate();
    test_capture_roll();
    test_rotated_gyro_compensation();
    test_normal_frame_prediction();
    if (failure_count != 0) return EXIT_FAILURE;
    puts("相对与惯性视线状态、滚转时间回推、正常帧间预测及丢失保护检查通过。");
    return EXIT_SUCCESS;
}
