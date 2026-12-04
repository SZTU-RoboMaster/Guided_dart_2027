#include "guidance.h"
#include "rate_control.h"
#include "control_allocation.h"
#include "dart_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failure_count;

static void check_near(const char *name, float actual, float expected, float tolerance)
{
  if (!isfinite(actual) || fabsf(actual - expected) > tolerance) {
    fprintf(stderr, "%s: 实际 %.8f，期望 %.8f\n", name, actual, expected);
    failure_count++;
  }
}

static float effective_max_gain(float reference_s, float gain_max)
{
  return fminf(reference_s / DART_GUIDANCE_TGO_MIN_S, gain_max);
}

static float expected_gain(float tgo_s, float reference_s, float gain_max)
{
  return fminf(reference_s / fmaxf(tgo_s, DART_GUIDANCE_TGO_MIN_S), gain_max);
}

static void test_gain_response(void)
{
  /* 选择分母下限和最大增益之外的两个时刻，验证时间减半后的指令比例。 */
  const float near_s = fmaxf(2.0f * DART_GUIDANCE_TGO_MIN_S,
      fmaxf(2.0f * DART_GUIDANCE_TGO_PITCH_REFERENCE_S / DART_GUIDANCE_TGO_PITCH_GAIN_MAX,
            2.0f * DART_GUIDANCE_TGO_YAW_REFERENCE_S / DART_GUIDANCE_TGO_YAW_GAIN_MAX));
  float far_q = 0.02f, far_r = -0.03f;
  float near_q = far_q, near_r = far_r;
  guidance_apply_tgo_gain(2.0f * near_s, &far_q, &far_r);
  guidance_apply_tgo_gain(near_s, &near_q, &near_r);
  check_near("时间减半时俯仰指令加倍", near_q, 2.0f * far_q, 1.0e-6f);
  check_near("时间减半时偏航指令加倍", near_r, 2.0f * far_r, 1.0e-6f);

  float q_cmd = 0.02f, r_cmd = -0.03f;
  guidance_apply_tgo_gain(0.0f, &q_cmd, &r_cmd);
  check_near("零时间的俯仰增益受限", q_cmd,
      0.02f * effective_max_gain(DART_GUIDANCE_TGO_PITCH_REFERENCE_S,
                                DART_GUIDANCE_TGO_PITCH_GAIN_MAX), 1.0e-6f);
  check_near("零时间的偏航增益受限", r_cmd,
      -0.03f * effective_max_gain(DART_GUIDANCE_TGO_YAW_REFERENCE_S,
                                 DART_GUIDANCE_TGO_YAW_GAIN_MAX), 1.0e-6f);

  const float invalid_times[] = {NAN, INFINITY, -INFINITY, -1.0f};
  for (unsigned i = 0; i < sizeof(invalid_times) / sizeof(invalid_times[0]); i++) {
    q_cmd = -0.02f;
    r_cmd = 0.03f;
    guidance_apply_tgo_gain(invalid_times[i], &q_cmd, &r_cmd);
    check_near("无效时间使用中性俯仰增益", q_cmd, -0.02f, 1.0e-6f);
    check_near("无效时间使用中性偏航增益", r_cmd, 0.03f, 1.0e-6f);
  }

  q_cmd = 100.0f / effective_max_gain(DART_GUIDANCE_TGO_PITCH_REFERENCE_S,
                                    DART_GUIDANCE_TGO_PITCH_GAIN_MAX);
  r_cmd = -100.0f / effective_max_gain(DART_GUIDANCE_TGO_YAW_REFERENCE_S,
                                      DART_GUIDANCE_TGO_YAW_GAIN_MAX);
  guidance_apply_tgo_gain(1.0e-9f, &q_cmd, &r_cmd);
  check_near("最终俯仰角速度限幅", q_cmd, DART_GUIDANCE_RATE_LIMIT, 1.0e-6f);
  check_near("最终偏航角速度限幅", r_cmd, -DART_GUIDANCE_RATE_LIMIT, 1.0e-6f);

  /* 原四档的三个边界都应连续，最大增益拐点也不能跳变。 */
  const float boundaries[] = {0.5f, 1.5f, 3.0f,
      DART_GUIDANCE_TGO_PITCH_REFERENCE_S / DART_GUIDANCE_TGO_PITCH_GAIN_MAX,
      DART_GUIDANCE_TGO_YAW_REFERENCE_S / DART_GUIDANCE_TGO_YAW_GAIN_MAX};
  for (unsigned i = 0; i < sizeof(boundaries) / sizeof(boundaries[0]); i++) {
    float left_q = 0.02f, left_r = -0.03f;
    float right_q = left_q, right_r = left_r;
    const float epsilon_s = boundaries[i] * 1.0e-5f;
    guidance_apply_tgo_gain(boundaries[i] - epsilon_s, &left_q, &left_r);
    guidance_apply_tgo_gain(boundaries[i] + epsilon_s, &right_q, &right_r);
    check_near("原分档边界俯仰连续", left_q, right_q, 1.0e-5f);
    check_near("原分档边界偏航连续", left_r, right_r, 1.0e-5f);
  }
}

static void test_axis_parameters(void)
{
  /* 以相同基础指令覆盖两轴的参考时间和限幅拐点；不同配置可发现串轴使用参数。 */
  const float times_s[] = {
    DART_GUIDANCE_TGO_PITCH_REFERENCE_S,
    DART_GUIDANCE_TGO_YAW_REFERENCE_S,
    DART_GUIDANCE_TGO_PITCH_REFERENCE_S / DART_GUIDANCE_TGO_PITCH_GAIN_MAX,
    DART_GUIDANCE_TGO_YAW_REFERENCE_S / DART_GUIDANCE_TGO_YAW_GAIN_MAX
  };
  for (unsigned i = 0; i < sizeof(times_s) / sizeof(times_s[0]); i++) {
    float q_cmd = 0.01f, r_cmd = 0.01f;
    guidance_apply_tgo_gain(times_s[i], &q_cmd, &r_cmd);
    check_near("俯仰只使用俯仰参数", q_cmd,
        0.01f * expected_gain(times_s[i], DART_GUIDANCE_TGO_PITCH_REFERENCE_S,
                              DART_GUIDANCE_TGO_PITCH_GAIN_MAX), 1.0e-6f);
    check_near("偏航只使用偏航参数", r_cmd,
        0.01f * expected_gain(times_s[i], DART_GUIDANCE_TGO_YAW_REFERENCE_S,
                              DART_GUIDANCE_TGO_YAW_GAIN_MAX), 1.0e-6f);
  }
}

static void test_hold_history(void)
{
  guidance_t guidance;
  guidance_output_t first, repeated;
  guidance_init(&guidance);
  guidance.held_q_cmd = 0.04f;
  guidance.held_r_cmd = -0.05f;
  guidance.last_tgo_s = 0.6f;
  const uint32_t age_ms = (DART_VISION_FRESH_MS + DART_VISION_COAST_MS) / 2U;

  guidance_hold(&guidance, 0.0f, age_ms, &first);
  guidance_apply_tgo_gain(first.t_go_s, &first.q_cmd, &first.r_cmd);
  for (int i = 0; i < 20; i++) {
    guidance_hold(&guidance, 0.0f, age_ms, &repeated);
    guidance_apply_tgo_gain(repeated.t_go_s, &repeated.q_cmd, &repeated.r_cmd);
    check_near("重复保持不累乘俯仰增益", repeated.q_cmd, first.q_cmd, 1.0e-6f);
    check_near("重复保持不累乘偏航增益", repeated.r_cmd, first.r_cmd, 1.0e-6f);
  }
  check_near("俯仰保持历史保存基础值", guidance.held_q_cmd, 0.04f, 1.0e-6f);
  check_near("偏航保持历史保存基础值", guidance.held_r_cmd, -0.05f, 1.0e-6f);

  guidance_hold(&guidance, 0.0f, DART_VISION_COAST_MS + 1U, &repeated);
  guidance_apply_tgo_gain(repeated.t_go_s, &repeated.q_cmd, &repeated.r_cmd);
  check_near("保持衰减结束后俯仰归零", repeated.q_cmd, 0.0f, 1.0e-6f);
  check_near("保持衰减结束后偏航归零", repeated.r_cmd, 0.0f, 1.0e-6f);

  guidance.predict_initialized = true;
  guidance.predict_last_tick_ms = 100U;
  guidance_predict_hold(&guidance, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, false, DART_GUIDANCE_PREDICT_HOLD_MAX_MS + 1U, 105U, &repeated);
  guidance_apply_tgo_gain(repeated.t_go_s, &repeated.q_cmd, &repeated.r_cmd);
  check_near("预测超时后俯仰归零", repeated.q_cmd, 0.0f, 1.0e-6f);
  check_near("预测超时后偏航归零", repeated.r_cmd, 0.0f, 1.0e-6f);
}

static void test_close_target_hold(void)
{
  guidance_t guidance;
  guidance_output_t fresh, held;
  vision_frame_t frame = {0};
  frame.cx = (int16_t)DART_CAMERA_CX_PX;
  frame.cy = (int16_t)DART_CAMERA_CY_PX;
  frame.radius_px = 3U;
  frame.distance_dm = 3U;
  frame.confidence = 100U;
  frame.flags = VISION_FLAG_VALID;
  guidance_init(&guidance);
  if (!guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      5.0f, 0.0f, 0.0f, false, 0.0f, 0.02f, 0U, 100U, &fresh)) {
    fprintf(stderr, "近距有效帧未生成估计\n");
    failure_count++;
    return;
  }
  check_near("距离三分米速度五米每秒的剩余时间", fresh.t_go_s, 0.06f, 1.0e-6f);
  float fresh_pitch_gain, fresh_yaw_gain;
  guidance_get_tgo_gains(fresh.t_go_s, &fresh_pitch_gain, &fresh_yaw_gain);

  /* 回放新帧之后的控制周期，普通保持不应把六十毫秒抬回三百毫秒。 */
  const uint32_t ages_ms[] = {0U, 5U, 10U, 20U, 35U, 100U};
  for (unsigned i = 0; i < sizeof(ages_ms) / sizeof(ages_ms[0]); i++) {
    guidance_hold(&guidance, 0.0f, ages_ms[i], &held);
    check_near("普通保持不向上抬高近距剩余时间", held.t_go_s,
        fmaxf(0.06f - (float)ages_ms[i] * 0.001f,
              DART_GUIDANCE_TGO_EST_MIN_S), 1.0e-6f);
    float held_pitch_gain, held_yaw_gain;
    guidance_get_tgo_gains(held.t_go_s, &held_pitch_gain, &held_yaw_gain);
    if (held_pitch_gain + 1.0e-6f < fresh_pitch_gain
        || held_yaw_gain + 1.0e-6f < fresh_yaw_gain) {
      fprintf(stderr, "近距保持的反比倍率不应突然降低\n");
      failure_count++;
    }
  }

  /* 预测模式和两种退出路径也必须使用同一时间范围。 */
  guidance_predict_hold(&guidance, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, false, 5U, 105U, &held);
  const float expected_predict_s = 0.055f - DART_CAMERA_PIPELINE_DELAY_S;
  check_near("预测保持不向上抬高近距剩余时间", held.t_go_s, expected_predict_s, 1.0e-6f);

  guidance.predict_initialized = false;
  guidance_predict_hold(&guidance, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, false, 5U, 110U, &held);
  check_near("预测未初始化时保持近距剩余时间", held.t_go_s, expected_predict_s, 1.0e-6f);
  check_near("预测未初始化时俯仰归零", held.q_cmd, 0.0f, 1.0e-6f);
  check_near("预测未初始化时偏航归零", held.r_cmd, 0.0f, 1.0e-6f);

  guidance.predict_initialized = true;
  guidance.predict_last_tick_ms = 100U;
  guidance.predict_yaw_los = 1.0f;
  guidance_predict_hold(&guidance, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, false, 5U, 105U, &held);
  check_near("预测角度超限时保持近距剩余时间", held.t_go_s, expected_predict_s, 1.0e-6f);
  check_near("预测角度超限时俯仰归零", held.q_cmd, 0.0f, 1.0e-6f);
  check_near("预测角度超限时偏航归零", held.r_cmd, 0.0f, 1.0e-6f);
  guidance.predict_initialized = true;
  guidance.predict_last_tick_ms = 100U;
  guidance_predict_hold(&guidance, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, false, DART_GUIDANCE_PREDICT_HOLD_MAX_MS + 1U, 105U, &held);
  check_near("预测超时沿用统一时间下限", held.t_go_s, DART_GUIDANCE_TGO_EST_MIN_S, 1.0e-6f);
  check_near("保持计算不覆盖新帧时间基准", guidance.last_tgo_s, fresh.t_go_s, 1.0e-6f);
}

static void test_tgo_limits(void)
{
  guidance_t guidance;
  guidance_output_t output;
  vision_frame_t frame = {0};
  frame.cx = (int16_t)DART_CAMERA_CX_PX;
  frame.cy = (int16_t)DART_CAMERA_CY_PX;
  frame.radius_px = 3U;
  frame.distance_dm = 1U;
  frame.confidence = 100U;
  frame.flags = VISION_FLAG_VALID;
  guidance_init(&guidance);
  (void)guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      100.0f, 0.0f, 0.0f, false, 0.0f, 0.02f, 0U, 100U, &output);
  check_near("新视觉帧使用统一时间下限", output.t_go_s, DART_GUIDANCE_TGO_EST_MIN_S, 1.0e-6f);
  frame.distance_dm = 999U;
  (void)guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, false, 0.0f, 0.02f, 0U, 120U, &output);
  check_near("新视觉帧使用统一时间上限", output.t_go_s, DART_GUIDANCE_TGO_EST_MAX_S, 1.0e-6f);

  /* 无距离且首帧无尺寸增长率时，验证模型兜底的相同范围。 */
  frame.distance_dm = 0U;
  guidance_init(&guidance);
  (void)guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, false, 0.0f, 0.02f, 0U, 100U, &output);
  check_near("模型兜底使用统一时间上限", output.t_go_s, DART_GUIDANCE_TGO_EST_MAX_S, 1.0e-6f);
  guidance_init(&guidance);
  (void)guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, false, 1000.0f, 0.02f, 0U, 100U, &output);
  check_near("模型兜底使用统一时间下限", output.t_go_s, DART_GUIDANCE_TGO_EST_MIN_S, 1.0e-6f);
}

static float visual_to_servo(uint16_t distance_dm, float *scheduled_q, float *scheduled_r)
{
  guidance_t guidance;
  guidance_output_t output;
  rate_controller_t controller;
  control_allocator_t allocator;
  vision_frame_t frame = {0};
  frame.cx = (int16_t)(DART_CAMERA_CX_PX + 1.0f);
  frame.cy = (int16_t)(DART_CAMERA_CY_PX + 1.0f);
  frame.radius_px = 3U;
  frame.distance_dm = distance_dm;
  frame.confidence = 100U;
  frame.flags = VISION_FLAG_VALID;

  guidance_init(&guidance);
  if (!guidance_update(&guidance, &frame, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      10.0f, 0.0f, 0.0f, false, 0.0f, 0.02f, 0U, 100U, &output)) {
    fprintf(stderr, "有效视觉帧未生成指令\n");
    failure_count++;
    return NAN;
  }
  const float base_q = output.q_cmd;
  const float base_r = output.r_cmd;
  guidance_apply_tgo_gain(output.t_go_s, &output.q_cmd, &output.r_cmd);
  check_near("新帧俯仰历史仍保存基础指令", guidance.held_q_cmd, base_q, 1.0e-6f);
  check_near("新帧偏航历史仍保存基础指令", guidance.held_r_cmd, base_r, 1.0e-6f);
  *scheduled_q = output.q_cmd;
  *scheduled_r = output.r_cmd;

  rate_control_init(&controller, DART_CONTROL_DT,
      DART_RATE_KP_P, DART_RATE_KP_Q, DART_RATE_KP_R,
      DART_RATE_KD_P, DART_RATE_KD_Q, DART_RATE_KD_R);
  rate_control_set_limit(&controller, DART_MOMENT_LIMIT);
  float mx, my, mz;
  rate_control_update(&controller, output.p_cmd, output.q_cmd, output.r_cmd,
      0.0f, 0.0f, 0.0f, &mx, &my, &mz);
  ca_init(&allocator, DART_CONTROL_DT);
  float delta[CA_NUM_SERVOS];
  bool saturated;
  ca_allocate(&allocator, mx, my, mz, 10.0f, delta, &saturated);
  if (saturated) {
    fprintf(stderr, "小偏差链路测试意外触发舵面限幅\n");
    failure_count++;
  }
  return delta[0];
}

static void test_visual_to_servo(void)
{
  /* 同一视觉偏差和速度，只改变视觉距离；覆盖制导、内环和实际分配器。 */
  float reference_q, near_q, terminal_q;
  float reference_r, near_r, terminal_r;
  const float reference_delta = visual_to_servo(100U, &reference_q, &reference_r);
  const float near_delta = visual_to_servo(50U, &near_q, &near_r);
  const float terminal_delta = visual_to_servo(20U, &terminal_q, &terminal_r);
  const float reference_pitch_gain = expected_gain(1.0f,
      DART_GUIDANCE_TGO_PITCH_REFERENCE_S, DART_GUIDANCE_TGO_PITCH_GAIN_MAX);
  const float reference_yaw_gain = expected_gain(1.0f,
      DART_GUIDANCE_TGO_YAW_REFERENCE_S, DART_GUIDANCE_TGO_YAW_GAIN_MAX);
  const float near_pitch_ratio = expected_gain(0.5f,
      DART_GUIDANCE_TGO_PITCH_REFERENCE_S, DART_GUIDANCE_TGO_PITCH_GAIN_MAX)
      / reference_pitch_gain;
  const float near_yaw_ratio = expected_gain(0.5f,
      DART_GUIDANCE_TGO_YAW_REFERENCE_S, DART_GUIDANCE_TGO_YAW_GAIN_MAX)
      / reference_yaw_gain;
  const float terminal_pitch_ratio = expected_gain(0.2f,
      DART_GUIDANCE_TGO_PITCH_REFERENCE_S, DART_GUIDANCE_TGO_PITCH_GAIN_MAX)
      / reference_pitch_gain;
  const float terminal_yaw_ratio = expected_gain(0.2f,
      DART_GUIDANCE_TGO_YAW_REFERENCE_S, DART_GUIDANCE_TGO_YAW_GAIN_MAX)
      / reference_yaw_gain;
  check_near("接近目标后俯仰使用独立增益", near_q, near_pitch_ratio * reference_q, 1.0e-6f);
  check_near("接近目标后偏航使用独立增益", near_r, near_yaw_ratio * reference_r, 1.0e-6f);
  check_near("实际偏航舵偏随独立增益变化", near_delta, near_yaw_ratio * reference_delta, 1.0e-6f);
  check_near("末端俯仰指令符合独立调度", terminal_q,
      terminal_pitch_ratio * reference_q, 1.0e-6f);
  check_near("末端偏航指令符合独立调度", terminal_r,
      terminal_yaw_ratio * reference_r, 1.0e-6f);
  check_near("末端舵偏符合独立调度", terminal_delta,
      terminal_yaw_ratio * reference_delta, 1.0e-6f);
}

int main(void)
{
  test_gain_response();
  test_axis_parameters();
  test_hold_history();
  test_close_target_hold();
  test_tgo_limits();
  test_visual_to_servo();
  if (failure_count != 0) return EXIT_FAILURE;
  puts("两轴独立增益、近距帧间时间、统一限幅、保持历史及视觉到舵面链路检查通过。");
  return EXIT_SUCCESS;
}
