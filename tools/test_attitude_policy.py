"""编译实际姿态调用片段，对照旧本地策略和 master 的飞行保护。"""

from pathlib import Path
import shutil
import subprocess
import tempfile


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    app = root if (root / "component").is_dir() else root / "app"
    gcc = shutil.which("gcc")
    if not gcc:
        raise SystemExit("需要主机 gcc；不能用 arm-none-eabi-gcc 运行此测试")
    source = (app / "component/dart_control.c").read_text(encoding="utf-8-sig")
    # 提取实际生产分支，避免测试只验证一份与固件无关的门控副本。
    begin = source.index("static float acceleration_correction_weight(")
    finish = source.index("\n}\n", begin) + 3
    weight = source[begin:finish]
    process = source[source.index("void dart_control_process(void)"):]
    begin = process.index("    const float gyro_mag =")
    finish = process.index("    data.roll =", begin)
    update = process[begin:finish]
    program = r'''
#include "ahrs.h"
#include "dart_config.h"
#include "dart_data.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static ahrs_t ahrs;
static dart_data_t data;
static flight_state_t flight_state;
@WEIGHT@
static void production_update(void) {
@UPDATE@
}

/* 固定回归基线：master f96c166 的阶段权重及修正前本地的两个门控。 */
static void baseline_update(int old_local) {
    const float ratio = data.accel_mag / 9.80665f;
    float weight = ratio < 0.86f || ratio > 1.14f ? 0.0f
        : (flight_state.phase == PHASE_IDLE || flight_state.phase == PHASE_ARMED ? 1.0f
           : (flight_state.phase == PHASE_LAUNCH ? 0.0f : 0.01f));
    float p = data.p, q = data.q, r = data.r;
    const float rate = sqrtf(p*p + q*q + r*r);
    if (old_local) {
        if (ratio >= 0.86f && ratio <= 1.14f
            && (rate <= 0.08f || flight_state.phase == PHASE_END)) weight = 1.0f;
        if (fabsf(data.accel_mag - 9.80665f) < 0.25f && rate < 0.015f) p = q = r = 0.0f;
    }
    ahrs_update_weighted(&ahrs, p, q, r, data.ax, data.ay, data.az, weight);
}

static void run(int mode, int phase, float ax, float r, float result[3]) {
    memset(&data, 0, sizeof(data));
    flight_state.phase = (flight_phase_t)phase;
    data.ax = ax; data.az = -9.80665f; data.r = r;
    data.accel_mag = hypotf(ax, data.az);
    ahrs_init(&ahrs, DART_AHRS_KP_GROUND, DART_AHRS_KI_GROUND, DART_CONTROL_DT);
    for (int i = 0; i < 200; ++i) {
        if (mode == 2) production_update();
        else baseline_update(mode == 1);
    }
    const float degrees = 57.295779513f;
    result[0] = ahrs_get_roll(&ahrs) * degrees;
    result[1] = ahrs_get_pitch(&ahrs) * degrees;
    result[2] = ahrs_get_yaw(&ahrs) * degrees;
}

int main(void) {
    float master[3], old[3], current[3];
    const float accel_cases[] = {0.0f, 2.0f, 8.0f};
    const float rate_cases[] = {0.0f, 0.01f, 0.015f, 0.02f, 0.08f, 0.081f, 1.0f, 10.0f};
    /* 六个飞行阶段的输出应与 master 一致，不因低角速度提高重力权重。 */
    for (int phase = PHASE_LAUNCH; phase <= PHASE_FAILSAFE; ++phase) {
        for (unsigned a = 0; a < sizeof(accel_cases)/sizeof(accel_cases[0]); ++a) {
            for (unsigned r = 0; r < sizeof(rate_cases)/sizeof(rate_cases[0]); ++r) {
                run(0, phase, accel_cases[a], rate_cases[r], master);
                run(2, phase, accel_cases[a], rate_cases[r], current);
                for (int axis = 0; axis < 3; ++axis) {
                    if (!isfinite(current[axis]) || fabsf(current[axis]-master[axis]) > 0.0001f) {
                        fprintf(stderr, "飞行阶段与 master 不一致: phase=%d axis=%d\n", phase, axis);
                        return 1;
                    }
                }
            }
        }
    }
    /* 地面及结束态仍抑制微小恒定偏航零偏；运动超过阈值时必须恢复积分。 */
    const int ground[] = {PHASE_IDLE, PHASE_ARMED, PHASE_END};
    for (unsigned i = 0; i < sizeof(ground)/sizeof(ground[0]); ++i) {
        run(2, ground[i], 0.0f, 0.01f, current);
        if (fabsf(current[2]) > 0.0001f) return 2;
        run(2, ground[i], 0.0f, 0.02f, current);
        if (fabsf(current[2] - 1.145915f) > 0.001f) return 3;
    }
    const struct { const char *name; int phase; float ax, r; int axis; } cases[] = {
        {"缓慢偏航", PHASE_GUIDE, 0.0f, 0.01f, 2},
        {"水平平移", PHASE_GUIDE, 2.0f, 0.0f, 1},
        {"发射时平移", PHASE_LAUNCH, 2.0f, 0.0f, 1},
        {"地面偏航零偏", PHASE_ARMED, 0.0f, 0.01f, 2},
        {"较快偏航", PHASE_GUIDE, 0.0f, 1.0f, 2},
    };
    puts("一秒合成输入，角度单位为度：master / 修改前本地 / 修改后本地");
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        run(0, cases[i].phase, cases[i].ax, cases[i].r, master);
        run(1, cases[i].phase, cases[i].ax, cases[i].r, old);
        run(2, cases[i].phase, cases[i].ax, cases[i].r, current);
        printf("%s: %.6f / %.6f / %.6f\n", cases[i].name,
               master[cases[i].axis], old[cases[i].axis], current[cases[i].axis]);
    }
    puts("AHRS policy comparison tests passed (144 flight cases, 6 ground checks)");
    return 0;
}
'''.replace("@WEIGHT@", weight).replace("@UPDATE@", update)
    with tempfile.TemporaryDirectory(prefix="dart-ahrs-test-") as folder:
        harness = Path(folder) / "attitude_policy.c"
        executable = Path(folder) / "attitude_policy.exe"
        harness.write_text(program, encoding="utf-8")
        subprocess.run([gcc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        f"-I{app / 'component'}", str(harness),
                        str(app / "component/ahrs.c"), "-lm", "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
