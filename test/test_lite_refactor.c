#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "control_config.h"
#include "esc.h"
#include "fast_math.h"
#include "gray_sensor.h"
#include "line_follow.h"
#include "motion_config.h"
#include "odometry.h"
#include "route.h"
#include "speed_control.h"
#include "tilt_guard.h"

static bool nearf(float a, float b, float tol)
{
    return isfinite(a) && isfinite(b) && fabsf(a - b) <= tol;
}

static void test_esc_ramp_and_interlock(void)
{
    EscRamp ramp;
    esc_ramp_init(&ramp);

    assert(nearf(ESC_PRECHARGE_TIME_S, 3.0f, 1e-4f));

    /* 待机与非法输入恒为 0 */
    assert(esc_ramp_update(&ramp, false, 0.8f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f) == 0.0f);
    assert(!ramp.active && !ramp.precharge_done);

    /* START 预增压：3.0 s 内按 ESC_PRECHARGE_THROTTLE 爬升，未满时间 precharge_done=false */
    float out = 0.0f;
    for (int i = 0; i < 1499; ++i) { /* 2998 ms */
        out = esc_ramp_update(&ramp, true, 0.90f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f);
    }
    assert(ramp.active && !ramp.precharge_done);
    assert(nearf(out, ESC_PRECHARGE_THROTTLE, 0.01f));

    /* 再跑 4 ms（累计 3.002 s）-> 完成预增压并向目标 0.90 爬升 */
    for (int i = 0; i < 2; ++i) {
        out = esc_ramp_update(&ramp, true, 0.90f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f);
    }
    assert(ramp.precharge_done);
    assert(out > ESC_PRECHARGE_THROTTLE && out <= 0.90f);

    /* 继续推进至 0.90 稳态，再验证直道回落到 0.40 */
    for (int i = 0; i < 100; ++i) {
        out = esc_ramp_update(&ramp, true, 0.90f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f);
    }
    assert(nearf(out, 0.90f, 0.005f));
    for (int i = 0; i < 200; ++i) {
        out = esc_ramp_update(&ramp, true, 0.40f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f);
    }
    assert(nearf(out, 0.40f, 0.005f));

    /* 急停/失能立即归零（无慢降延迟） */
    out = esc_ramp_update(&ramp, false, 0.85f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, 3.5f, 0.002f);
    assert(out == 0.0f && !ramp.active && !ramp.precharge_done);

    /* BLHeli_S 单向 (1000~2000 us) 默认映射与可选双向 (1500~2000 us) 兼容映射及越界/NaN 保护 */
    assert(esc_throttle_to_pulse_us(0.0f, 1000U, 2000U) == 1000U);
    assert(esc_throttle_to_pulse_us(0.5f, 1000U, 2000U) == 1500U);
    assert(esc_throttle_to_pulse_us(1.0f, 1000U, 2000U) == 2000U);
    assert(esc_throttle_to_pulse_us(-0.3f, 1000U, 2000U) == 1000U);
    assert(esc_throttle_to_pulse_us(NAN, 1000U, 2000U) == 1000U);
    assert(esc_throttle_to_pulse_us(1.5f, 1000U, 2000U) == 2000U);
    assert(esc_throttle_to_pulse_us(0.5f, 1000U, 1000U) == 1000U);
    assert(esc_throttle_to_pulse_us(0.0f, 1500U, 2000U) == 1500U);
    assert(esc_throttle_to_pulse_us(0.5f, 1500U, 2000U) == 1750U);
    assert(esc_throttle_to_pulse_us(1.0f, 1500U, 2000U) == 2000U);
    assert(esc_throttle_to_pulse_us(-0.3f, 1500U, 2000U) == 1500U);
    assert(esc_throttle_to_pulse_us(NAN, 1500U, 2000U) == 1500U);
    assert(esc_throttle_to_pulse_us(1.5f, 1500U, 2000U) == 2000U);
    assert(esc_throttle_to_pulse_us(0.5f, 1500U, 1500U) == 1500U);
    assert(esc_throttle_to_pulse_us(ESC_PRECHARGE_THROTTLE, 1000U, 2000U) == 1600U);
    assert(esc_throttle_to_pulse_us(ESC_CRUISE_THROTTLE, 1000U, 2000U) == 1600U);
    assert(esc_throttle_to_pulse_us(ESC_BRAKE_THROTTLE, 1000U, 2000U) == 1600U);
    assert(esc_throttle_to_pulse_us(ESC_CORNER_THROTTLE, 1000U, 2000U) == 1600U);
    printf("  [PASS] ESC precharge, dynamic throttle ramp, BLHeli_S pulse mapping, and emergency cutoff\n");
}

static void test_tilt_guard_vertical_and_inverted(void)
{
    /* 1. 竖直立装（反面朝前、正面朝后）：重力沿 Y 轴 (0, 1, 0) */
    TiltGuard g;
    memset(&g, 0, sizeof(g));
    assert(tilt_guard_set_baseline(&g, 0.0f, 1.0f, 0.0f));
    assert(g.baseline_valid);

    /* 正常静止竖装 -> 倾角 ~0°，不触发 */
    for (int i = 0; i < 50; ++i) {
        assert(tilt_guard_update(&g, 0.0f, 1.0f, 0.0f, 0.002f));
    }
    assert(!g.tripped && g.pitch_deg < 1.0f && g.can_restart);

    /* 倾斜 25° -> 小于 40° 不触发 */
    float rad25 = 25.0f * 0.0174532925f;
    for (int i = 0; i < 100; ++i) {
        assert(tilt_guard_update(&g, sinf(rad25), cosf(rad25), 0.0f, 0.002f));
    }
    assert(!g.tripped && nearf(g.pitch_deg, 25.0f, 2.0f));

    /* 拿起倾斜 55° 持续 >50 ms -> 必须锁存 tripped */
    float rad55 = 55.0f * 0.0174532925f;
    for (int i = 0; i < 100; ++i) {
        assert(tilt_guard_update(&g, 0.0f, cosf(rad55), sinf(rad55), 0.002f));
    }
    assert(g.tripped && !g.can_restart);
    assert(!tilt_guard_acknowledge(&g));

    /* 放回水平并静止稳定后可人工确认解除 */
    for (int i = 0; i < 100; ++i) {
        assert(tilt_guard_update(&g, 0.0f, 1.0f, 0.0f, 0.002f));
    }
    assert(g.can_restart && tilt_guard_acknowledge(&g));
    assert(!g.tripped);

    /* 2. 兼容无基线旧模式（水平倒置 X 轴俯仰） */
    TiltGuard legacy;
    memset(&legacy, 0, sizeof(legacy));
    for (int i = 0; i < 100; ++i) {
        assert(tilt_guard_update(&legacy, sinf(rad55), 0.0f, -cosf(rad55), 0.002f));
    }
    assert(legacy.tripped);
    printf("  [PASS] 3D orientation-independent TiltGuard (vertical & legacy modes)\n");
}

static void test_odometry_25mm_1000line_500hz(void)
{
    Odometry o;
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    odometry_init(&o, cal);
    assert(o.ready);
    assert(nearf(o.sensor_x_cm, GRAY_FORWARD_OFFSET_CM, 0.01f));

    /* 首帧基准 */
    uint16_t cnt = 0;
    assert(odometry_update_with_heading(&o, (EncoderCounts){cnt, cnt}, 0.002f, true, 0.0f));

    /* 模拟 200 步完成整 1 圈（10000 counts/rev 时 50 counts/2ms = π*2.5 cm ≈ 7.854 cm） */
    uint16_t step_counts = (uint16_t)(LEFT_COUNTS_PER_WHEEL_REV / 200.0f + 0.5f);
    for (int i = 0; i < 200; ++i) {
        cnt = (uint16_t)(cnt + step_counts);
        assert(odometry_update_with_heading(&o, (EncoderCounts){cnt, cnt}, 0.002f, true, 0.0f));
    }
    assert(nearf(o.distance_cm, 3.14159265f * LEFT_WHEEL_DIAMETER_CM, 0.02f));
    /* 整 1 圈耗时 0.4 s -> 2.5 rev/s * 7.854 = 19.635 cm/s */
    assert(nearf(o.left_speed_cm_s, 19.635f, 0.5f));

    /* 高速 300 cm/s 检验（10000 counts/rev 时约 764 counts/2ms）不溢出不报跳变 */
    uint16_t fast_counts = (uint16_t)(300.0f * 0.002f /
        (3.14159265f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) + 0.5f);
    for (int i = 0; i < 50; ++i) {
        cnt = (uint16_t)(cnt + fast_counts);
        assert(odometry_update_with_heading(&o, (EncoderCounts){cnt, cnt}, 0.002f, true, 0.0f));
    }
    assert(o.left_speed_cm_s > 280.0f && o.left_speed_cm_s < 320.0f);
    printf("  [PASS] 25mm wheel + 1000-line 1:10 encoder @ 500 Hz odometry\n");
}

static void test_speed_control_steer_priority(void)
{
    SpeedControl sc;
    speed_control_init(&sc);
    MotorCommand cmd;
    /* 高速右转需求：左轮目标 280 cm/s（超出 240 cm/s 满速），右轮目标 200 cm/s；
     * 实测两轮均为 220 cm/s -> 左轮 PWM 触顶 255 且有正余量，转向优先应压低右轮保留差模！ */
    assert(speed_control_update_decel(&sc, 280.0f, 200.0f, 220.0f, 220.0f,
                                      0.002f, false, false, &cmd));
    assert(cmd.enabled);
    assert(nearf(cmd.left, MOTOR_PWM_LIMIT, 0.1f));
    /* 无转向优先时右轮 PWM ≈ 200*(255/240) - 1.2*20 ≈ 188.5；转向优先应显著压低右轮 */
    float no_prio_right = 200.0f * SPEED_FEEDFORWARD + SPEED_KP * (200.0f - 220.0f);
    assert(cmd.right < no_prio_right - 20.0f);
    printf("  [PASS] Speed control steer-priority saturation (L=%.1f, R=%.1f < %.1f)\n",
           cmd.left, cmd.right, no_prio_right);
}

static void test_lite_corner_arc_and_esc_coordination(void)
{
    static const RouteStep steps[] = {
        { 90.0f, 1, CUSTOM_TURN, 200, 80.0f, 90.0f, true, 5.5f, 0.0f },
        { 80.0f, 1, STOP, 140, 60.0f, 0.0f, false, 0.0f, 0.0f }
    };
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    LineFollow f;
    line_follow_init(&f, cal, steps, 2U, NULL, NULL);
    /* IDLE 阶段 ESC 推荐油门必须为 0 */
    assert(line_follow_recommended_esc_throttle(&f) == 0.0f);

    GraySensor gs;
    gray_sensor_init(&gs);
    uint32_t now_ms = 0U;
    float dt = 0.002f;
    float l_cm = 0.0f, r_cm = 0.0f, heading = 0.0f;
    float cm_per_cnt = 3.14159265f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV;
    bool arc_seen = false, cleared_turn = false;
    float min_inner_target = 999.0f;
    float corner_esc = 0.0f;

    /* 模拟 500 Hz 闭环直行 -> 门禁达标遇右转角点 -> R=11.5 cm 圆弧过 90° 弯 */
    for (int step = 0; step < 3000; ++step) {
        now_ms = (uint32_t)(step * 2);
        /* 简单一阶动力学模拟：轮速紧跟目标 */
        float vl = f.state == LINE_IDLE ? 0.0f : f.left_target_cm_s;
        float vr = f.state == LINE_IDLE ? 0.0f : f.right_target_cm_s;
        l_cm += vl * dt;
        r_cm += vr * dt;
        heading += (vl - vr) * dt / WHEEL_TRACK_CM * ODOMETRY_HEADING_SCALE;
        EncoderCounts ec = {
            (uint16_t)((int32_t)(l_cm / cm_per_cnt)),
            (uint16_t)((int32_t)(r_cm / cm_per_cnt))
        };
        /* 中心线 0x18 (白线反相 -> raw ~0x18 = 0xE7)；到角点距离给右分支 0xF0 (~0xF0 = 0x0F) */
        float d_avg = 0.5f * (l_cm + r_cm);
        uint8_t line_mask = 0x18U;
        if (f.route.index == 0U && d_avg + GRAY_FORWARD_OFFSET_CM >= 88.0f &&
            d_avg + GRAY_FORWARD_OFFSET_CM <= 95.0f && f.route.state != ROUTE_EXECUTING) {
            line_mask = 0xF8U; /* 中心 + 右侧强分支 */
        }
        uint8_t raw = GRAY_INVERT_ENABLED ? (uint8_t)~line_mask : line_mask;
        GrayObservation obs = gray_sensor_update(&gs, raw,
            line_follow_have_recent_position(&f, now_ms), f.reliable_position);
        bool req_start = (step == 5);
        line_follow_update_heading_sample(&f, obs, ec, now_ms, dt, req_start,
                                          HEADING_SAMPLE_OK, heading);
        if (f.route.state == ROUTE_EXECUTING && f.route.arc_active) {
            arc_seen = true;
            if (f.right_target_cm_s < min_inner_target) min_inner_target = f.right_target_cm_s;
            float rec = line_follow_recommended_esc_throttle(&f);
            if (rec > corner_esc) corner_esc = rec;
        }
        if (f.route.index == 1U) {
            cleared_turn = true;
            break;
        }
        assert(f.state != LINE_STOPPED);
    }
    assert(arc_seen);
    assert(cleared_turn);
    assert(min_inner_target > 5.0f); /* 滚动圆弧全程内轮正转不停止 */
    assert(nearf(corner_esc, ESC_CORNER_THROTTLE, 0.01f));
    printf("  [PASS] 500Hz lite corner arc (R=%.1fcm, L=%.1fcm, min_inner=%.1f cm/s, esc=%.2f)\n",
           CORNER_ARC_RADIUS_CM, GRAY_FORWARD_OFFSET_CM, min_inner_target, corner_esc);
}

static void test_fast_math_primitives(void)
{
    assert(fast_isfinitef(0.0f) == 1);
    assert(fast_isfinitef(-0.0f) == 1);
    assert(fast_isfinitef(1.0e-40f) == 1);
    assert(fast_isfinitef(-1.0e-40f) == 1);
    assert(fast_isfinitef(3.4028234e38f) == 1);
    assert(fast_isfinitef(-3.4028234e38f) == 1);
    assert(fast_isfinitef(INFINITY) == 0);
    assert(fast_isfinitef(-INFINITY) == 0);
    assert(fast_isfinitef(NAN) == 0);
    assert(fast_isfinitef(-NAN) == 0);

    const float vals[] = {-INFINITY, -100.0f, -2.5f, -1.0f, -1.0e-40f, -0.0f,
                          0.0f, 1.0e-40f, 1.0f, 2.5f, 100.0f, INFINITY};
    size_t n = sizeof(vals) / sizeof(vals[0]);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            float a = vals[i], b = vals[j];
            float fmn = fast_fminf(a, b);
            float fmx = fast_fmaxf(a, b);
            float rmn = fminf(a, b);
            float rmx = fmaxf(a, b);
            assert(fmn == rmn && fmx == rmx);
        }
    }
    assert(signbit(fast_fminf(-0.0f, 0.0f)) != 0);
    assert(signbit(fast_fminf(0.0f, -0.0f)) != 0);
    assert(signbit(fast_fmaxf(-0.0f, 0.0f)) == 0);
    assert(signbit(fast_fmaxf(0.0f, -0.0f)) == 0);
    assert(fast_fminf(NAN, 3.0f) == 3.0f);
    assert(fast_fminf(3.0f, NAN) == 3.0f);
    assert(fast_fmaxf(NAN, -3.0f) == -3.0f);
    assert(fast_fmaxf(-3.0f, NAN) == -3.0f);
    assert(isnan(fast_fminf(NAN, NAN)));
    assert(isnan(fast_fmaxf(NAN, NAN)));
    printf("  [PASS] fast_math IEEE-754 isfinite/fminf/fmaxf edge cases\n");
}

int main(void)
{
    printf("Running stm32-car-lite refactor host tests...\n");
    test_fast_math_primitives();
    test_esc_ramp_and_interlock();
    test_tilt_guard_vertical_and_inverted();
    test_odometry_25mm_1000line_500hz();
    test_speed_control_steer_priority();
    test_lite_corner_arc_and_esc_coordination();
    printf("All stm32-car-lite refactor tests PASSED!\n");
    return 0;
}
