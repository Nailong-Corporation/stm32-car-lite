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

    assert(nearf(ESC_PRECHARGE_TIME_S, 1.0f, 1e-4f));

    /* 待机与非法输入恒为 0 */
    assert(esc_ramp_update(&ramp, false, 0.8f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, 0.002f) == 0.0f);
    assert(!ramp.active && !ramp.precharge_done);

    /* 模拟 2 ms 控制周期，浮点累计到 1 s 最多允许多一个周期。 */
    float out = 0.0f;
    for (int ms = 2; ms <= 1002 && !ramp.precharge_done; ms += 2) {
        out = esc_ramp_update(&ramp, true, ESC_CRUISE_THROTTLE, ESC_PRECHARGE_THROTTLE,
                              ESC_PRECHARGE_TIME_S, ESC_PRECHARGE_SLEW_PER_S, 0.002f);
        if (ms < 1000) assert(!ramp.precharge_done);
        if (ms == 500) assert(nearf(out, 0.05f, 0.001f));
    }
    assert(ramp.active && ramp.precharge_done);
    assert(nearf(out, 0.10f, 0.001f));

    /* 发车框内直行捕线，沿用预增压末值，约 168 ms 平滑升至巡航油门。 */
    LineFollow follow = {.state = LINE_GAP_HOLD, .start_line_seeking = true};
    float target = line_follow_recommended_esc_throttle(&follow);
    assert(target == ESC_CRUISE_THROTTLE);
    for (int ms = 2; ms <= 168; ms += 2) {
        float previous = out;
        out = esc_ramp_update(&ramp, true, target, ESC_PRECHARGE_THROTTLE,
                              ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, 0.002f);
        assert(out > previous && out - previous <= 0.00121f);
        if (ms == 100) assert(nearf(out, 0.16f, 0.001f));
    }
    assert(out == ESC_CRUISE_THROTTLE);

    /* 继续推进至稳态 -> 必须严格钳死在 ESC_MAX_THROTTLE (0.80f)，不得到达 0.90；再验证直道回落到 0.40 */
    for (int i = 0; i < 520; ++i) {
        out = esc_ramp_update(&ramp, true, 0.90f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, 0.002f);
    }
    assert(nearf(out, ESC_MAX_THROTTLE, 0.005f));
    assert(out <= 0.8001f);
    for (int i = 0; i < 350; ++i) {
        out = esc_ramp_update(&ramp, true, 0.40f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, 0.002f);
    }
    assert(nearf(out, 0.40f, 0.005f));

    /* 急停/失能立即归零（无慢降延迟） */
    out = esc_ramp_update(&ramp, false, 0.85f, ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, 0.002f);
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
    assert(nearf(ESC_MAX_THROTTLE, 0.80f, 1e-4f));
    assert(nearf(ESC_BRAKE_THROTTLE, 0.30f, 1e-4f));
    assert(nearf(ESC_CORNER_THROTTLE, 0.30f, 1e-4f));
    assert(esc_throttle_to_pulse_us(ESC_PRECHARGE_THROTTLE, 1000U, 2000U) == 1100U);
    assert(esc_throttle_to_pulse_us(ESC_CRUISE_THROTTLE, 1000U, 2000U) == 1200U);
    assert(esc_throttle_to_pulse_us(ESC_BRAKE_THROTTLE, 1000U, 2000U) == 1300U);
    assert(esc_throttle_to_pulse_us(ESC_CORNER_THROTTLE, 1000U, 2000U) == 1300U);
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
    float turn_right = cmd.right;
    /* 2. 直道满速双轮同饱和（微小纠偏 lt=240, rt=239, lm=rm=200）：
     * 仅保留真实差模（raw_l - raw_r ≈ 2.86 PWM），不得把纵向超调 (~72 PWM) 错扣到右轮！ */
    speed_control_reset(&sc);
    assert(speed_control_update_decel(&sc, 240.0f, 239.0f, 200.0f, 200.0f,
                                      0.002f, false, false, &cmd));
    assert(cmd.enabled);
    assert(nearf(cmd.left, MOTOR_PWM_LIMIT, 0.1f));
    assert(cmd.right > 250.0f && cmd.right < 254.0f);
    printf("  [PASS] Speed control steer-priority saturation (turn R=%.1f < %.1f; straight L=%.1f, R=%.1f)\n",
           turn_right, no_prio_right, cmd.left, cmd.right);
}

static void test_stop_sprint_esc_cutoff_and_no_brake_arc(void)
{
    /* 1. 末段 ROUTE_STOP_SPRINT：出弯回正前保负压，回正且 >=10 cm 且稳态后锁存归零，
     * 距终点 <=25 cm 与过终点丢线 CANDIDATE 期间均不重启风扇；多圈非末轮不关闭。 */
    static const RouteStep sprint_steps[] = {
        ROUTE_ARC_RIGHT_KEEP_R(60.0f, 130, 130.0f, -1, 14.0f),
        ROUTE_STOP_SPRINT(120.0f, 240),
    };
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    LineFollow f;
    line_follow_init(&f, cal, sprint_steps, 2U, NULL, NULL);
    assert(f.route.valid);
    assert(nearf(route_step_arc_radius_cm(&sprint_steps[0]), 14.0f, 1e-4f));
    assert(route_side_dash_keep_dir(&f.route) == -1);

    /* 验证非九宫格弯前不降速圆弧（cruise==turn==130, R=14）允许微小超调（134 cm/s）不触发 ROUTE_BRAKING；
     * 而大幅超调（155 cm/s）仍必须触发 ROUTE_BRAKING。 */
    {
        RoutePlanner p;
        route_init(&p, sprint_steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        GrayObservation center = {.kind = GRAY_VALID, .line_mask = 0x18U, .white_count = 2U, .region_count = 1U, .position = 0.0f};
        GrayObservation branch = {.kind = GRAY_VALID, .line_mask = 0xF8U, .white_count = 5U, .region_count = 1U, .position = 3.0f};
        route_set_speed(&p, 134.0f, 134.0f);
        for (int i = 0; i < 4; ++i) route_update(&p, center, 35.0f + 0.3f * (float)i, 0.0f, (uint32_t)(i * 2));
        for (int i = 0; i < 5; ++i) route_update(&p, branch, 42.0f + 0.3f * (float)i, 0.0f, (uint32_t)(10 + i * 2));
        assert(p.state == ROUTE_EXECUTING); /* 微小超调 134 <= 136.5 直接入弧，不急刹 */

        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 155.0f, 155.0f);
        for (int i = 0; i < 4; ++i) route_update(&p, center, 35.0f + 0.3f * (float)i, 0.0f, (uint32_t)(i * 2));
        for (int i = 0; i < 5; ++i) route_update(&p, branch, 42.0f + 0.3f * (float)i, 0.0f, (uint32_t)(10 + i * 2));
        assert(p.state == ROUTE_BRAKING); /* 大幅超调 155 > 136.5 仍受硬门禁拦截 */

        /* 九宫格单步半径（CORNER_ARC_GRID_RADIUS_CM）严格保持零容差 */
        static const RouteStep grid_steps[] = {
            ROUTE_ARC_RIGHT_R(28.0f, 50, 50.0f, CORNER_ARC_GRID_RADIUS_CM),
            ROUTE_STOP(60.0f, 50, 50.0f),
        };
        route_init(&p, grid_steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 52.0f, 52.0f);
        for (int i = 0; i < 4; ++i) route_update(&p, center, 6.0f + 0.2f * (float)i, 0.0f, (uint32_t)(i * 2));
        for (int i = 0; i < 5; ++i) route_update(&p, branch, 10.0f + 0.2f * (float)i, 0.0f, (uint32_t)(10 + i * 2));
        assert(p.state == ROUTE_BRAKING);
    }

    /* 2. 验证 near_node 提前增压（cruise==turn 无减速包络时，距节点 <= ESC_NEAR_NODE_LOOKAHEAD_CM 提前拉升至弯道目标）
     * 以及末段冲刺回正后关闭负压的全生命周期。 */
    GraySensor gs;
    gray_sensor_init(&gs);
    float dt = 0.002f;
    float cm_per_cnt = 3.14159265f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV;
    float l_cm = 0.0f, r_cm = 0.0f;
    uint8_t raw_center = GRAY_INVERT_ENABLED ? (uint8_t)~0x18U : 0x18U;
    /* 启动进入 step 0（长度 60 cm）：起步距节点 60 > 48 cm -> ESC_CRUISE_THROTTLE(0.20)，
     * 推进到 d >= 15 cm（距节点 <= 45 <= 48 cm）-> 自动拉升至 ESC_CORNER_THROTTLE(0.30) */
    for (int i = 0; i < 12; ++i) {
        uint32_t now = (uint32_t)(i * 2);
        GrayObservation obs = gray_sensor_update(&gs, raw_center, false, 0.0f);
        EncoderCounts ec = { (uint16_t)((int32_t)(l_cm / cm_per_cnt)), (uint16_t)((int32_t)(r_cm / cm_per_cnt)) };
        line_follow_update_heading_sample(&f, obs, ec, now, dt, i == 4, HEADING_SAMPLE_OK, 0.0f);
        l_cm += 0.1f; r_cm += 0.1f;
    }
    assert(f.state == LINE_TRACKING && f.route.index == 0U);
    assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CRUISE_THROTTLE, 1e-4f));
    /* 推进里程至 15 cm（剩余 45 cm <= ESC_NEAR_NODE_LOOKAHEAD_CM=48）-> 提前升至 ESC_CORNER_THROTTLE (0.30 / 1300 us) */
    f.odometry.distance_cm = 15.0f;
    assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CORNER_THROTTLE, 1e-4f));
    assert(line_follow_recommended_esc_throttle(&f) > ESC_CRUISE_THROTTLE);
    assert(line_follow_recommended_esc_throttle(&f) <= ESC_MAX_THROTTLE + 1e-6f);

    /* 3. 验证九宫格内直角弯（CORNER_ARC_GRID_RADIUS_CM）与普通弯道一致，入口制动仍使用制动油门 */
    {
        static const RouteStep grid_esc_steps[] = {
            ROUTE_ARC_RIGHT_R(28.0f, 50, 50.0f, CORNER_ARC_GRID_RADIUS_CM),
            ROUTE_ARC_LEFT_R(58.0f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM),
            ROUTE_STOP_SPRINT(120.0f, 240),
        };
        LineFollow fg;
        line_follow_init(&fg, cal, grid_esc_steps, 3U, NULL, NULL);
        fg.state = LINE_TRACKING;
        fg.route.index = 0U;
        fg.route.origin_cm = 0.0f;
        fg.odometry.distance_cm = 20.0f; /* near_node 期内 */
        fg.route.state = ROUTE_FOLLOW;
        fg.observation.position = 6.0f;
        fg.yaw_rate_rad_s = 10.0f;
        fg.braking_active = true;
        fg.braking_required_cm_s2 = 400.0f;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_CORNER_THROTTLE, 1e-4f));
        fg.route.state = ROUTE_CANDIDATE;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_CORNER_THROTTLE, 1e-4f));
        fg.route.state = ROUTE_BRAKING;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_BRAKE_THROTTLE, 1e-4f));
        fg.route.state = ROUTE_EXECUTING;
        fg.route.arc_active = true;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_CORNER_THROTTLE, 1e-4f));
        fg.route.state = ROUTE_CLEARING;
        fg.route.arc_active = false;
        fg.route.arc_just_exited = true;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_CORNER_THROTTLE, 1e-4f));
        /* 九宫格内直穿长格（58/185/50）临近角点也提前升压 */
        fg.route.index = 1U;
        fg.route.state = ROUTE_FOLLOW;
        fg.route.arc_just_exited = false;
        assert(nearf(line_follow_recommended_esc_throttle(&fg), ESC_CORNER_THROTTLE, 1e-4f));
    }

    /* 切到末段 ROUTE_STOP_SPRINT（step 1），先模拟刚出弯 post_turn_aligning=true：必须保持负压 */
    f.route.index = 1U;
    f.route.state = ROUTE_FOLLOW;
    f.route.origin_cm = 60.0f;
    f.odometry.distance_cm = 75.0f;
    f.post_turn_aligning = true;
    f.stop_sprint_esc_off = false;
    assert(route_is_stop_sprint(&f.route));
    assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CRUISE_THROTTLE, 1e-4f));

    /* 出弯回正完成，但距离尚不足 10 cm -> 仍保负压；达到 >=10 cm 且角速度平稳 -> 锁存关闭归零 */
    f.post_turn_aligning = false;
    f.route.post_turn_slow = false;
    f.route.arc_just_exited = false;
    f.yaw_rate_rad_s = 0.2f;
    uint32_t t_ms = 30U;
    f.odometry.distance_cm = 65.0f; /* 5 cm < 10 cm */
    GrayObservation obs_c = gray_sensor_update(&gs, raw_center, true, 0.0f);
    EncoderCounts ec_hold = { f.odometry.previous.left, f.odometry.previous.right };
    line_follow_update_heading_sample(&f, obs_c, ec_hold, t_ms, dt, false, HEADING_SAMPLE_OK, 0.0f);
    assert(!f.stop_sprint_esc_off);
    assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CRUISE_THROTTLE, 1e-4f));

    f.odometry.distance_cm = 72.0f; /* 12 cm >= 10 cm */
    t_ms += 2U;
    obs_c = gray_sensor_update(&gs, raw_center, true, 0.0f);
    line_follow_update_heading_sample(&f, obs_c, ec_hold, t_ms, dt, false, HEADING_SAMPLE_OK, 0.0f);
    assert(f.stop_sprint_esc_off);
    assert(line_follow_recommended_esc_throttle(&f) == 0.0f);

    /* 冲到距终点 <= 25 cm 与跨过终点线进入 CANDIDATE 丢线期：负压仍严格为 0，不被 near_node 重启 */
    f.odometry.distance_cm = 175.0f; /* 距终点 5 cm < 25 cm */
    assert(line_follow_recommended_esc_throttle(&f) == 0.0f);
    f.route.state = ROUTE_CANDIDATE;
    assert(line_follow_recommended_esc_throttle(&f) == 0.0f);

    /* 多圈非末轮时 route_is_stop_sprint=false：不得关闭负压 */
    f.route.state = ROUTE_FOLLOW;
    f.route.repeat_count = 2U;
    f.route.completed_laps = 0U;
    assert(!route_is_stop_sprint(&f.route));
    assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CORNER_THROTTLE, 1e-4f));

    /* 停机清零锁存位 */
    line_follow_stop(&f, LINE_STOP_ROUTE_COMPLETE);
    assert(!f.stop_sprint_esc_off && line_follow_recommended_esc_throttle(&f) == 0.0f);
    printf("  [PASS] Stop-sprint ESC cutoff, near-node pre-boost, and no-brake corner-arc entry tolerance\n");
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

static void test_45deg_pivot_tight_settle_band(void)
{
    /* 实车 DAP 回归：45° 紧凑枢轴在 60~85 cm/s 下不得在转角仅 11° 时就提前抬起内轮，
     * 至少在 20° (0.35 rad) 时仍保持满差速枢轴 (right_target == 0)，并在最后收敛带平滑收尾。 */
    const float speeds[2] = { 60.0f, 85.0f };
    for (int si = 0; si < 2; ++si) {
        RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(45.0f, 200, speeds[si], 45.0f, false, 4.0f),
            ROUTE_STOP(60.0f, 100, 50.0f),
        };
        OdometryCalibration cal = {
            LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
            LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
            WHEEL_TRACK_CM, 1, 1, true
        };
        LineFollow f;
        line_follow_init(&f, cal, steps, 2U, NULL, NULL);
        GraySensor gs;
        gray_sensor_init(&gs);
        uint8_t raw_center = GRAY_INVERT_ENABLED ? (uint8_t)~0x18U : 0x18U;
        for (int i = 0; i < 8; ++i) {
            GrayObservation obs = gray_sensor_update(&gs, raw_center, false, 0.0f);
            line_follow_update_heading_sample(&f, obs, (EncoderCounts){0, 0},
                                              (uint32_t)(i * 2), 0.002f, i == 4,
                                              HEADING_SAMPLE_OK, 0.0f);
        }
        assert(f.state == LINE_TRACKING);
        f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
        f.left_target_cm_s = speeds[si];
        f.right_target_cm_s = speeds[si];
        f.route.state = ROUTE_EXECUTING;
        f.route.turn_approaching = false;
        f.route.entry_heading = 0.0f;
        f.route.phase_ms = 20U;
        f.odometry.left_speed_cm_s = speeds[si];
        f.odometry.right_speed_cm_s = 10.0f;
        /* 已转过 20° (0.35 rad)，距 45° (0.785 rad) 仍余 0.435 rad > 0.30 rad -> 内轮必须保持 0 */
        float cm_per_cnt = 3.14159265f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV;
        uint16_t dl = (uint16_t)(speeds[si] * 0.002f / cm_per_cnt);
        GrayObservation lost = gray_classify(0x00U, false, 0.0f);
        line_follow_set_imu_yaw_rate(&f, true, 3.0f);
        line_follow_update_heading_sample(&f, lost, (EncoderCounts){dl, 0},
                                          22U, 0.002f, false, HEADING_SAMPLE_OK, 0.35f);
        assert(f.route.state == ROUTE_EXECUTING);
        assert(nearf(f.left_target_cm_s, speeds[si], 1e-2f));
        assert(f.right_target_cm_s < 1e-3f);
        /* 距 45° 仅余 ~6° (0.10 rad) 且以 5.5 rad/s 高速旋转 -> 微分项主导反向主动制动，抬起内轮刹停角速度 */
        line_follow_set_imu_yaw_rate(&f, true, 5.5f);
        line_follow_update_heading_sample(&f, lost, (EncoderCounts){(uint16_t)(2U * dl), 0},
                                          24U, 0.002f, false, HEADING_SAMPLE_OK, 0.685f);
        assert(f.route.state == ROUTE_EXECUTING);
        assert(f.right_target_cm_s > 5.0f && f.right_target_cm_s < speeds[si]);
        /* 过弯推荐负压为 ESC_CORNER_THROTTLE (0.30 / 1300 us) */
        assert(nearf(line_follow_recommended_esc_throttle(&f), ESC_CORNER_THROTTLE, 1e-4f));
    }
    printf("  [PASS] 45-deg compact pivot tight settle band & 1300us corner ESC\n");
}

static float dist_pt_seg_2d(float px, float py, float ax, float ay, float bx, float by)
{
    float vx = bx - ax, vy = by - ay;
    float wx = px - ax, wy = py - ay;
    float l2 = vx * vx + vy * vy;
    float t = l2 > 1e-6f ? (wx * vx + wy * vy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float dx = px - (ax + t * vx), dy = py - (ay + t * vy);
    return sqrtf(dx * dx + dy * dy);
}

static uint8_t sense8_chamfer_2d(float x, float y, float h)
{
    /* Exact 2D Track B:
     *   Seg 0: start -> chamf_bot
     *   Seg 1: 15 cm -45 deg chamfer (chamf_bot -> chamf_top)
     *   Seg 2: 30 cm -90 deg U-step top (chamf_top -> step_L_top)
     *   Seg 3: post-60cm-gap straight (step_R_top -> R) */
    static const float segs[4][4] = {
        { -60.0f,    0.0f, 15.4f,    0.0f },
        {  15.4f,    0.0f, 25.0f,   -9.6f },
        {  25.0f,   -9.6f, 25.0f,  -40.0f },
        {  25.0f, -100.0f, 25.0f, -170.0f },
    };
    float sx = x + GRAY_FORWARD_OFFSET_CM * cosf(h);
    float sy = y + GRAY_FORWARD_OFFSET_CM * sinf(h);
    float rx = -sinf(h), ry = cosf(h);
    uint8_t mask = 0U;
    for (int i = 0; i < 8; ++i) {
        float lat = ((float)i - 3.5f) * GRAY_SENSOR_PITCH_CM;
        float cx = sx + lat * rx, cy = sy + lat * ry;
        float md = 1e9f;
        for (int s = 0; s < 4; ++s) {
            float d = dist_pt_seg_2d(cx, cy, segs[s][0], segs[s][1], segs[s][2], segs[s][3]);
            if (d < md) md = d;
        }
        if (md <= 1.05f) mask |= (uint8_t)(1U << i);
    }
    return mask;
}

static void test_pivot_angle_pid_no_overshoot_and_chamfer_pair(void)
{
    /* 1. Unit checks on steer_pivot_pid_update:
     *    - High incoming yaw rate near target reverses differential (active yaw braking);
     *    - Integral stays 0 outside PIVOT_ANGLE_PID_INTEGRAL_BAND_RAD and rejects NaN. */
    Pid pid;
    steer_pivot_pid_init(&pid);
    float out = 0.0f;
    assert(steer_pivot_pid_update(&pid, 0.50f, 3.0f, 0.002f, 42.5f, &out));
    assert(nearf(out, 42.5f, 1e-4f));
    assert(nearf(pid.integral, 0.0f, 1e-6f));
    /* Only 0.05 rad (~2.9 deg) remaining while spinning at +3.8 rad/s -> must actively brake (out < 0) */
    assert(steer_pivot_pid_update(&pid, 0.05f, 3.8f, 0.002f, 42.5f, &out));
    assert(out < -5.0f);
    assert(!steer_pivot_pid_update(&pid, NAN, 0.0f, 0.002f, 42.5f, &out));

    /* 2. Full 2D closed-loop replay of real-car DAP geometry (Track B Turn 0 -> 15 cm chamfer -> Turn 1 -> U-step gap):
     *    - Reproduces asymmetric 60 ms wheel spin-down from dap_dump2.txt;
     *    - Verifies Turn 0 (-45 deg, ap=2.0 cm) does NOT crawl past the 15 cm chamfer and miss Turn 1;
     *    - Verifies Turn 0 finishes around -45 deg (no -55 deg over-rotation) AND catches Turn 1 (-45 deg),
     *      entering Step 2 (ROUTE_STRAIGHT_GAP) aligned within -90 deg +/- 2.5 deg;
     *    - Also verifies ROUTE_CLEARING clamps over-rotation (>1.4 deg past target) via LINE_JUNCTION Angle PID. */
    const RouteStep steps[] = {
        ROUTE_CUSTOM_TURN(45.0f, 240, 85.0f, -45.0f, false, 0.5f),
        ROUTE_CUSTOM_TURN(20.0f, 200, 85.0f, -45.0f, false, 3.5f),
        ROUTE_STRAIGHT_GAP(22.0f, 240, 240.0f, 50.0f),
        ROUTE_STOP(80.0f, 120, 50.0f),
    };
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    const float cm_per_cnt = 3.14159265359f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV;
    LineFollow f;
    line_follow_init(&f, cal, steps, 4U, NULL, NULL);
    f.route.start_x_cm = 0.0f;
    f.route.start_y_cm = 0.0f;
    f.route.start_heading_rad = 0.0f;

    EncoderCounts counts = { 30000U, 30000U };
    uint32_t now = 0U;
    for (int i = 0; i < 6; ++i) {
        now += 2U;
        line_follow_set_imu_yaw_rate(&f, true, 0.0f);
        line_follow_update_heading_sample(&f, gray_classify(0x18U, true, 0.0f),
                                          counts, now, 0.002f, i == 4,
                                          HEADING_SAMPLE_OK, 0.0f);
    }
    assert(f.state == LINE_TRACKING);
    f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    f.base = f.left_target_cm_s = f.right_target_cm_s = 85.0f;

    float x = -47.5f, y = 0.0f, h = 0.0f;
    float vl = 85.0f, vr = 85.0f, al = 0.0f, ar = 0.0f;
    const float dt = 0.002f;
    float turn0_handoff_h = 0.0f;
    bool reached_post_gap_tracking = false;

    for (int step = 0; step < 3000; ++step) {
        size_t prev_idx = f.route.index;
        now += 2U;
        float tau_l = (f.left_target_cm_s < vl) ? 0.045f : 0.025f;
        float tau_r = (f.right_target_cm_s < vr) ? 0.045f : 0.025f;
        float lt_eff = (f.left_target_cm_s < 12.0f) ? 12.0f : f.left_target_cm_s;
        float rt_eff = (f.right_target_cm_s < 12.0f) ? 12.0f : f.right_target_cm_s;
        vl += (dt / (tau_l + dt)) * (lt_eff - vl);
        vr += (dt / (tau_r + dt)) * (rt_eff - vr);
        float dl = vl * dt, dr = vr * dt;
        al += dl;
        ar += dr;
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int)lroundf(al / cm_per_cnt));
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int)lroundf(ar / cm_per_cnt));
        float ds = 0.5f * (dl + dr);
        float omega = ((vl - vr) / WHEEL_TRACK_CM) * ODOMETRY_HEADING_SCALE;
        float dh = omega * dt;
        x += ds * cosf(h + 0.5f * dh);
        y += ds * sinf(h + 0.5f * dh);
        h += dh;

        uint8_t mask = sense8_chamfer_2d(x, y, h);
        GrayObservation obs = (mask == 0U)
            ? gray_classify(0U, false, 0.0f)
            : gray_classify(mask, true, 0.0f);
        line_follow_set_imu_yaw_rate(&f, true, omega);
        line_follow_update_heading_sample(&f, obs, counts, now, dt, false, HEADING_SAMPLE_OK, h);
        assert(f.state != LINE_STOPPED);
        assert(f.route.failure == ROUTE_FAILURE_NONE);

        if (prev_idx == 0U && f.route.index == 1U) {
            turn0_handoff_h = h;
        }
        if (f.route.index == 3U && f.state == LINE_TRACKING && y < -120.0f) {
            reached_post_gap_tracking = true;
            break;
        }
    }
    assert(reached_post_gap_tracking);
    assert(fabsf(turn0_handoff_h - (-0.785398f)) < 0.06f);
    assert(fabsf(x - 25.0f) < 2.0f);
    assert(fabsf(h - (-1.570796f)) < 0.085f);

    /* 3. Verify ROUTE_CLEARING over-rotation clamp: if heading overshoots > 1.4 deg even on narrow edge line,
     *    Pivot Angle PID takes over (LINE_JUNCTION) and commands counter-differential back toward target. */
    f.route.index = 0U;
    f.route.state = ROUTE_CLEARING;
    f.route.passing_junction = false;
    f.route.entry_heading = 0.0f;
    f.route.line_exit_confirmed = true;
    f.route.line_exit_heading_rad = -0.785398f;
    f.route.clear_cm = f.odometry.distance_cm;
    f.route.phase_ms = now;
    now += 2U;
    line_follow_set_imu_yaw_rate(&f, true, -0.5f);
    line_follow_update_heading_sample(&f, gray_classify(0x03U, true, 0.0f),
                                      counts, now, dt, false, HEADING_SAMPLE_OK, -0.84f);
    assert(f.state == LINE_JUNCTION);
    assert(f.left_target_cm_s > f.right_target_cm_s); /* Turns right to pull -48.1 deg back to -45.0 deg! */

    /* 4. Verify ROUTE_CLEARING under-rotation lock: if heading is > 1.4 deg short of target on narrow edge line,
     *    Pivot Angle PID stays active (LINE_JUNCTION) and finishes turning left instead of handing off early. */
    now += 2U;
    line_follow_set_imu_yaw_rate(&f, true, 0.0f);
    line_follow_update_heading_sample(&f, gray_classify(0xC0U, true, 0.0f),
                                      counts, now, dt, false, HEADING_SAMPLE_OK, -0.73f);
    assert(f.state == LINE_JUNCTION);
    assert(f.right_target_cm_s > f.left_target_cm_s); /* Turns left to finish -41.8 deg -> -45.0 deg! */

    /* 5. Verify ROUTE_EXECUTING zero-lurch pivot: when err + d_term nearly balance (corr ~ 0) inside
     *    ROUTE_EXECUTING, both wheel targets drop near 0 instead of creeping forward at 0.5 * outer. */
    f.route.state = ROUTE_EXECUTING;
    f.route.turn_approaching = false;
    f.route.phase_ms = now;
    pid_reset(&f.pivot_pid);
    now += 2U;
    line_follow_set_imu_yaw_rate(&f, true, -1.2f);
    line_follow_update_heading_sample(&f, gray_classify(0x18U, true, 0.0f),
                                      counts, now, dt, false, HEADING_SAMPLE_OK, -0.760f);
    assert(f.state == LINE_JUNCTION);
    assert(f.left_target_cm_s < 2.0f && f.right_target_cm_s < 2.0f);

    printf("  [PASS] 2D Pivot Angle PID chamfer pair & overshoot clamp (Turn0=%.2f deg, Step2=%.2f deg)\n",
           (double)(turn0_handoff_h * 57.29578f), (double)(h * 57.29578f));
}

int main(void)
{
    printf("Running stm32-car-lite refactor host tests...\n");
    test_fast_math_primitives();
    test_esc_ramp_and_interlock();
    test_tilt_guard_vertical_and_inverted();
    test_odometry_25mm_1000line_500hz();
    test_speed_control_steer_priority();
    test_stop_sprint_esc_cutoff_and_no_brake_arc();
    test_lite_corner_arc_and_esc_coordination();
    test_45deg_pivot_tight_settle_band();
    test_pivot_angle_pid_no_overshoot_and_chamfer_pair();
    printf("All stm32-car-lite refactor tests PASSED!\n");
    return 0;
}
