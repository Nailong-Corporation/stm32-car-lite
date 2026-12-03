#include "gray_sensor.h"
#include "gray_test_input.h"
#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include "steer_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++checks;                                                              \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

#define NEAR(a, b, tol) CHECK(isfinite(a) && isfinite(b) && fabsf((a) - (b)) <= (tol))

typedef struct {
    float ax, ay, bx, by;
} Seg;

static OdometryCalibration make_cal(void)
{
    return (OdometryCalibration){
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
}

static float cm_per_count(void)
{
    return 3.14159265359f * LEFT_WHEEL_DIAMETER_CM /
           LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
}

static float dist_point_to_seg(float px, float py, float ax, float ay, float bx, float by)
{
    float dx = bx - ax, dy = by - ay;
    float l2 = dx * dx + dy * dy;
    float t = l2 > 1e-6f ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return hypotf(px - (ax + t * dx), py - (ay + t * dy));
}

static uint8_t segs_mask(float axle_x, float axle_y, float world_h,
                         const Seg *segs, size_t nsegs)
{
    float fx = cosf(world_h), fy = sinf(world_h);
    float rx = -sinf(world_h), ry = cosf(world_h);
    float sx = axle_x + GRAY_FORWARD_OFFSET_CM * fx;
    float sy = axle_y + GRAY_FORWARD_OFFSET_CM * fy;
    uint8_t mask = 0U;
    for (int i = 0; i < 8; ++i) {
        float lat = ((float)i - 3.5f) * GRAY_SENSOR_PITCH_CM;
        float cx = sx + lat * rx, cy = sy + lat * ry;
        float md = 1e9f;
        for (size_t s = 0; s < nsegs; ++s) {
            float d = dist_point_to_seg(cx, cy, segs[s].ax, segs[s].ay,
                                        segs[s].bx, segs[s].by);
            if (d < md) md = d;
        }
        if (md <= 0.95f) mask |= (uint8_t)(1U << i);
    }
    return mask;
}

static void step_plant_2d(float *vl, float *vr, float *accum_l, float *accum_r,
                          EncoderCounts *counts, float *x, float *y, float *h,
                          float lt, float rt, float dt)
{
    const float tau = 0.025f;
    float alpha = dt / (tau + dt);
    *vl += alpha * (lt - *vl);
    *vr += alpha * (rt - *vr);
    float dl = (*vl) * dt;
    float dr = (*vr) * dt;
    *accum_l += dl;
    *accum_r += dr;
    float cpc = cm_per_count();
    int32_t cl = (int32_t)lroundf(*accum_l / cpc);
    int32_t cr = (int32_t)lroundf(*accum_r / cpc);
    counts->left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
    counts->right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);
    float ds = 0.5f * (dl + dr);
    float dh = ((dl - dr) / WHEEL_TRACK_CM) * ODOMETRY_HEADING_SCALE;
    float mid = *h + 0.5f * dh;
    *x += ds * cosf(mid);
    *y += ds * sinf(mid);
    *h += dh;
}

static void prime_and_start(LineFollow *f, GraySensor *gs, const RouteStep *steps, size_t count)
{
    line_follow_init(f, make_cal(), steps, count, NULL, NULL);
    gray_sensor_init(gs);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 0U;
    for (unsigned i = 0; i < 4U; ++i) {
        now += CONTROL_PERIOD_MS;
        GrayObservation obs = gray_sensor_update(gs, raw_for_line(0x18U), false, 0.0f);
        line_follow_set_imu_yaw_rate(f, true, 0.0f);
        line_follow_update_heading_sample(f, obs, c, now, (float)CONTROL_PERIOD_MS / 1000.0f,
                                          i == 3U, HEADING_SAMPLE_OK, 0.0f);
    }
    CHECK(f->start_result == LINE_START_ACCEPTED);
    CHECK(f->state == LINE_TRACKING);
}

static void test_issue13_gray_bus_health_protection(void)
{
    /* Unhealthy bus must reject START */
    LineFollow f;
    GraySensor gs;
    line_follow_init(&f, make_cal(), NULL, 0, NULL, NULL);
    gray_sensor_init(&gs);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 0U;
    line_follow_set_gray_health(&f, false);
    for (unsigned i = 0; i < 4U; ++i) {
        now += CONTROL_PERIOD_MS;
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(0x18U), false, 0.0f);
        line_follow_update_heading_sample(&f, obs, c, now, 0.002f, i == 3U,
                                          HEADING_SAMPLE_OK, 0.0f);
    }
    CHECK(f.state == LINE_IDLE);
    CHECK(f.start_result == LINE_START_REJECTED_LINE);

    /* Mid-run bus failure with stale 0x18 mask: must NOT keep cruising at full speed;
     * must mask to GRAY_NONE, enter LINE_GAP_HOLD, and fault-stop within timeout. */
#if PRESET_ROUTE_ENABLED
    const RouteStep steps[] = { ROUTE_STOP(120.0f, 120, 50.0f) };
    prime_and_start(&f, &gs, steps, 1U);
#else
    prime_and_start(&f, &gs, NULL, 0U);
#endif
    float cpc = cm_per_count();
    float accum = 0.0f;
    for (unsigned i = 0; i < 40U; ++i) {
        accum += 60.0f * 0.002f;
        c.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(accum / cpc));
        c.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(accum / cpc));
        now += CONTROL_PERIOD_MS;
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(0x18U), true, 0.0f);
        line_follow_update_heading_sample(&f, obs, c, now, 0.002f, false,
                                          HEADING_SAMPLE_OK, 0.0f);
    }
    CHECK(f.state == LINE_TRACKING);

    line_follow_set_gray_health(&f, false);
    bool saw_hold = false;
    bool saw_fault = false;
    for (unsigned i = 0; i < 200U; ++i) {
        accum += 40.0f * 0.002f;
        c.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(accum / cpc));
        c.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(accum / cpc));
        now += CONTROL_PERIOD_MS;
        /* Stale 0x18 kept arriving from broken driver */
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(0x18U), true, 0.0f);
        line_follow_update_heading_sample(&f, obs, c, now, 0.002f, false,
                                          HEADING_SAMPLE_OK, 0.0f);
        if (f.state == LINE_GAP_HOLD) {
            saw_hold = true;
            CHECK(f.observation.kind == GRAY_NONE);
            CHECK(f.base <= HOLD_SPEED_CM_S + 0.05f);
        }
        if (f.state == LINE_STOPPED) {
            CHECK(f.stop_reason == LINE_STOP_FAULT);
            saw_fault = true;
            break;
        }
    }
    CHECK(saw_hold);
    CHECK(saw_fault);
    CHECK(f.gray_fault_count >= GRAY_BUS_FAULT_CONFIRM_FRAMES);
}

#if !PRESET_ROUTE_ENABLED
static void run_pure_corner_case(const Seg *segs, size_t nsegs, float exp_max_x)
{
    LineFollow f;
    GraySensor gs;
    prime_and_start(&f, &gs, NULL, 0U);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 8U;
    float dt = 0.002f;
    float vl = 0.0f, vr = 0.0f, al = 0.0f, ar = 0.0f;
    float x = 0.0f, y = 0.0f, h = 0.0f;
    float max_x = 0.0f;
    bool reacquired_after_corner = false;

    for (unsigned step = 0; step < 3000U; ++step) {
        float prev_h = h;
        step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                      f.left_target_cm_s, f.right_target_cm_s, dt);
        float yaw_rate = (h - prev_h) / dt;
        now += 2U;
        uint8_t m = segs_mask(x, y, h, segs, nsegs);
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(m),
            line_follow_have_recent_position(&f, now), f.reliable_position);
        line_follow_set_imu_yaw_rate(&f, true, yaw_rate);
        line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
        CHECK(f.state != LINE_STOPPED);
        if (x > max_x) max_x = x;
        if (fabsf(h) > 0.55f && f.state == LINE_TRACKING &&
            dist_point_to_seg(x, y, segs[1].ax, segs[1].ay, segs[1].bx, segs[1].by) < 2.0f &&
            hypotf(x - segs[1].ax, y - segs[1].ay) > 25.0f) {
            reacquired_after_corner = true;
            break;
        }
    }
    CHECK(reacquired_after_corner);
    CHECK(max_x < exp_max_x);
}

static void test_issue2_default_pure_line_follow_corners(void)
{
    const Seg right_90[] = {{0.0f, 0.0f, 80.0f, 0.0f}, {80.0f, 0.0f, 80.0f, 90.0f}};
    const Seg left_90[]  = {{0.0f, 0.0f, 80.0f, 0.0f}, {80.0f, 0.0f, 80.0f, -90.0f}};
    const Seg bend_45[]  = {{0.0f, 0.0f, 80.0f, 0.0f}, {80.0f, 0.0f, 80.0f + 70.0f, 70.0f}};
    run_pure_corner_case(right_90, 2U, 83.0f);
    run_pure_corner_case(left_90, 2U, 83.0f);
    run_pure_corner_case(bend_45, 2U, 102.0f);

    /* Straight 10 cm dashed gap must stay LINE_GAP_HOLD without turning, then re-acquire */
    const Seg dashed[] = {{0.0f, 0.0f, 60.0f, 0.0f}, {70.0f, 0.0f, 160.0f, 0.0f}};
    LineFollow f;
    GraySensor gs;
    prime_and_start(&f, &gs, NULL, 0U);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 8U;
    float dt = 0.002f, vl = 0.0f, vr = 0.0f, al = 0.0f, ar = 0.0f, x = 0.0f, y = 0.0f, h = 0.0f;
    bool saw_gap_hold = false, passed_gap = false;
    for (unsigned step = 0; step < 2000U; ++step) {
        float prev_h = h;
        step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                      f.left_target_cm_s, f.right_target_cm_s, dt);
        now += 2U;
        uint8_t m = segs_mask(x, y, h, dashed, 2U);
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(m),
            line_follow_have_recent_position(&f, now), f.reliable_position);
        line_follow_set_imu_yaw_rate(&f, true, (h - prev_h) / dt);
        line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
        CHECK(f.state != LINE_STOPPED);
        if (f.state == LINE_GAP_HOLD) {
            saw_gap_hold = true;
            CHECK(!f.pure_corner_searching);
        }
        if (x > 90.0f && f.state == LINE_TRACKING) {
            passed_gap = true;
            break;
        }
    }
    CHECK(saw_gap_hold && passed_gap);
    CHECK(fabsf(y) < 1.5f);

    /* True dead-end must still stop with LINE_STOP_LOST */
    const Seg dead_end[] = {{0.0f, 0.0f, 60.0f, 0.0f}};
    prime_and_start(&f, &gs, NULL, 0U);
    c = (EncoderCounts){30000U, 30000U};
    now = 8U; vl = vr = al = ar = x = y = h = 0.0f;
    for (unsigned step = 0; step < 2000U && f.state != LINE_STOPPED; ++step) {
        float prev_h = h;
        step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                      f.left_target_cm_s, f.right_target_cm_s, dt);
        now += 2U;
        uint8_t m = segs_mask(x, y, h, dead_end, 1U);
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(m),
            line_follow_have_recent_position(&f, now), f.reliable_position);
        line_follow_set_imu_yaw_rate(&f, true, (h - prev_h) / dt);
        line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
    }
    CHECK(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_LOST);
}

static void test_issue3_outer_pd_tight_arc_tracking(void)
{
    /* Verify outer PD curvature authority at e=5/7 and closed-loop tight arc tracking */
    Pid pd;
    pid_init(&pd, (PidConfig){OUTER_KP1_RAD_S, 0.0f, OUTER_KD_RAD_S, 0.0f, OUTER_DERIVATIVE_TAU_S});
    float w_60 = 0.0f, w_120 = 0.0f;
    CHECK(steer_outer_pd_update(&pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, OUTER_KD_RAD_S,
                                OUTER_DERIVATIVE_TAU_S, 7.0f, 1.0f, 0.002f,
                                OUTER_MAX_YAW_RATE_RAD_S, &w_60));
    pid_reset(&pd);
    CHECK(steer_outer_pd_update(&pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, OUTER_KD_RAD_S,
                                OUTER_DERIVATIVE_TAU_S, 7.0f, 2.0f, 0.002f,
                                OUTER_MAX_YAW_RATE_RAD_S, &w_120));
    CHECK(w_60 >= 6.0f);   /* R_min @ 60 cm/s <= 10 cm */
    CHECK(w_120 >= 11.5f); /* R_min @ 120 cm/s <= 10.5 cm */

    /* Closed-loop curved arc: 40 cm straight + 120 deg arc of radius R */
    const float R = (LINE_FOLLOW_SPEED_CM_S > 90.0f) ? 40.0f : 20.0f;
    Seg arc_segs[26];
    arc_segs[0] = (Seg){0.0f, 0.0f, 50.0f, 0.0f};
    const float sweep = 2.0943951f; /* 120 deg */
    for (int i = 0; i < 24; ++i) {
        float a0 = sweep * (float)i / 24.0f;
        float a1 = sweep * (float)(i + 1) / 24.0f;
        arc_segs[1 + i] = (Seg){
            50.0f + R * sinf(a0), R * (1.0f - cosf(a0)),
            50.0f + R * sinf(a1), R * (1.0f - cosf(a1))
        };
    }
    arc_segs[25] = (Seg){
        50.0f + R * sinf(sweep), R * (1.0f - cosf(sweep)),
        50.0f + R * sinf(sweep) + 40.0f * cosf(sweep),
        R * (1.0f - cosf(sweep)) + 40.0f * sinf(sweep)
    };

    LineFollow f;
    GraySensor gs;
    prime_and_start(&f, &gs, NULL, 0U);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 8U;
    float dt = 0.002f, vl = 0.0f, vr = 0.0f, al = 0.0f, ar = 0.0f, x = 0.0f, y = 0.0f, h = 0.0f;
    bool completed_arc = false;
    for (unsigned step = 0; step < 4000U; ++step) {
        float prev_h = h;
        step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                      f.left_target_cm_s, f.right_target_cm_s, dt);
        now += 2U;
        uint8_t m = segs_mask(x, y, h, arc_segs, 26U);
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(m),
            line_follow_have_recent_position(&f, now), f.reliable_position);
        line_follow_set_imu_yaw_rate(&f, true, (h - prev_h) / dt);
        line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
        CHECK(f.state != LINE_STOPPED);
        if (h >= sweep - 0.1f && f.state == LINE_TRACKING &&
            f.odometry.distance_cm > 50.0f + R * sweep + 15.0f) {
            completed_arc = true;
            break;
        }
    }
    CHECK(completed_arc);
}
#endif /* !PRESET_ROUTE_ENABLED */

#if PRESET_ROUTE_ENABLED
static void test_issue1_45deg_pure_bend_confirms_and_unlocks_cruise(void)
{
    for (int dir = 0; dir < 2; ++dir) {
        float angle = dir ? 45.0f : -45.0f;
        float rad = angle * 0.0174532925f;
        const RouteStep steps[] = {
            { 80.0f, 0U, CUSTOM_TURN, 160, 60.0f, angle, true, 0.0f },
            { 100.0f, 0U, STOP, 160, 60.0f, 0.0f, false, 0.0f },
        };
        const Seg segs[] = {
            { 0.0f, 0.0f, 80.0f, 0.0f },
            { 80.0f, 0.0f, 80.0f + 120.0f * cosf(rad), 120.0f * sinf(rad) },
        };
        LineFollow f;
        GraySensor gs;
        prime_and_start(&f, &gs, steps, 2U);
        f.route.repeat_count = 1U;
        EncoderCounts c = {30000U, 30000U};
        uint32_t now = 8U;
        float dt = 0.002f, vl = 0.0f, vr = 0.0f, al = 0.0f, ar = 0.0f, x = 0.0f, y = 0.0f, h = 0.0f;
        bool advanced = false;
        float post_bend_peak = 0.0f;
        for (unsigned step = 0; step < 3000U; ++step) {
            float prev_h = h;
            step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                          f.left_target_cm_s, f.right_target_cm_s, dt);
            now += 2U;
            uint8_t m = segs_mask(x, y, h, segs, 2U);
            GrayObservation obs = gray_sensor_update(&gs, raw_for_line(m),
                line_follow_have_recent_position(&f, now), f.reliable_position);
            line_follow_set_imu_yaw_rate(&f, true, (h - prev_h) / dt);
            line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
            if (f.state == LINE_STOPPED) {
                CHECK(f.stop_reason == LINE_STOP_ROUTE_COMPLETE);
                break;
            }
            if (f.route.index >= 1U) {
                advanced = true;
                float peak = fmaxf(f.left_target_cm_s, f.right_target_cm_s);
                if (peak > post_bend_peak) post_bend_peak = peak;
                if (post_bend_peak >= 120.0f) break;
            }
        }
        CHECK(advanced);
        CHECK(!f.route.search_pending);
        CHECK(post_bend_peak > 100.0f);
    }
}

static void test_issue4_short_segment_respects_table_cruise(void)
{
    const RouteStep steps[] = {
        ROUTE_ARC_RIGHT(60.0f, 200, 120.0f),
        ROUTE_STOP(60.0f, 120, 50.0f),
    };
    LineFollow f;
    GraySensor gs;
    prime_and_start(&f, &gs, steps, 2U);
    NEAR(route_cruise_speed(&f.route), 200.0f, 1e-4f);
    EncoderCounts c = {30000U, 30000U};
    uint32_t now = 8U;
    float dt = 0.002f, vl = 0.0f, vr = 0.0f, al = 0.0f, ar = 0.0f, x = 0.0f, y = 0.0f, h = 0.0f;
    float peak_target = 0.0f;
    for (unsigned i = 0; i < 150U; ++i) {
        step_plant_2d(&vl, &vr, &al, &ar, &c, &x, &y, &h,
                      f.left_target_cm_s, f.right_target_cm_s, dt);
        now += 2U;
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(0x18U), true, 0.0f);
        line_follow_set_imu_yaw_rate(&f, true, 0.0f);
        line_follow_update_heading_sample(&f, obs, c, now, dt, false, HEADING_SAMPLE_OK, h);
        float pk = fmaxf(f.left_target_cm_s, f.right_target_cm_s);
        if (pk > peak_target) peak_target = pk;
    }
    CHECK(peak_target > 110.0f);
}

static void test_issue5_corner_arc_angle_leg_and_diag(void)
{
    const RouteStep s45_ok[] = {
        { 80.0f, 1U, CUSTOM_TURN, 120, 60.0f, 45.0f, true, 0.0f },
        { 18.0f, 1U, STOP, 120, 60.0f, 0.0f, false, 0.0f },
    };
    RoutePlanner p;
    route_init(&p, s45_ok, 2U, NULL, NULL);
    CHECK(p.valid);
    CHECK(route_uses_corner_arc(&p));
    CHECK(p.arc_disabled_reason == CORNER_ARC_ENABLED_OK);

    const RouteStep s45_short[] = {
        { 80.0f, 1U, CUSTOM_TURN, 120, 60.0f, 45.0f, true, 0.0f },
        { 6.0f, 1U, STOP, 120, 60.0f, 0.0f, false, 0.0f },
    };
    route_init(&p, s45_short, 2U, NULL, NULL);
    CHECK(p.valid);
    CHECK(!route_uses_corner_arc(&p));
    CHECK(p.arc_disabled_reason == CORNER_ARC_DISABLED_NEXT_LEG);

    const RouteStep s90_short[] = {
        { 80.0f, 1U, RIGHT, 120, 60.0f, 0.0f, true, 0.0f },
        { 18.0f, 1U, STOP, 120, 60.0f, 0.0f, false, 0.0f },
    };
    route_init(&p, s90_short, 2U, NULL, NULL);
    CHECK(p.valid);
    CHECK(!route_uses_corner_arc(&p));
    CHECK(p.arc_disabled_reason == CORNER_ARC_DISABLED_NEXT_LEG);
}

static void test_issue6_route_init_rejects_above_vehicle_max_speed(void)
{
    const RouteStep bad[] = {
        { 80.0f, 1U, STOP, (int)VEHICLE_MAX_SPEED_CM_S + 1, 50.0f, 0.0f, false, 0.0f },
    };
    RoutePlanner p;
    route_init(&p, bad, 1U, NULL, NULL);
    CHECK(!p.valid && p.failure == ROUTE_FAILURE_INVALID);

    const RouteStep ok[] = {
        { 80.0f, 1U, STOP, (int)VEHICLE_MAX_SPEED_CM_S, 50.0f, 0.0f, false, 0.0f },
    };
    route_init(&p, ok, 1U, NULL, NULL);
    CHECK(p.valid);
}

static void test_issue7_production_90_arc_braking_coast(void)
{
    const RouteStep steps[] = {
        { 100.0f, 1U, RIGHT, 120, 50.0f, 0.0f, true, 5.5f },
        { 80.0f, 1U, STOP, 120, 50.0f, 0.0f, false, 0.0f },
    };
    const float k_dist = GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM;
    const float e_dist = fmaxf(0.0f, k_dist - CORNER_ARC_RADIUS_CM);
    /* Case A: coast 1.5 cm past E (<= enter_tol) -> stays arc, zero initial angle jump */
    {
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 80.0f, 80.0f);
        float d = 85.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_BRAKING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0xF8U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        CHECK(p.state == ROUTE_BRAKING);
        float d_confirm = p.arc_confirm_cm;
        d = d_confirm + e_dist + 1.5f; now += 20U;
        route_set_speed(&p, 48.0f, 48.0f);
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        CHECK(p.state == ROUTE_EXECUTING);
        CHECK(route_uses_corner_arc(&p));
        d += 0.1f; now += 2U;
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        CHECK(p.arc_active);
        CHECK(p.arc_progress_rad < 0.05f); /* No 39 deg jump! */
    }
    /* Case B: coast 8.0 cm past E (> enter_tol, < K) -> downgrades to pivot */
    {
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 80.0f, 80.0f);
        float d = 85.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_BRAKING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0xF8U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        CHECK(p.state == ROUTE_BRAKING);
        d = p.arc_confirm_cm + e_dist + 8.0f; now += 100U;
        route_set_speed(&p, 48.0f, 48.0f);
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        CHECK(p.state == ROUTE_EXECUTING);
        CHECK(!route_uses_corner_arc(&p));
        CHECK(p.arc_disabled_reason == CORNER_ARC_DISABLED_BRAKE_OVERRUN);
    }
    /* Case C: coast past corner K + enter_tol -> ROUTE_FAILURE_ENTRY_SPEED */
    {
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 80.0f, 80.0f);
        float d = 85.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_BRAKING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0xF8U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        CHECK(p.state == ROUTE_BRAKING);
        d = p.arc_confirm_cm + k_dist + CORNER_ARC_ENTER_TOL_CM + 2.5f; now += 200U;
        route_set_speed(&p, 48.0f, 48.0f);
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_ENTRY_SPEED);
        CHECK(route_recover_navigation(&p, d, 0.0f, now));
        CHECK(p.state == ROUTE_RECOVERING);
    }
}

static void test_issue8_non90_arc_progress_monotonic_across_E(void)
{
    const float angles[3] = {30.0f, 45.0f, 60.0f};
    const float speeds[2] = {50.0f, 120.0f};
    for (int ai = 0; ai < 3; ++ai) {
        for (int si = 0; si < 2; ++si) {
            RouteStep steps[] = {
                { 80.0f, 1U, CUSTOM_TURN, 140, speeds[si], angles[ai], true, 0.0f },
                { 80.0f, 1U, STOP, 140, speeds[si], 0.0f, false, 0.0f },
            };
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, speeds[si] - 2.0f, speeds[si] - 2.0f);
            float d = 70.0f;
            uint32_t now = 100U;
            for (int i = 0; i < 4; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&p, gray_classify(0xF8U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            CHECK(p.state == ROUTE_EXECUTING);
            float prev_prog = 0.0f;
            float prev_des = p.arc_desired_heading_rad;
            bool saw_before_E = false, saw_after_E = false;
            for (int i = 0; i < 120 && p.state == ROUTE_EXECUTING; ++i) {
                d += speeds[si] * 0.002f;
                now += 2U;
                if (p.arc_roll_cm > 0.0f) saw_before_E = true;
                else saw_after_E = true;
                float h = p.arc_active ? fminf(angles[ai] * 0.0174532925f, p.arc_progress_rad) : 0.0f;
                route_update_pose(&p, gray_classify(0x00U, false, 0.0f), d, h, now, d, 0.0f);
                CHECK(p.arc_progress_rad >= prev_prog - 1e-5f);
                CHECK(p.arc_desired_heading_rad >= prev_des - 0.05f);
                prev_prog = p.arc_progress_rad;
                prev_des = p.arc_desired_heading_rad;
            }
            CHECK(saw_before_E && saw_after_E);
        }
    }
}

static void test_issue9_pivot_settle_no_step_at_3_4_deg(void)
{
    const float angles[2] = {90.0f, 45.0f};
    for (int ai = 0; ai < 2; ++ai) {
        RouteStep steps[] = {
            { 60.0f, 1U, CUSTOM_TURN, 100, 50.0f, angles[ai], false, 0.0f },
            { 60.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
        };
        LineFollow f;
        GraySensor gs;
        prime_and_start(&f, &gs, steps, 2U);
        f.route.state = ROUTE_EXECUTING;
        f.route.turn_approaching = false;
        f.route.entry_heading = 0.0f;
        f.route.phase_ms = 1000U;
        f.odometry.left_speed_cm_s = 48.0f;
        f.odometry.right_speed_cm_s = 2.0f;

        float target_rad = angles[ai] * 0.0174532925f;
        float prev_corr = 0.0f;
        bool have_prev = false;
        float max_step_around_3_4_deg = 0.0f;
        uint32_t now = 1000U;
        for (int k = 0; k < 200 && f.route.state == ROUTE_EXECUTING; ++k) {
            float err = target_rad * (1.0f - (float)k / 200.0f);
            if (err < 0.015f) break;
            float h = target_rad - err;
            now += 2U;
            line_follow_set_imu_yaw_rate(&f, true, 2.5f * fminf(1.0f, err / 0.25f));
            line_follow_update_heading_sample(&f, gray_classify(0x00U, false, 0.0f),
                                              (EncoderCounts){30000U, 30000U},
                                              now, 0.002f, false, HEADING_SAMPLE_OK, h);
            if (f.route.state != ROUTE_EXECUTING) break;
            if (have_prev && err < 0.12f && err > 0.02f) {
                float step = fabsf(f.correction - prev_corr);
                if (step > max_step_around_3_4_deg) max_step_around_3_4_deg = step;
            }
            prev_corr = f.correction;
            have_prev = true;
        }
        CHECK(max_step_around_3_4_deg < 2.5f);
    }
}

static void test_issue10_unified_arc_settle_rad(void)
{
    const float targets[2] = {0.785398f, 1.570796f};
    const float speeds[2] = {50.0f, 120.0f};
    for (int ti = 0; ti < 2; ++ti) {
        for (int si = 0; si < 2; ++si) {
            float expected = route_corner_arc_settle_rad(targets[ti], speeds[si]);
            RouteStep steps[] = {
                { 80.0f, 1U, CUSTOM_TURN, 140, speeds[si], targets[ti] * 57.29578f, true, 0.0f },
                { 80.0f, 1U, STOP, 140, speeds[si], 0.0f, false, 0.0f },
            };
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, speeds[si] - 2.0f, speeds[si] - 2.0f);
            float d = 70.0f; uint32_t now = 100U;
            for (int i = 0; i < 4; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&p, gray_classify(0xF8U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            CHECK(p.state == ROUTE_EXECUTING);
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(0x00U, false, 0.0f), d, 0.0f, now, d, 0.0f);
            NEAR(p.arc_settle_rad, expected, 1e-4f);
        }
    }
}

static void test_issue11_hexagon_imu_vs_encoder_ff_scale(void)
{
    const RouteStep steps[] = {
        { 50.0f, 1U, HEXAGON, 100, 50.0f, 360.0f, false, HEXAGON_ARC_APPROACH_CM },
        { 50.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
    };
    float corr_out[2] = {0.0f, 0.0f};
    for (int imu = 0; imu < 2; ++imu) {
        LineFollow f;
        GraySensor gs;
        prime_and_start(&f, &gs, steps, 2U);
        f.heading_source = imu ? HEADING_IMU : HEADING_ENCODER;
        f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
        f.base = f.left_target_cm_s = f.right_target_cm_s = 50.0f;
        f.route.state = ROUTE_EXECUTING;
        f.route.hexagon.state = HEXAGON_FOLLOWING;
        f.route.hexagon.turning = true;
        f.route.hexagon.speed_cm_s = 50.0f;
        f.route.hexagon.target_heading = 0.0f;
        f.route.hexagon.phase_cm = f.odometry.distance_cm;
        f.route.hexagon.action_ms = 100U;
        f.route.hexagon.center_x_cm = 0.0f;
        f.route.hexagon.center_y_cm = HEXAGON_ARC_RADIUS_CM;
        f.route.hexagon.last_alpha_rad = -1.570796327f;
        f.odometry.heading_rad = 0.0f;
        f.yaw_rate_rad_s = 0.0f;
        line_follow_set_imu_yaw_rate(&f, imu != 0, 0.0f);
        line_follow_update_heading_sample(&f, gray_classify(0x00U, false, 0.0f),
                                          (EncoderCounts){30000U, 30000U},
                                          102U, 0.002f, false,
                                          imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA, 0.0f);
        corr_out[imu] = f.correction;
    }
    NEAR(corr_out[0], corr_out[1], 1e-4f);
    float expected_ff = (50.0f * WHEEL_TRACK_CM / (2.0f * HEXAGON_ARC_RADIUS_CM)) /
                        ODOMETRY_HEADING_SCALE;
    CHECK(corr_out[1] > expected_ff); /* Includes positive damping term when yaw_rate=0 < omega_ref */
}

static void test_issue12_zero_lag_gyro_damping_in_maneuvers(void)
{
    const RouteStep arc_steps[] = {
        { 80.0f, 1U, RIGHT, 120, 50.0f, 0.0f, true, 5.5f },
        { 80.0f, 1U, STOP, 120, 50.0f, 0.0f, false, 0.0f },
    };
    LineFollow f0, f1;
    GraySensor gs;
    for (int k = 0; k < 2; ++k) {
        LineFollow *fp = k ? &f1 : &f0;
        prime_and_start(fp, &gs, arc_steps, 2U);
        fp->route.state = ROUTE_EXECUTING;
        fp->route.arc_active = true;
        fp->route.arc_base_heading_rad = 0.0f;
        fp->route.arc_desired_heading_rad = 0.0f;
        fp->route.arc_diff_cm_s = 15.0f;
        fp->route.phase_ms = 100U;
        fp->turn_yaw_rate_rad_s = 0.0f; /* Filtered rate still 0 */
        line_follow_set_imu_yaw_rate(fp, true, k ? 8.0f : 0.0f);
        line_follow_update_heading_sample(fp, gray_classify(0x00U, false, 0.0f),
                                          (EncoderCounts){30000U, 30000U},
                                          102U, 0.002f, false, HEADING_SAMPLE_OK, 0.0f);
    }
    /* Same-frame 8.0 rad/s gyro spike must immediately cut differential even when turn_yaw_rate_rad_s ~ 0 */
    CHECK(f0.correction - f1.correction > 10.0f);
}

static void test_issue14_stop_row_semantics(void)
{
    const RouteStep one_stop[] = {
        ROUTE_STOP(40.0f, 80, 50.0f),
    };
    RoutePlanner p;
    route_init(&p, one_stop, 1U, NULL, NULL);
    CHECK(p.valid);
    CHECK(p.repeat_count == 1U);
    route_start(&p, 0.0f, 0U);
    route_set_speed(&p, 40.0f, 40.0f);
    float d = 30.0f; uint32_t now = 100U;
    for (int i = 0; i < 6; ++i) {
        d += 0.2f; now += 2U;
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, now, d, 0.0f);
    }
    for (int i = 0; i < 6 && p.state != ROUTE_FINISHED; ++i) {
        d += 0.2f; now += 2U;
        route_update_pose(&p, gray_classify(0xFFU, true, 0.0f), d, 0.0f, now, d, 0.0f);
    }
    CHECK(p.state == ROUTE_FINISHED);
    CHECK(p.stop_pending);

    /* 1-row STOP with repeat_count == 0 must be rejected */
    p.repeat_count = 0U;
    route_start(&p, 0.0f, 0U);
    CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_INVALID);
}
#endif /* PRESET_ROUTE_ENABLED */

int main(void)
{
    test_issue13_gray_bus_health_protection();
#if !PRESET_ROUTE_ENABLED
    test_issue2_default_pure_line_follow_corners();
    test_issue3_outer_pd_tight_arc_tracking();
    printf("PASS deepseek_issues (pure_route=0 invert=%d speed=%.0f checks=%u)\n",
           GRAY_INVERT_ENABLED, (double)LINE_FOLLOW_SPEED_CM_S, checks);
#else
    test_issue1_45deg_pure_bend_confirms_and_unlocks_cruise();
    test_issue4_short_segment_respects_table_cruise();
    test_issue5_corner_arc_angle_leg_and_diag();
    test_issue6_route_init_rejects_above_vehicle_max_speed();
    test_issue7_production_90_arc_braking_coast();
    test_issue8_non90_arc_progress_monotonic_across_E();
    test_issue9_pivot_settle_no_step_at_3_4_deg();
    test_issue10_unified_arc_settle_rad();
    test_issue11_hexagon_imu_vs_encoder_ff_scale();
    test_issue12_zero_lag_gyro_damping_in_maneuvers();
    test_issue14_stop_row_semantics();
    printf("PASS deepseek_issues (preset_route=1 invert=%d checks=%u)\n",
           GRAY_INVERT_ENABLED, checks);
#endif
    return 0;
}
