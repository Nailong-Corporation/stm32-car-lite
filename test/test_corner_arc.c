/* Regression tests for refactored local-INS corner_arc_enabled = true:
 * 1. When corner_arc_enabled = true on an eligible turn row, turn_approaching
 *    is never entered and bar_hold stays disabled across pose/imu/polarity.
 * 2. Pre-turn braking coast preserves the junction-confirmation INS anchor
 *    (arc_corner_cm and arc_anchor_x/y_cm) instead of shifting the corner forward.
 * 3. Pre-turn deceleration reaches step.turn_speed before ROUTE_EXECUTING;
 *    throughout every arc frame both inner and outer wheel targets AND physical
 *    wheel speeds stay strictly > 0 (inner wheel never stops).
 * 4. Arc completion is judged by gyro turned angle reaching target_rad
 *    (+90, -90, and custom +60 deg), never exiting early at ~75-82 deg; post-turn
 *    alignment holds slow 50 cm/s^2 acceleration during resistor/offset until
 *    3 centered/aligned frames, then unlocks 400 cm/s^2 fast acceleration.
 * 5. Multi-row chains (Scheme 1 Row 0->1->2 135 cm and Row 5->6 45 cm) prove
 *    anchor_next_segment extra_out compensation opens subsequent distance gates. */
#include "gray_sensor.h"
#include "gray_test_input.h"
#include "line_follow.h"
#include "motion_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;

#define CHECK(c) do { ++checks; if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #c); \
    exit(1); \
} } while (0)

#if POSE_NAV_ENABLED
typedef struct {
    float ax, ay, bx, by;
} Seg;

static float coast_decel_cm_s2(float v)
{
    return 119.0f + 0.34f * fmaxf(0.0f, v);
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

static void plant_step_wheels(float *vl, float *vr, MotorCommand cmd, float dt)
{
    float pwml = cmd.enabled ? cmd.left : 0.0f;
    float pwmr = cmd.enabled ? cmd.right : 0.0f;
    for (int w = 0; w < 2; ++w) {
        float v = w == 0 ? *vl : *vr;
        float pwm = w == 0 ? pwml : pwmr;
        float other_pwm = w == 0 ? pwmr : pwml;
        float ac = coast_decel_cm_s2(v);
        float dv;
        if (pwm <= 0.0f && other_pwm <= 0.0f) {
            dv = -ac;
        } else if (pwm <= 0.0f && other_pwm > 0.0f) {
            dv = -1.35f * ac;
        } else {
            float v_ref = fmaxf(20.0f, v);
            float tau = fmaxf(0.12f, v_ref / coast_decel_cm_s2(v_ref));
            float v_ss = pwm / SPEED_FEEDFORWARD;
            dv = (v_ss - v) / tau;
            float drive_cap = 320.0f * fmaxf(0.0f, 1.0f - v / VEHICLE_MAX_SPEED_CM_S);
            if (dv > drive_cap) dv = drive_cap;
        }
        v = fmaxf(0.0f, v + dv * dt);
        if (w == 0) *vl = v;
        else *vr = v;
    }
}
#endif

static void step_kinematic_car(LineFollow *car, GraySensor *sensor, EncoderCounts *counts,
                               uint32_t *now_ms, float *accum_l, float *accum_r,
                               float *h, uint8_t line_mask, float vl, float vr)
{
    const float dt = 0.005f;
    const float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
    float dl = vl * dt, dr = vr * dt;
    *accum_l += dl;
    *accum_r += dr;
    int cl = (int)lroundf(*accum_l / cm_per_count);
    int cr = (int)lroundf(*accum_r / cm_per_count);
    counts->left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
    counts->right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);
    float scale = MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE;
    *h += ((vl - vr) / WHEEL_TRACK_CM) * dt * scale;
    *now_ms += 5U;
    GrayObservation obs = gray_sensor_update(sensor, raw_for_line(line_mask),
        line_follow_have_recent_position(car, *now_ms), car->reliable_position);
    line_follow_update_heading(car, obs, *counts, *now_ms, dt, false,
                               MPU6050_ENABLED != 0, *h);
}

static void test_no_turn_approach_when_arc_enabled(void)
{
    for (int dir = 0; dir < 2; ++dir) {
        RouteStep steps[] = {
            { 60.0f, 1U, CUSTOM_TURN, 100, 50.0f, dir ? 90.0f : -90.0f, true, 9.0f },
            { 60.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        CHECK(p.valid);
        p.repeat_count = 1U;
        p.start_x_cm = 0.0f;
        p.start_y_cm = 110.0f;
        p.start_heading_rad = -0.5f * (float)M_PI;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);

        float d = 0.0f;
        uint32_t ms = 0U;
        for (int i = 0; i < 80; ++i) {
            d += 0.5f;
            ms += 5U;
            route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, 0.0f, ms,
                              0.0f, 110.0f - d);
        }
        CHECK(route_target_ready(&p, d, true));
        uint8_t branch = dir ? 0xf8U : 0x1fU;
        for (int i = 0; i < 8 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f;
            ms += 5U;
            route_update_pose(&p, gray_classify(branch, true, 0.0f), d, 0.0f, ms,
                              0.0f, 110.0f - d);
            CHECK(!p.turn_approaching);
            CHECK(p.bar_hold_state == ROUTE_BAR_HOLD_NONE);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        CHECK(route_uses_corner_arc(&p));
        CHECK(!p.turn_approaching);
        CHECK(fabsf(p.turn_approach_cm) < 1e-5f);
        CHECK(p.bar_hold_state == ROUTE_BAR_HOLD_NONE);
    }
}

static void test_braking_coast_preserves_confirm_anchor(void)
{
    RouteStep steps[] = {
        { 105.0f, 1U, RIGHT, 100, 50.0f, 0.0f, true, 9.0f },
        { 60.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
    };
    RoutePlanner p;
    route_init(&p, steps, 2U, NULL, NULL);
    CHECK(p.valid);
    p.repeat_count = 1U;
    p.start_x_cm = 0.0f;
    p.start_y_cm = 110.0f;
    p.start_heading_rad = -0.5f * (float)M_PI;
    route_start(&p, 0.0f, 0U);

    float d = 0.0f, h = 0.0f;
    uint32_t ms = 0U;
    route_set_speed(&p, 70.0f, 70.0f);
    for (int i = 0; i < 160; ++i) {
        d += 0.50f;
        ms += 5U;
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, h, ms,
                          0.0f, 110.0f - d);
    }
    CHECK(route_target_ready(&p, d, true));
    for (int i = 0; i < 12 && p.state != ROUTE_BRAKING; ++i) {
        d += 0.35f;
        ms += 5U;
        route_update_pose(&p, gray_classify(0xf8U, true, 0.0f), d, h, ms,
                          0.0f, 110.0f - d);
    }
    CHECK(p.state == ROUTE_BRAKING);
    CHECK(p.arc_confirm_valid);
    float d_confirm = p.arc_confirm_cm;
#if POSE_NAV_ENABLED
    float confirm_x = p.arc_confirm_x_cm;
    float confirm_y = p.arc_confirm_y_cm;
#endif
    /* Coast ~3.0 cm in ROUTE_BRAKING while speed ramps down toward 50 cm/s. */
    for (int i = 0; i < 10; ++i) {
        float v = 68.0f - 1.6f * (float)i;
        route_set_speed(&p, v, v);
        d += v * 0.005f;
        h += 0.002f;
        ms += 5U;
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, h, ms,
                          0.0f, 110.0f - d);
        CHECK(p.state == ROUTE_BRAKING);
    }
    route_set_speed(&p, 48.0f, 48.0f);
    d += 0.24f;
    ms += 5U;
    route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, h, ms,
                      0.0f, 110.0f - d);
    CHECK(p.state == ROUTE_EXECUTING);
    const float corner_lead = GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM;
    CHECK(fabsf(p.arc_corner_cm - (d_confirm + corner_lead)) < 1e-4f);
    CHECK(fabsf(p.arc_start_cm - d) < 1e-4f);
    /* Coast consumed part of the straight approach before E, not deferred past E. */
    float expected_roll = (d_confirm + corner_lead - CORNER_ARC_RADIUS_CM) - d;
    CHECK(p.arc_roll_cm <= expected_roll + 0.2f);
#if POSE_NAV_ENABLED
    CHECK(p.arc_anchor_valid);
    CHECK(fabsf(p.arc_anchor_x_cm - confirm_x) < 0.2f);
    CHECK(fabsf(p.arc_anchor_y_cm - (confirm_y - corner_lead)) < 0.2f);
#endif
}

static void test_post_turn_stability_before_fast_accel(void)
{
    RouteStep steps[] = {
        { 105.0f, 1U, CUSTOM_TURN, 160, 50.0f, 90.0f, true, 9.0f },
        { 140.0f, 1U, STOP, 160, 50.0f, 0.0f, false, 0.0f },
    };
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow car;
    GraySensor sensor;
    line_follow_init(&car, cal, steps, 2U, NULL, NULL);
    CHECK(car.route.valid);
    car.route.repeat_count = 1U;
    gray_sensor_init(&sensor);
    EncoderCounts counts = {30000U, 30000U};
    uint32_t now_ms = 0U;
    float accum_l = 0.0f, accum_r = 0.0f, h = 0.0f;
    const float dt = 0.005f;

    for (unsigned i = 0; i < 6U; ++i) {
        now_ms += 5U;
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(0x18U),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, i == 5U,
                                   MPU6050_ENABLED != 0, h);
    }
    CHECK(car.start_result == LINE_START_ACCEPTED);
    route_start(&car.route, car.odometry.distance_cm, now_ms);

    while (car.odometry.distance_cm < 80.0f) {
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           0x18U, 48.0f, 48.0f);
        CHECK(car.state != LINE_STOPPED);
    }
    for (int i = 0; i < 12 && car.route.state != ROUTE_EXECUTING; ++i) {
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           0xf8U, 48.0f, 48.0f);
    }
    CHECK(car.route.state == ROUTE_EXECUTING);
    const float target_rad = 0.5f * (float)M_PI;
    for (int i = 0; i < 400 && car.route.state == ROUTE_EXECUTING; ++i) {
        float rem = target_rad - (h - car.route.arc_base_heading_rad);
        float vl = rem > 0.04f ? 66.0f : 56.0f;
        float vr = rem > 0.04f ? 34.0f : 44.0f;
        uint8_t m = car.route.corner_arc_complete ? 0x30U : 0x00U;
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           m, vl, vr);
        CHECK(car.state != LINE_STOPPED);
        if (car.route.state == ROUTE_EXECUTING) {
            CHECK(car.left_target_cm_s > 0.0f && car.right_target_cm_s > 0.0f);
        }
    }
    CHECK(car.route.state == ROUTE_CLEARING);
    CHECK((h - car.route.arc_base_heading_rad) >= target_rad - CORNER_ARC_EXIT_TOL_RAD - 1e-3f);

    /* Exit CLEARING on an off-center 2-channel tape 0x30 (pos=+2.0: satisfies
     * JUNCTION_CENTER_LIMIT 2.0 to leave clearing, but > POST_TURN_CENTER_LIMIT 1.5)
     * so entering Row 1 (ROUTE_FOLLOW) must hold post_turn_aligning. */
    for (int i = 0; i < 120 && car.route.state == ROUTE_CLEARING; ++i) {
        float diff_h = target_rad - h;
        float vl = 50.0f + (diff_h > 0.0f ? 1.5f : -1.5f);
        float vr = 50.0f - (diff_h > 0.0f ? 1.5f : -1.5f);
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           0x30U, vl, vr);
        CHECK(car.state != LINE_STOPPED);
    }
    CHECK(car.route.index == 1U);
    CHECK(car.route.state == ROUTE_FOLLOW);
    CHECK(car.post_turn_aligning);
    CHECK(!car.exit_accelerating);

    /* Walk through a hollow resistor (0x66) then off-center narrow line (0x30):
     * must stay in slow-accel alignment buffer with outer step <= 50 * dt. */
    float prev_peak = fmaxf(car.left_target_cm_s, car.right_target_cm_s);
    for (int i = 0; i < 12; ++i) {
        uint8_t m = i < 6 ? 0x66U : 0x30U;
        float cur_meas = prev_peak;
        float vl = cur_meas + 0.5f;
        float vr = cur_meas - 0.5f;
        if (i >= 6 && h > target_rad + 0.01f) {
            vl = cur_meas - 1.5f;
            vr = cur_meas + 1.5f;
        }
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           m, vl, vr);
        CHECK(car.state != LINE_STOPPED);
        CHECK(car.post_turn_aligning);
        CHECK(!car.exit_accelerating);
        float peak = fmaxf(car.left_target_cm_s, car.right_target_cm_s);
        CHECK(peak - prev_peak <= POST_TURN_SLOW_ACCEL_CM_S2 * dt + 1e-3f);
        prev_peak = peak;
    }

    /* Settle yaw rate <= 0.40 rad/s, heading error <= 0.05 rad, and feed
     * centered narrow line 0x18: after alignment stability unlocks, exit_accelerating
     * engages and subsequent steps ramp at TURN_EXIT_ACCEL_CM_S2 (400 cm/s^2). */
    bool unlocked = false;
    float max_fast_delta = 0.0f;
    for (int i = 0; i < 50; ++i) {
        float dh_err = target_rad - h;
        float v_cmd = prev_peak;
        float diff = fabsf(dh_err) > 0.005f ? (dh_err > 0.0f ? 2.0f : -2.0f) : 0.0f;
        step_kinematic_car(&car, &sensor, &counts, &now_ms, &accum_l, &accum_r, &h,
                           0x18U, v_cmd + diff, v_cmd - diff);
        CHECK(car.state != LINE_STOPPED);
        float peak = fmaxf(car.left_target_cm_s, car.right_target_cm_s);
        if (unlocked && peak < 90.0f) {
            float delta = peak - prev_peak;
            if (delta > max_fast_delta) max_fast_delta = delta;
        }
        if (!unlocked && !car.post_turn_aligning && car.exit_accelerating) {
            CHECK(!car.route.arc_just_exited);
            unlocked = true;
        }
        prev_peak = peak;
    }
    CHECK(unlocked);
    CHECK(max_fast_delta >= 0.8f * TURN_EXIT_ACCEL_CM_S2 * dt);
}

#if POSE_NAV_ENABLED
/* Regression for 2026-11-19 DAP field failure (Row 2 left -90 deg arc):
 * When entry heading deviates by -0.188 rad (-10.8 deg) from pose_seg_heading_rad,
 * corner arc must NOT snap arc_base_heading_rad to pose_seg_heading_rad (which
 * steered opposite before entry and exited early at -78.5 deg). It must complete
 * the full -90 deg turn relative to actual entry heading. */
static void test_skewed_entry_must_not_exit_early(void)
{
    const RouteStep steps[] = {
        { 125.0f, 1U, CUSTOM_TURN, 160, 50.0f, -90.0f, true, 9.0f },
        { 125.0f, 1U, STOP, 160, 50.0f, 0.0f, false, 0.0f },
    };
    RoutePlanner p;
    route_init(&p, steps, 2U, NULL, NULL);
    p.start_x_cm = 0.0f;
    p.start_y_cm = 110.0f;
    p.start_heading_rad = -0.5f * (float)M_PI;
    route_start(&p, 0.0f, 0U);
    p.pose_mode = true;
    p.pose_valid = true;
    p.measured_left_cm_s = 48.0f;
    p.measured_right_cm_s = 48.0f;
    const float skew = -0.188f;
    float d = 100.0f;
    uint32_t now = 1000U;
    for (int i = 0; i < 6; ++i) {
        d += 0.25f; now += 5U;
        route_update_pose(&p, gray_classify(0x18U, true, 0.0f), d, skew, now, 0.0f, 110.0f - d);
    }
    for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
        d += 0.25f; now += 5U;
        route_update_pose(&p, gray_classify(0x1fU, true, 0.0f), d, skew, now, 0.0f, 110.0f - d);
    }
    CHECK(p.state == ROUTE_EXECUTING);
    CHECK(fabsf(p.arc_base_heading_rad - skew) < 0.02f);

    float h = skew;
    for (int i = 0; i < 80; ++i) {
        d += 0.35f; now += 5U;
        if (p.arc_active && h > skew - 1.37f) h -= 0.03f;
        route_update_pose(&p, gray_classify(0x00U, false, 0.0f), d, h, now, 0.0f, 110.0f - d);
    }
    CHECK(p.arc_active);
    CHECK(!p.corner_arc_complete);
    CHECK(p.state == ROUTE_EXECUTING);

    for (int i = 0; i < 40 && p.state == ROUTE_EXECUTING; ++i) {
        d += 0.30f; now += 5U;
        if (h > skew - (float)M_PI_2) h -= 0.02f;
        route_update_pose(&p, gray_classify(0x00U, false, 0.0f), d, h, now, 0.0f, 110.0f - d);
    }
    CHECK(p.state == ROUTE_CLEARING);
    CHECK((skew - h) >= (float)M_PI_2 - CORNER_ARC_EXIT_TOL_RAD - 0.01f);
}

typedef struct {
    const char *label;
    const RouteStep *steps;
    size_t nsteps;
    const Seg *segs;
    size_t nsegs;
    float start_x;
    float start_y;
    float start_h_world;
    size_t arc_idx;
    size_t target_idx;
    bool finish_on_stop;
    float max_across_cm;
    bool check_pre_brake;
    float plant_yaw_scale; /* 0 = default (imu?1.0:ODOMETRY_HEADING_SCALE); >0 = explicit physical scrub */
} ClosedLoopSpec;

static void run_closed_loop_case(const ClosedLoopSpec *sp)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow car;
    GraySensor sensor;
    line_follow_init(&car, cal, sp->steps, sp->nsteps, NULL, NULL);
    CHECK(car.route.valid);
    car.route.repeat_count = 1U;
    gray_sensor_init(&sensor);
    EncoderCounts counts = {30000U, 30000U};
    uint32_t now_ms = 0U;
    float axle_x = sp->start_x, axle_y = sp->start_y, h = 0.0f;
    float vl = 0.0f, vr = 0.0f, accum_l = 0.0f, accum_r = 0.0f;
    const float dt = 0.005f;
    const float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;

    for (unsigned i = 0; i < 6U; ++i) {
        now_ms += 5U;
        uint8_t m = segs_mask(axle_x, axle_y, h + sp->start_h_world, sp->segs, sp->nsegs);
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(m),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, i == 5U,
                                   MPU6050_ENABLED != 0, h);
    }
    CHECK(car.start_result == LINE_START_ACCEPTED);
    car.route.start_x_cm = sp->start_x;
    car.route.start_y_cm = sp->start_y;
    car.route.start_heading_rad = sp->start_h_world;
    route_start(&car.route, car.odometry.distance_cm, now_ms);

    bool captured = false;
    bool checked_arc_exit = false;
    bool saw_exec_on_arc = false;
    float recorded_across = 999.0f;
    float pre_turn_peak = 0.0f;
    float exec_entry_speed = 999.0f;

    for (int step = 0; step < 3500; ++step) {
        plant_step_wheels(&vl, &vr, car.command, dt);
        float dl = vl * dt, dr = vr * dt;
        accum_l += dl;
        accum_r += dr;
        int cl = (int)lroundf(accum_l / cm_per_count);
        int cr = (int)lroundf(accum_r / cm_per_count);
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);
        float ds = 0.5f * (dl + dr);
        float scale = sp->plant_yaw_scale > 0.0f
            ? sp->plant_yaw_scale
            : (MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE);
        float dh = ((vl - vr) / WHEEL_TRACK_CM) * dt * scale;
        float mid_wh = h + 0.5f * dh + sp->start_h_world;
        axle_x += ds * cosf(mid_wh);
        axle_y += ds * sinf(mid_wh);
        h += dh;
        now_ms += 5U;

        RouteState prev_route = car.route.state;
        size_t prev_idx = car.route.index;
        bool prev_passing = car.route.passing_junction;
        float prev_base = car.route.arc_base_heading_rad;
        float prev_target = route_turn_target_rad(&car.route);

        uint8_t m = segs_mask(axle_x, axle_y, h + sp->start_h_world, sp->segs, sp->nsegs);
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(m),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, false,
                                   MPU6050_ENABLED != 0, h);

        if (sp->finish_on_stop && car.state == LINE_STOPPED) {
            CHECK(car.stop_reason == LINE_STOP_ROUTE_COMPLETE);
            CHECK(car.route.state == ROUTE_FINISHED);
            CHECK(car.route.index >= sp->target_idx);
            captured = true;
            break;
        }
        CHECK(car.state != LINE_STOPPED);

        if (car.route.index == sp->arc_idx && prev_route != ROUTE_EXECUTING) {
            float fast_v = fmaxf(vl, vr);
            if (fast_v > pre_turn_peak) pre_turn_peak = fast_v;
        }
        if (car.route.index == sp->arc_idx && prev_route != ROUTE_EXECUTING &&
            car.route.state == ROUTE_EXECUTING) {
            exec_entry_speed = fmaxf(vl, vr);
        }
        if (car.route.index < sp->nsteps && car.route.steps[car.route.index].corner_arc_enabled) {
            CHECK(!car.route.turn_approaching);
        }
        if (car.route.state == ROUTE_EXECUTING && !car.route.passing_junction &&
            route_uses_corner_arc(&car.route)) {
            if (car.route.index == sp->arc_idx) saw_exec_on_arc = true;
            CHECK(car.left_target_cm_s > 0.0f && car.right_target_cm_s > 0.0f);
            CHECK(vl > 2.0f && vr > 2.0f);
        }
        if (prev_route == ROUTE_EXECUTING && !prev_passing &&
            car.route.state == ROUTE_CLEARING &&
            sp->steps[prev_idx].corner_arc_enabled) {
            float arc_dir = prev_target < 0.0f ? -1.0f : 1.0f;
            float turned = (h - prev_base) * arc_dir;
            CHECK(turned >= fabsf(prev_target) - CORNER_ARC_EXIT_TOL_RAD - 1e-3f);
            if (prev_idx == sp->arc_idx) checked_arc_exit = true;
        }
        if (car.route.state == ROUTE_CLEARING && car.route.index == sp->arc_idx) {
            recorded_across = fabsf(car.route.arc_across_cm);
        }
        if (!sp->finish_on_stop &&
            car.route.index >= sp->target_idx && car.route.state == ROUTE_FOLLOW &&
            car.state == LINE_TRACKING && m != 0U &&
            !car.post_turn_aligning) {
            captured = true;
            break;
        }
    }
    CHECK(captured);
    CHECK(saw_exec_on_arc);
    CHECK(checked_arc_exit);
    CHECK(recorded_across <= sp->max_across_cm);
    if (sp->check_pre_brake) {
        CHECK(pre_turn_peak > sp->steps[sp->arc_idx].turn_speed + 5.0f);
        CHECK(exec_entry_speed <= sp->steps[sp->arc_idx].turn_speed + 0.5f);
    }
    printf("PASS %s (across=%.2f cm, pre=%.1f->%.1f, invert=%d imu=%d pose=%d)\n",
           sp->label, recorded_across, pre_turn_peak, exec_entry_speed,
           GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}
#endif

static void test_per_step_arc_radius_and_cache(void)
{
    /* 1) Validation: 0.0f falls back to global CORNER_ARC_RADIUS_CM;
     *    explicit R > W/2 accepted; <= W/2, negative, or NaN rejected. */
    {
        RouteStep ok_default[] = {
            ROUTE_ARC_RIGHT(60.0f, 80, 55.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, ok_default, 2U, NULL, NULL);
        CHECK(p.valid && route_uses_corner_arc(&p));
        CHECK(p.arc_disabled_reason == CORNER_ARC_ENABLED_OK);
        CHECK(fabsf(route_arc_radius_cm(&p) - CORNER_ARC_RADIUS_CM) < 1e-4f);
    }
    {
        const float custom_r = CORNER_ARC_RADIUS_CM - 2.0f;
        RouteStep ok_custom[] = {
            ROUTE_ARC_RIGHT_R(60.0f, 80, 55.0f, custom_r),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, ok_custom, 2U, NULL, NULL);
        CHECK(p.valid && route_uses_corner_arc(&p));
        CHECK(p.arc_disabled_reason == CORNER_ARC_ENABLED_OK);
        CHECK(fabsf(route_arc_radius_cm(&p) - custom_r) < 1e-4f);
        /* Smaller radius produces higher nominal omega -> larger dynamic settle band
         * (50 cm/s keeps R=11..15 cm strictly inside (CORNER_ARC_SETTLE_RAD, 0.65*pi/2)). */
        float s_small = route_corner_arc_settle_rad_r(0.5f * (float)M_PI, 50.0f, custom_r);
        float s_large = route_corner_arc_settle_rad_r(0.5f * (float)M_PI, 50.0f, CORNER_ARC_RADIUS_CM + 2.0f);
        CHECK(s_small > s_large);
        CHECK(fabsf(route_corner_arc_settle_rad(0.5f * (float)M_PI, 50.0f) -
                    route_corner_arc_settle_rad_r(0.5f * (float)M_PI, 50.0f, CORNER_ARC_RADIUS_CM)) < 1e-5f);
    }
    {
        const float bad_radii[] = {
            WHEEL_TRACK_CM * 0.5f,
            WHEEL_TRACK_CM * 0.5f - 1.0f,
            -5.0f,
            NAN,
        };
        for (size_t i = 0U; i < sizeof(bad_radii) / sizeof(bad_radii[0]); ++i) {
            RouteStep bad[] = {
                ROUTE_ARC_RIGHT_R(60.0f, 80, 55.0f, bad_radii[i]),
                ROUTE_STOP(60.0f, 80, 50.0f),
            };
            RoutePlanner p;
            route_init(&p, bad, 2U, NULL, NULL);
            CHECK(!p.valid && p.failure == ROUTE_FAILURE_INVALID);
        }
        /* Negative/NaN radius must be rejected even when corner_arc_enabled == false. */
        RouteStep bad_pivot[] = {
            { 60.0f, 1U, RIGHT, 80, 55.0f, 0.0f, false, 7.5f, -1.0f },
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, bad_pivot, 2U, NULL, NULL);
        CHECK(!p.valid && p.failure == ROUTE_FAILURE_INVALID);
    }
    /* 2) Regression for corner_arc_update() static cache invalidation across differing R
     *    with identical (target, wh0, dir). */
    {
        const float r1 = CORNER_ARC_RADIUS_CM;
        const float r2 = CORNER_ARC_RADIUS_CM - 3.0f; /* 10.0 cm under test W=14, R=13 */
        RouteStep s1[] = {
            ROUTE_ARC_RIGHT_R(60.0f, 80, 50.0f, r1),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RouteStep s2[] = {
            ROUTE_ARC_RIGHT_R(60.0f, 80, 50.0f, r2),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p[2];
        const RouteStep *tabs[2] = { s1, s2 };
        float roll_at_exec[2] = { 0.0f, 0.0f };
        for (int k = 0; k < 2; ++k) {
            route_init(&p[k], tabs[k], 2U, NULL, NULL);
            CHECK(p[k].valid && route_uses_corner_arc(&p[k]));
            p[k].repeat_count = 1U;
            p[k].start_x_cm = 0.0f;
            p[k].start_y_cm = 110.0f;
            p[k].start_heading_rad = -0.5f * (float)M_PI;
            route_start(&p[k], 0.0f, 0U);
            route_set_speed(&p[k], 45.0f, 45.0f);
            float d = 0.0f;
            uint32_t ms = 0U;
            for (int i = 0; i < 80; ++i) {
                d += 0.5f;
                ms += 5U;
                route_update_pose(&p[k], gray_classify(0x18U, true, 0.0f), d, 0.0f, ms,
                                  0.0f, 110.0f - d);
            }
            for (int i = 0; i < 8 && p[k].state != ROUTE_EXECUTING; ++i) {
                d += 0.1f;
                ms += 5U;
                route_update_pose(&p[k], gray_classify(0xf8U, true, 0.0f), d, 0.0f, ms,
                                  0.0f, 110.0f - d);
            }
            CHECK(p[k].state == ROUTE_EXECUTING);
            /* Run one corner_arc_update step with identical (target, wh0, dir) and different R. */
            d += 0.2f;
            ms += 5U;
            route_update_pose(&p[k], gray_classify(0x18U, true, 0.0f), d, 0.0f, ms,
                              0.0f, 110.0f - d);
            roll_at_exec[k] = p[k].arc_roll_cm;
        }
        /* For 90 deg, tan(45 deg) = 1.0 -> smaller R2 reduces tan_len by (r1 - r2),
         * so roll_cm = proj - tan_len increases by exactly (r1 - r2). */
        CHECK(fabsf((roll_at_exec[1] - roll_at_exec[0]) - (r1 - r2)) < 0.05f);
    }
}

int main(void)
{
    test_no_turn_approach_when_arc_enabled();
    test_braking_coast_preserves_confirm_anchor();
    test_post_turn_stability_before_fast_accel();
    test_per_step_arc_radius_and_cache();
#if POSE_NAV_ENABLED
    test_skewed_entry_must_not_exit_early();
    /* 1) Scheme 1 Row 0 -> Row 1 (30 cm) -> Row 2 (135 cm STOP) verifying
     *    pre-brake, inner wheel > 0, gyro 90 deg completion, and extra_out origin. */
    const RouteStep s_r01[] = {
        { 105.0f, 1U, CUSTOM_TURN, 100, 50.0f, 90.0f, true, 9.0f },
        { 30.0f, 1U, CUSTOM_TURN, 100, 50.0f, 90.0f, true, 9.0f },
        { 135.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
    };
    const Seg seg_r01[] = {
        {0.0f, 110.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 55.0f, 0.0f},
        {55.0f, 0.0f, 55.0f, 140.0f},
        {55.0f, 140.0f, 100.0f, 140.0f},
    };
    ClosedLoopSpec spec_r01 = {
        "scheme1_row0_row1_row2", s_r01, 3U, seg_r01, 4U,
        0.0f, 110.0f, -0.5f * (float)M_PI, 1U, 2U, true, 2.5f, true
    };
    run_closed_loop_case(&spec_r01);

    /* 2) Left -90 deg turn Row 5 (140 cm vs 150 cm physical) -> Row 6 (45 cm STOP). */
    const RouteStep s_left[] = {
        { 140.0f, 1U, CUSTOM_TURN, 100, 50.0f, -90.0f, true, 9.0f },
        { 45.0f, 1U, STOP, 100, 50.0f, 0.0f, false, 0.0f },
    };
    const Seg seg_left[] = {
        {245.0f, 170.0f, 95.0f, 170.0f},
        {95.0f, 170.0f, 95.0f, 220.0f},
        {95.0f, 220.0f, 155.0f, 220.0f},
    };
    ClosedLoopSpec spec_left = {
        "left_140_vs_150_row6", s_left, 2U, seg_left, 3U,
        245.0f, 170.0f, (float)M_PI, 0U, 1U, true, 2.5f, true
    };
    run_closed_loop_case(&spec_left);

    /* 3) Fast 160 -> 64 cm/s rolling corner arc. */
    const RouteStep s_fast[] = {
        { 145.0f, 1U, CUSTOM_TURN, 160, 64.0f, 90.0f, true, 9.0f },
        { 175.0f, 1U, STOP, 160, 64.0f, 0.0f, false, 0.0f },
    };
    const Seg seg_fast[] = {
        {0.0f, 150.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 180.0f, 0.0f},
    };
    ClosedLoopSpec spec_fast = {
        "right_160_64", s_fast, 2U, seg_fast, 2U,
        0.0f, 150.0f, -0.5f * (float)M_PI, 0U, 1U, false, CORNER_ARC_EXIT_TOL_CM, true
    };
    run_closed_loop_case(&spec_fast);

    /* 4) Custom 60 deg rolling corner arc (completes at 60 deg by gyro, inner > 0). */
    const RouteStep s_c60[] = {
        { 145.0f, 1U, CUSTOM_TURN, 140, 50.0f, 60.0f, true, 9.0f },
        { 145.0f, 1U, STOP, 140, 50.0f, 0.0f, false, 0.0f },
    };
    const Seg seg_c60[] = {
        {0.0f, 150.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 129.90f, -75.0f},
    };
    ClosedLoopSpec spec_c60 = {
        "custom_60_deg", s_c60, 2U, seg_c60, 2U,
        0.0f, 150.0f, -0.5f * (float)M_PI, 0U, 1U, false, 2.5f, true, 0.0f
    };
    run_closed_loop_case(&spec_c60);

    /* 5) Real-car physical tire scrub (yaw_gain = ODOMETRY_HEADING_SCALE = 0.748)
     *    under BOTH IMU and encoder modes: must not overshoot north and run parallel. */
    ClosedLoopSpec spec_real_scrub = {
        "real_scrub_row0_row1_row2", s_r01, 3U, seg_r01, 4U,
        0.0f, 110.0f, -0.5f * (float)M_PI, 1U, 2U, true,
        (MPU6050_ENABLED ? 2.0f : 2.5f), true, ODOMETRY_HEADING_SCALE
    };
    run_closed_loop_case(&spec_real_scrub);
#endif
    printf("PASS corner_arc checks=%u (invert=%d imu=%d pose=%d)\n",
           checks, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
    return 0;
}
