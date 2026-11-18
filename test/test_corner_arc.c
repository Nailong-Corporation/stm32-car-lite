/* Regression tests for corner_arc_enabled = true:
 * 1. When corner_arc_enabled = true on an eligible 90-deg row, turn_approaching
 *    is never entered and turn_approach_cm is cleared (no post-junction straight
 *    approach before arc control), across pose/imu/polarity combinations.
 * 2. Closed-loop Scheme 1 Row 0 (cruise=100, turn=50, jc=1): decel_engaged
 *    decelerates before the corner so ROUTE_BRAKING does not coast past E,
 *    radial tracking prevents outside parallel overshoot, and the car
 *    recaptures the outgoing y=0 tape cleanly.
 * 3. Cumulative table-length drift (Scheme 1 Row 0->1 with 30 cm Row 1, and
 *    left -90 deg Row 5 with 140 cm vs 150 cm) anchors the arc corner at the
 *    confirmed junction and exits onto the outgoing tape.
 * 4. High-speed 160 -> 64 right-angle rolling arc completes without parallel
 *    overshoot. */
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
#endif

static void test_no_turn_approach_when_arc_enabled(void)
{
    for (int dir = 0; dir < 2; ++dir) {
        RouteStep steps[] = {
            {1U, 50.0f, CUSTOM_TURN, 100, dir ? 90.0f : -90.0f, true, 60.0f, 0.0f, 9.0f},
            {1U, 50.0f, STOP,        100, 0.0f, false, 60.0f, 0.0f, 0.0f},
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        CHECK(p.valid);
        p.repeat_count = 1U;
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

#if POSE_NAV_ENABLED
static void run_closed_loop_case(const char *label, const RouteStep *steps, size_t nsteps,
                                 const Seg *segs, size_t nsegs,
                                 float start_x, float start_y, float start_h_world,
                                 size_t target_idx, float max_across_cm)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow car;
    GraySensor sensor;
    line_follow_init(&car, cal, steps, nsteps, NULL, NULL);
    CHECK(car.route.valid);
    gray_sensor_init(&sensor);
    EncoderCounts counts = {30000U, 30000U};
    uint32_t now_ms = 0U;
    float axle_x = start_x, axle_y = start_y, h = 0.0f;
    float vl = 0.0f, vr = 0.0f, accum_l = 0.0f, accum_r = 0.0f;
    const float dt = 0.005f;
    const float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;

    for (unsigned i = 0; i < 6U; ++i) {
        now_ms += 5U;
        uint8_t m = segs_mask(axle_x, axle_y, h + start_h_world, segs, nsegs);
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(m),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, i == 5U,
                                   MPU6050_ENABLED != 0, h);
    }
    CHECK(car.start_result == LINE_START_ACCEPTED);
    car.route.start_x_cm = start_x;
    car.route.start_y_cm = start_y;
    car.route.start_heading_rad = start_h_world;
    route_start(&car.route, car.odometry.distance_cm, now_ms);

    bool captured = false;
    float recorded_across = 999.0f;
    for (int step = 0; step < 2500 && car.state != LINE_STOPPED; ++step) {
        float pwml = car.command.enabled ? car.command.left : 0.0f;
        float pwmr = car.command.enabled ? car.command.right : 0.0f;
        for (int w = 0; w < 2; ++w) {
            float v = w == 0 ? vl : vr;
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
            if (w == 0) vl = v;
            else vr = v;
        }
        float dl = vl * dt, dr = vr * dt;
        accum_l += dl;
        accum_r += dr;
        int cl = (int)lroundf(accum_l / cm_per_count);
        int cr = (int)lroundf(accum_r / cm_per_count);
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);
        float ds = 0.5f * (dl + dr);
        float scale = MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE;
        float dh = ((vl - vr) / WHEEL_TRACK_CM) * dt * scale;
        float mid_wh = h + 0.5f * dh + start_h_world;
        axle_x += ds * cosf(mid_wh);
        axle_y += ds * sinf(mid_wh);
        h += dh;
        now_ms += 5U;

        uint8_t m = segs_mask(axle_x, axle_y, h + start_h_world, segs, nsegs);
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(m),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, false,
                                   MPU6050_ENABLED != 0, h);
        CHECK(car.state != LINE_STOPPED);
        if (car.route.index < target_idx && car.route.steps[car.route.index].corner_arc_enabled) {
            CHECK(!car.route.turn_approaching);
        }
        if (car.route.state == ROUTE_CLEARING && car.route.index == target_idx - 1U) {
            recorded_across = fabsf(car.route.arc_across_cm);
        }
        if (car.route.index >= target_idx && car.route.state == ROUTE_FOLLOW &&
            car.state == LINE_TRACKING && m != 0U) {
            captured = true;
            break;
        }
    }
    CHECK(captured);
    CHECK(recorded_across <= max_across_cm);
    printf("PASS %s (across=%.2f cm, invert=%d imu=%d pose=%d)\n",
           label, recorded_across, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}
#endif

int main(void)
{
    test_no_turn_approach_when_arc_enabled();
#if POSE_NAV_ENABLED
    /* 1) Scheme 1 Row 0 + Row 1 (100->50, Row 0 jc=1, Row 1 table 30 cm vs 55 cm physical). */
    const RouteStep s_r01[] = {
        {1U, 50.0f, CUSTOM_TURN, 100, 90.0f, true, 105.0f, 0.0f, 9.0f},
        {1U, 50.0f, CUSTOM_TURN, 100, 90.0f, true,  30.0f, 0.0f, 9.0f},
        {1U, 50.0f, STOP,        100,  0.0f, false, 135.0f, 0.0f, 0.0f},
    };
    const Seg seg_r01[] = {
        {0.0f, 110.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 55.0f, 0.0f},
        {55.0f, 0.0f, 55.0f, 140.0f},
    };
    run_closed_loop_case("scheme1_row0_row1", s_r01, 3U, seg_r01, 3U,
                         0.0f, 110.0f, -0.5f * (float)M_PI, 2U, 2.5f);

    /* 2) Left -90 deg turn with 10 cm table mismatch (140 cm vs 150 cm). */
    const RouteStep s_left[] = {
        {1U, 50.0f, CUSTOM_TURN, 100, -90.0f, true, 140.0f, 0.0f, 9.0f},
        {1U, 50.0f, STOP,        100,   0.0f, false, 45.0f, 0.0f, 0.0f},
    };
    const Seg seg_left[] = {
        {245.0f, 170.0f, 95.0f, 170.0f},
        {95.0f, 170.0f, 95.0f, 220.0f},
    };
    run_closed_loop_case("left_140_vs_150", s_left, 2U, seg_left, 2U,
                         245.0f, 170.0f, (float)M_PI, 1U, 2.5f);

    /* 3) Fast 160 -> 64 cm/s rolling corner arc. */
    const RouteStep s_fast[] = {
        {1U, 64.0f, CUSTOM_TURN, 160, 90.0f, true, 145.0f, 0.0f, 9.0f},
        {1U, 64.0f, STOP,        160,  0.0f, false, 50.0f, 0.0f, 0.0f},
    };
    const Seg seg_fast[] = {
        {0.0f, 150.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 55.0f, 0.0f},
    };
    run_closed_loop_case("right_160_64", s_fast, 2U, seg_fast, 2U,
                         0.0f, 150.0f, -0.5f * (float)M_PI, 1U, CORNER_ARC_EXIT_TOL_CM);
#endif
    printf("PASS corner_arc checks=%u (invert=%d imu=%d pose=%d)\n",
           checks, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
    return 0;
}
