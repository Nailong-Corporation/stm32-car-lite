/* Regression suite for post-turn alignment-gated acceleration:
 * 1. Centered narrow line AND aligned heading (<= POST_TURN_ALIGNED_HEADING_RAD):
 *    immediate fast acceleration (TURN_EXIT_ACCEL_CM_S2 = 400 cm/s^2).
 * 2. Aligned heading but off-center or lost line: slow acceleration
 *    (POST_TURN_SLOW_ACCEL_CM_S2 = 50 cm/s^2, capped at 60 cm/s) until 3 centered
 *    frames restore fast 400 cm/s^2 acceleration.
 * 3. Resistor horizontal bar trap (DAP Step 6->7 reproduction: 0x1c/0x18 looks
 *    centered while chassis heading is -5.55 deg = -0.097 rad off): stays in
 *    slow acceleration, ignores resistor side-branch bar_hold, and closed-loop
 *    plant recovers onto the main line, fixes heading, then accelerates to cruise.
 * 4. Multi-turn sequence: alignment sample count never leaks from turn 1 to turn 2.
 * 5. Multi-turn / HEXAGON +360 deg (+2*pi) wrapped heading alignment works. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
static const char *case_name = "init";

#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL [%s] %s:%d: %s\n", case_name, __func__, __LINE__, #x); \
    exit(1); \
} } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((a) - (b)) <= (tol))

typedef struct {
    LineFollow car;
    GraySensor sensor;
    EncoderCounts counts;
    float accum_left_cm, accum_right_cm;
    float heading_rad;
    uint32_t now_ms;
} SimRig;

static const float k_pi = 3.14159265359f;

static void rig_start(SimRig *r, const RouteStep *steps, size_t count)
{
    memset(r, 0, sizeof(*r));
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    line_follow_init(&r->car, cal, steps, count, NULL, NULL);
    CHECK(r->car.route.valid);
    r->car.route.repeat_count = 1U;
    gray_sensor_init(&r->sensor);
    r->counts = (EncoderCounts){30000U, 30000U};
    for (unsigned i = 0; i < 6U; ++i) {
        r->now_ms += 5U;
        GrayObservation obs = gray_sensor_update(&r->sensor, raw_for_line(0x18U),
            line_follow_have_recent_position(&r->car, r->now_ms), r->car.reliable_position);
        line_follow_update_heading(&r->car, obs, r->counts, r->now_ms, 0.005f,
                                   i == 5U, MPU6050_ENABLED != 0, 0.0f);
    }
    CHECK(r->car.start_result == LINE_START_ACCEPTED);
    CHECK(r->car.state == LINE_TRACKING);
}

static void rig_feed_motion(SimRig *r, uint8_t mask, float dl_cm, float dr_cm,
                            float dh_rad)
{
    const float dt = 0.005f;
    const float cm_per_count = k_pi * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
    float l_step = dl_cm;
    float r_step = dr_cm;
    if (!MPU6050_ENABLED && fabsf(dh_rad) > 0.0f) {
        float ds = 0.5f * (dl_cm + dr_cm);
        float diff = 0.5f * WHEEL_TRACK_CM * dh_rad / ODOMETRY_HEADING_SCALE;
        l_step = ds + diff;
        r_step = ds - diff;
    }
    r->accum_left_cm += l_step;
    r->accum_right_cm += r_step;
    int cl = (int)lroundf(r->accum_left_cm / cm_per_count);
    int cr = (int)lroundf(r->accum_right_cm / cm_per_count);
    r->counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
    r->counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);
    r->heading_rad += dh_rad;
    r->now_ms += 5U;
    GrayObservation obs = gray_sensor_update(&r->sensor, raw_for_line(mask),
        line_follow_have_recent_position(&r->car, r->now_ms), r->car.reliable_position);
    line_follow_update_heading(&r->car, obs, r->counts, r->now_ms, dt, false,
                               MPU6050_ENABLED != 0, r->heading_rad);
    CHECK(r->car.state != LINE_STOPPED);
    CHECK(r->car.route.failure == ROUTE_FAILURE_NONE);
}

static void rig_feed_straight(SimRig *r, uint8_t mask, float speed_cm_s)
{
    float ds = speed_cm_s * 0.005f;
    rig_feed_motion(r, mask, ds, ds, 0.0f);
}

static void rig_feed_pivot(SimRig *r, uint8_t mask, float dh_rad)
{
    const float scale = MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE;
    float arc = WHEEL_TRACK_CM * fabsf(dh_rad) / scale;
    float dl = (dh_rad > 0.0f) ? arc : 0.0f;
    float dr = (dh_rad < 0.0f) ? arc : 0.0f;
    rig_feed_motion(r, mask, dl, dr, dh_rad);
}

static const RouteStep k_default_steps[3] = {
    {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f, 0.0f, 9.0f},
    {5U, 50.0f, CUSTOM_TURN, 160, -90.0f, false, 265.0f, 0.0f, 9.0f},
    {1U, 50.0f, STOP,         80,   0.0f, false, 105.0f, 0.0f, 0.0f},
};

/* Complete Step 0 (45 cm, -90 deg left turn, 9 cm approach) up to ROUTE_CLEARING
 * with a prescribed exit heading error (rad relative to -pi/2) and mask. */
static void drive_to_turn_clearing(SimRig *r, float exit_heading_err_rad,
                                   uint8_t clearing_mask)
{
    rig_start(r, k_default_steps, 3U);

    /* Ramp startup elapsed at 18 cm/s so distance gate (17.15 cm) opens while
     * staying well before the 14 cm waypoint exit radius (50 - 14 = 36 cm). */
    while (r->car.odometry.distance_cm < 18.0f ||
           r->car.startup_elapsed_s < STARTUP_RAMP_TIME_S) {
        rig_feed_straight(r, 0x18U, 18.0f);
    }
    CHECK(r->car.route.state == ROUTE_FOLLOW);

    /* Trigger left branch node -> ROUTE_EXECUTING (turn_approaching). */
    for (unsigned i = 0; i < 12U && r->car.route.state != ROUTE_EXECUTING; ++i) {
        rig_feed_straight(r, 0x1fU, 18.0f);
    }
    CHECK(r->car.route.state == ROUTE_EXECUTING);
    CHECK(r->car.route.turn_approaching);

    /* Consume 9 cm straight approach. */
    while (r->car.route.turn_approaching) {
        rig_feed_straight(r, 0x18U, 18.0f);
    }
    CHECK(r->car.route.state == ROUTE_EXECUTING && !r->car.route.turn_approaching);

    /* Pivot to (-pi/2 + exit_heading_err_rad) cleanly so yaw rate settles near 0. */
    float target_h = -0.5f * k_pi + exit_heading_err_rad;
    float start_h = r->heading_rad;
    const unsigned pivot_steps = 80U;
    for (unsigned i = 1U; i <= pivot_steps; ++i) {
        float next_h = start_h + (target_h - start_h) * (float)i / (float)pivot_steps;
        float dh = next_h - r->heading_rad;
        rig_feed_pivot(r, 0x00U, dh);
    }
    /* Hold target angle briefly until yaw rate decays and exit confirms. */
    for (unsigned i = 0; i < 20U && r->car.route.state == ROUTE_EXECUTING; ++i) {
        rig_feed_straight(r, clearing_mask, 16.0f);
    }
    CHECK(r->car.route.state == ROUTE_CLEARING && r->car.route.index == 0U);
}

static void test_case1_centered_and_aligned_fast_accel(void)
{
    case_name = "case1_centered_aligned";
    SimRig r;
    drive_to_turn_clearing(&r, 0.01f, 0x18U);

    /* Advance through ROUTE_CLEARING with centered 0x18 and 0.01 rad error.
     * Note: measured wheel speed is set >= target so TRACKING_SPEED_LEAD does
     * not mask the pure 400 cm/s^2 target ramp rate. */
    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x18U, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(!r.car.post_turn_aligning);
    CHECK(r.car.exit_accelerating);
    CHECK(!r.car.route.post_turn_slow);

    float prev_outer = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    CHECK(prev_outer > 20.5f); /* First ROUTE_FOLLOW frame already stepped up at 400 cm/s^2 */

    /* Feed fast measured wheel speed (140 cm/s) for 20 frames (100 ms):
     * TURN_EXIT_ACCEL_CM_S2 * 0.10 s ramp! */
    for (unsigned i = 0; i < 20U; ++i) {
        rig_feed_straight(&r, 0x18U, 140.0f);
    }
    float after_outer = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    NEAR(after_outer - prev_outer, 20.0f * 0.005f * TURN_EXIT_ACCEL_CM_S2, 1.5f);
    printf("PASS %s (invert=%d imu=%d pose=%d): delta_100ms=%.2f cm/s\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED,
           (double)(after_outer - prev_outer));
}

static void test_case2_off_center_slow_then_fast(void)
{
    case_name = "case2_off_center_slow_then_fast";
    SimRig r;
    /* Angle is accurate (+0.01 rad <= 0.05 rad), but exit line sits off-center at 0x0c (pos=-2 > 1.5). */
    drive_to_turn_clearing(&r, 0.01f, 0x0cU);

    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x0cU, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(r.car.post_turn_aligning);
    CHECK(!r.car.exit_accelerating);

    /* Even with high measured speed (120 cm/s) and continuous off-center 0x06
     * (100 ms = 20 frames), outer target must rise at 50 cm/s^2 (+5 cm/s) <= 60 cm/s,
     * AND Position PID must still actively steer toward the line! */
    float start_outer = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    for (unsigned i = 0; i < 20U; ++i) {
        rig_feed_straight(&r, 0x06U, 120.0f);
        CHECK(r.car.post_turn_aligning);
        CHECK(!r.car.exit_accelerating);
        CHECK(r.car.state == LINE_TRACKING);
        if (i >= LINE_CONFIRM_SAMPLES) {
            CHECK(r.car.right_target_cm_s - r.car.left_target_cm_s >= 8.0f);
        }
        float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        CHECK(peak <= POST_TURN_UNALIGNED_SPEED_CM_S + 0.05f);
    }
    float slow_outer = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    NEAR(slow_outer - start_outer, 5.0f, 0.5f); /* 50 cm/s^2 * 0.10 s = +5 cm/s */

    /* Temporary blank 0x00 followed by 0x06 still keeps slow-align cap & state. */
    for (unsigned i = 0; i < 20U; ++i) {
        rig_feed_straight(&r, (i < 5U) ? 0x00U : 0x06U, 120.0f);
        CHECK(r.car.post_turn_aligning);
        CHECK(!r.car.exit_accelerating);
        float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        CHECK(peak <= POST_TURN_UNALIGNED_SPEED_CM_S + 0.05f);
    }

    /* Now bring the line cleanly to center (0x18) for 3 consecutive filtered frames. */
    for (unsigned i = 0; i < SENSOR_FILTER_SAMPLES + LINE_CONFIRM_SAMPLES + 2U &&
         r.car.post_turn_aligning; ++i) {
        rig_feed_straight(&r, 0x18U, 120.0f);
    }
    CHECK(!r.car.post_turn_aligning);
    CHECK(r.car.exit_accelerating);
    float before_fast = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    for (unsigned i = 0; i < 20U; ++i) {
        rig_feed_straight(&r, 0x18U, 160.0f);
    }
    float after_fast = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    NEAR(after_fast - before_fast, 20.0f * 0.005f * TURN_EXIT_ACCEL_CM_S2, 1.5f);
    printf("PASS %s (invert=%d imu=%d pose=%d): slow_delta=%.2f fast_delta=%.2f\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED,
           (double)(slow_outer - start_outer), (double)(after_fast - before_fast));
}

static void test_case3a_resistor_bar_misaligned_trap(void)
{
    case_name = "case3a_resistor_trap";
    SimRig r;
    /* Replicate DAP Step 6->7: -0.097 rad (-5.55 deg) heading error while sensor
     * sees centered 0x1c / 0x18 on a hollow resistor's horizontal bar! */
    drive_to_turn_clearing(&r, -0.097f, 0x1cU);
    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x1cU, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(r.car.post_turn_aligning);
    CHECK(!r.car.exit_accelerating);

    /* Feed 30 frames of centered 0x18 (and 0x1c), then 0x3c wide bar, 0x66 hollow,
     * and 0xf8 side branch while heading stays -0.097 rad off. Must NEVER unlock
     * fast acceleration, and 0xf8 must NOT latch ROUTE_BAR_HOLD_SIDE. */
    for (unsigned i = 0; i < 40U; ++i) {
        uint8_t m = (i < 20U) ? 0x18U : (i < 26U) ? 0x3cU : (i < 32U) ? 0x66U : 0xf8U;
        rig_feed_straight(&r, m, 100.0f);
        CHECK(r.car.post_turn_aligning);
        CHECK(!r.car.exit_accelerating);
        if (POSE_NAV_ENABLED) CHECK(r.car.route.bar_hold_state != ROUTE_BAR_HOLD_SIDE);
        float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        CHECK(peak <= POST_TURN_UNALIGNED_SPEED_CM_S + 0.05f);
    }

    /* Fix heading smoothly back to -pi/2 + 0.01 rad while centered on 0x18. */
    for (unsigned i = 0; i < 30U; ++i) {
        float target_h = -0.5f * k_pi + 0.01f;
        float dh = (target_h - r.heading_rad) * 0.25f;
        rig_feed_motion(&r, 0x18U, 0.5f, 0.5f, dh);
    }
    CHECK(!r.car.post_turn_aligning);
    CHECK(r.car.exit_accelerating);
    printf("PASS %s (invert=%d imu=%d pose=%d)\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}

static float coast_decel_cm_s2(float v)
{
    return 130.0f + 0.25f * fmaxf(0.0f, v);
}

/* Real 8-channel sensor geometry against a 1.3 cm wide white line at lat_cm. */
static uint8_t line_bits_at(float sensor_lat_cm, float line_lat_cm)
{
    uint8_t m = 0U;
    for (unsigned i = 0; i < 8U; ++i) {
        float ch = sensor_lat_cm + ((float)i - 3.5f) * GRAY_SENSOR_PITCH_CM;
        if (fabsf(ch - line_lat_cm) <= 0.65f) m |= (uint8_t)(1U << i);
    }
    return m;
}

static void test_case3b_closed_loop_resistor_recovery(void)
{
    case_name = "case3b_closed_loop_resistor";
    static const RouteStep steps[3] = {
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f, 0.0f, 9.0f},
        {5U, 50.0f, CUSTOM_TURN, 160, -90.0f, false, 265.0f, 0.0f, 9.0f},
        {1U, 50.0f, STOP,         80,   0.0f, false, 105.0f, 0.0f, 0.0f},
    };
    SimRig r;
    rig_start(&r, steps, 3U);

    /* Advance Step 0 to post-pivot CLEARING with realistic -5.55 deg (-0.097 rad) error. */
    while (r.car.odometry.distance_cm < 18.0f ||
           r.car.startup_elapsed_s < STARTUP_RAMP_TIME_S) {
        rig_feed_straight(&r, 0x18U, 18.0f);
    }
    for (unsigned i = 0; i < 12U && r.car.route.state != ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0x1fU, 18.0f);
    }
    while (r.car.route.turn_approaching) {
        rig_feed_straight(&r, 0x18U, 18.0f);
    }
    float target_h = -0.5f * k_pi - 0.097f;
    float start_h = r.heading_rad;
    for (unsigned i = 1U; i <= 80U; ++i) {
        float next_h = start_h + (target_h - start_h) * (float)i / 80.0f;
        float dh = next_h - r.heading_rad;
        rig_feed_pivot(&r, 0x00U, dh);
    }
    for (unsigned i = 0; i < 6U && r.car.route.state == ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0x1cU, 18.0f);
    }
    CHECK(r.car.route.state == ROUTE_CLEARING);
    while (r.car.route.index == 0U) {
        rig_feed_straight(&r, 0x1cU, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(r.car.post_turn_aligning);

    /* Closed-loop motor/chassis physics along Step 1 outgoing corridor:
     * Outgoing main line is at lat = 0. Car axle starts at lat = +0.5 cm,
     * heading -0.097 rad off (-5.55 deg toward negative lat), so the 24 cm
     * front sensor sits near lat ≈ -2.0 cm where the hollow resistor's upper
     * bar sits (x_seg in [0, 9] cm, lat_bar = -2.2 cm) followed by right wall
     * branch 0xf8 at [9, 11] cm, and main line at lat = 0 throughout. */
    float vl = 20.0f, vr = 20.0f;
    float seg_x = 0.0f, axle_lat = 0.5f;
    float err_h = r.car.odometry.heading_rad + 0.5f * k_pi; /* relative to outgoing axis (-pi/2) */
    const float dt = 0.005f;
    const float yaw_scale = MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE;
    bool unlocked = false;
    float unlock_speed = 0.0f;
    float peak_cruise = 0.0f;

    for (unsigned step = 0; step < 600U; ++step) {
        float pwml = r.car.command.enabled ? r.car.command.left : 0.0f;
        float pwmr = r.car.command.enabled ? r.car.command.right : 0.0f;
        for (int w = 0; w < 2; ++w) {
            float v = (w == 0) ? vl : vr;
            float pwm = (w == 0) ? pwml : pwmr;
            float other = (w == 0) ? pwmr : pwml;
            float ac = coast_decel_cm_s2(v);
            float dv;
            if (pwm <= 0.0f && other <= 0.0f) dv = -ac;
            else if (pwm <= 0.0f && other > 0.0f) dv = -1.35f * ac;
            else {
                float v_ref = fmaxf(20.0f, v);
                float tau = fmaxf(0.12f, v_ref / coast_decel_cm_s2(v_ref));
                dv = (pwm / SPEED_FEEDFORWARD - v) / tau;
                float cap = 320.0f * fmaxf(0.0f, 1.0f - v / VEHICLE_MAX_SPEED_CM_S);
                if (dv > cap) dv = cap;
            }
            v = fmaxf(0.0f, v + dv * dt);
            if (w == 0) vl = v;
            else vr = v;
        }
        float dl = vl * dt, dr = vr * dt;
        float ds = 0.5f * (dl + dr);
        float dtheta = (vl - vr) / WHEEL_TRACK_CM * yaw_scale * dt;
        err_h += dtheta;
        seg_x += ds * cosf(err_h);
        axle_lat += ds * sinf(err_h);

        float sensor_lat = axle_lat + GRAY_FORWARD_OFFSET_CM * sinf(err_h);
        uint8_t mask = line_bits_at(sensor_lat, 0.0f);
        if (seg_x < 7.0f) {
            /* Resistor upper bar at lat = -2.2 cm steals sensor readings initially. */
            uint8_t bar_bits = line_bits_at(sensor_lat, -2.2f);
            if (bar_bits) mask = bar_bits;
        } else if (POSE_NAV_ENABLED && seg_x < 9.5f) {
            /* Resistor end branch: 0xf8 while crossing. */
            mask |= 0xf8U;
        }
        /* Keep Step 1 well within straight cruise before braking zone. */
        if (seg_x >= 180.0f) break;

        rig_feed_motion(&r, mask, dl, dr, dtheta);
        CHECK(r.car.state != LINE_STOPPED);
        CHECK(r.car.route.bar_hold_state != ROUTE_BAR_HOLD_SIDE);
        float v_avg = 0.5f * (r.car.odometry.left_speed_cm_s + r.car.odometry.right_speed_cm_s);
        if (!unlocked && !r.car.post_turn_aligning) {
            unlocked = true;
            unlock_speed = v_avg;
            CHECK(fabsf(err_h) <= POST_TURN_ALIGNED_HEADING_RAD + 0.005f);
        }
        if (v_avg > peak_cruise) peak_cruise = v_avg;
    }
    CHECK(unlocked);
    CHECK(unlock_speed <= POST_TURN_UNALIGNED_SPEED_CM_S + 2.0f);
    CHECK(peak_cruise > 140.0f);
    CHECK(fabsf(axle_lat) < 2.0f);
    printf("PASS %s (invert=%d imu=%d pose=%d): unlock_v=%.1f peak_v=%.1f lat=%.2f\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED,
           (double)unlock_speed, (double)peak_cruise, (double)axle_lat);
}

static void test_case4_multi_turn_no_stale_samples(void)
{
    case_name = "case4_multi_turn_clear";
    static const RouteStep steps[3] = {
        {1U, 50.0f, CUSTOM_TURN, 120, -90.0f, false,  45.0f, 0.0f, 9.0f},
        {1U, 50.0f, CUSTOM_TURN, 160, -90.0f, false,  45.0f, 0.0f, 9.0f},
        {1U, 50.0f, STOP,         80,   0.0f, false, 105.0f, 0.0f, 0.0f},
    };
    SimRig r;
    rig_start(&r, steps, 3U);

    /* Turn 1: clean centered + aligned exit -> unlocks fast accel. */
    while (r.car.odometry.distance_cm < 18.0f ||
           r.car.startup_elapsed_s < STARTUP_RAMP_TIME_S) {
        rig_feed_straight(&r, 0x18U, 18.0f);
    }
    for (unsigned i = 0; i < 12U && r.car.route.state != ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0x1fU, 18.0f);
    }
    while (r.car.route.turn_approaching) rig_feed_straight(&r, 0x18U, 18.0f);
    float h1 = -0.5f * k_pi;
    float s1 = r.heading_rad;
    for (unsigned i = 1U; i <= 80U; ++i) {
        float dh = s1 + (h1 - s1) * (float)i / 80.0f - r.heading_rad;
        rig_feed_pivot(&r, 0x00U, dh);
    }
    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x18U, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(!r.car.post_turn_aligning && r.car.exit_accelerating);

    /* Advance past Step 1 gate and trigger Turn 2, exiting -0.10 rad off with 0x18. */
    float start_d1 = r.car.odometry.distance_cm;
    while (r.car.odometry.distance_cm - start_d1 < 20.0f) {
        rig_feed_straight(&r, 0x18U, 22.0f);
    }
    for (unsigned i = 0; i < 12U && r.car.route.state != ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0x1fU, 22.0f);
    }
    CHECK(r.car.route.state == ROUTE_EXECUTING);
    while (r.car.route.turn_approaching) rig_feed_straight(&r, 0x18U, 22.0f);
    float h2 = -k_pi - 0.10f; /* -180 deg - 5.7 deg error */
    float s2 = r.heading_rad;
    for (unsigned i = 1U; i <= 80U; ++i) {
        float dh = s2 + (h2 - s2) * (float)i / 80.0f - r.heading_rad;
        rig_feed_pivot(&r, 0x00U, dh);
    }
    for (unsigned i = 0; i < 60U && r.car.route.index == 1U; ++i) {
        rig_feed_straight(&r, 0x18U, 20.0f);
    }
    CHECK(r.car.route.index == 2U && r.car.route.state == ROUTE_FOLLOW);
    /* Must NOT inherit turn 1's samples or immediately accelerate! */
    CHECK(r.car.post_turn_aligning);
    CHECK(!r.car.exit_accelerating);
    printf("PASS %s (invert=%d imu=%d pose=%d)\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}

static void test_case5_wrapped_heading_hexagon(void)
{
    case_name = "case5_wrapped_heading_360";
    /* HEXAGON +360 deg row followed by a fast straight row: cumulative heading is
     * +2*pi + 0.01 rad while next segment heading is 0.0 (unwrapped by 2*pi). */
    static const RouteStep steps[2] = {
        {1U, 50.0f, HEXAGON, 120, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
        {3U, 50.0f, STOP,    160,   0.0f, false, 180.0f, 0.0f, 0.0f},
    };
    SimRig r;
    rig_start(&r, steps, 2U);

    while (r.car.odometry.distance_cm < 28.0f ||
           r.car.startup_elapsed_s < STARTUP_RAMP_TIME_S) {
        rig_feed_straight(&r, 0x18U, 25.0f);
    }
    for (unsigned i = 0; i < 12U && r.car.route.state != ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0xf8U, 25.0f);
    }
    CHECK(r.car.route.state == ROUTE_EXECUTING);
    CHECK(r.car.route.hexagon.state == HEXAGON_ENTERING);

    /* Drive through HEXAGON_ENTERING (HEXAGON_ARC_APPROACH_CM = 30 cm) into HEXAGON_FOLLOWING. */
    for (unsigned i = 0; i < 320U && r.car.route.hexagon.state == HEXAGON_ENTERING; ++i) {
        rig_feed_straight(&r, 0x00U, 25.0f);
    }
    CHECK(r.car.route.hexagon.state == HEXAGON_FOLLOWING);

    /* Traverse R=32.5 cm clockwise circle (+2*pi) ending at 2*pi + 0.01 rad. */
    const float total_arc = 2.0f * k_pi * HEXAGON_ARC_RADIUS_CM;
    const unsigned arc_steps = 400U;
    const float ds = total_arc / (float)arc_steps;
    const float target_h = 2.0f * k_pi + 0.01f;
    for (unsigned i = 1U; i <= arc_steps && r.car.route.state == ROUTE_EXECUTING; ++i) {
        float next_h = target_h * (float)i / (float)arc_steps;
        float dh = next_h - r.heading_rad;
        float diff = 0.5f * WHEEL_TRACK_CM * dh;
        rig_feed_motion(&r, 0x00U, ds + diff, ds - diff, dh);
    }
    for (unsigned i = 0; i < 40U && r.car.route.state == ROUTE_EXECUTING; ++i) {
        rig_feed_straight(&r, 0x18U, 20.0f);
    }
    CHECK(r.car.route.state == ROUTE_CLEARING);

    /* Exit on centered 0x18 with wrapped heading +2*pi + 0.01: must recognize
     * alignment via wrap_angle_rad and immediately fast-accelerate on index 1. */
    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x18U, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(!r.car.post_turn_aligning);
    CHECK(r.car.exit_accelerating);
    printf("PASS %s (invert=%d imu=%d pose=%d)\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}

/* Advance 7 left-90 turns matching Scheme 1 Row 19->20 (-7*pi/2 vs +pi/2 pose_seg_heading_rad)
 * and leave the car in ROUTE_FOLLOW on Row 7 (65 cm, +90 deg, jc=2) with prescribed exit error. */
static void drive_to_row19_eastbound(SimRig *r, float exit_err_rad, uint8_t exit_mask)
{
    static const RouteStep steps[9] = {
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 0: N->W (-pi/2) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 1: W->S (-pi) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 2: S->E (-3pi/2) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 3: E->N (-2pi) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 4: N->W (-5pi/2) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  45.0f,  0.0f, 9.0f}, /* 5: W->S (-3pi) */
        {1U, 50.0f, CUSTOM_TURN,  80, -90.0f, false,  35.0f, 40.0f, 9.0f}, /* 6 (Row 19): S->E (-7pi/2) */
        {2U, 50.0f, CUSTOM_TURN,  80,  90.0f, false,  65.0f,  0.0f, 9.0f}, /* 7 (Row 20): R23 Eastbound */
        {1U, 50.0f, STOP,         80,   0.0f, false,  65.0f,  0.0f, 0.0f},
    };
    rig_start(r, steps, 9U);

    for (size_t idx = 0U; idx < 7U; ++idx) {
        while (r->car.startup_elapsed_s < STARTUP_RAMP_TIME_S ||
               !route_target_ready(&r->car.route, r->car.odometry.distance_cm, true)) {
            rig_feed_straight(r, 0x18U, 22.0f);
        }
        for (unsigned i = 0; i < 16U && r->car.route.state != ROUTE_EXECUTING; ++i) {
            rig_feed_straight(r, 0x1fU, 22.0f);
        }
        CHECK(r->car.route.index == idx && r->car.route.state == ROUTE_EXECUTING);
        while (r->car.route.turn_approaching) {
            rig_feed_straight(r, 0x18U, 22.0f);
        }
        float base_h = -0.5f * k_pi * (float)(idx + 1U);
        float target_h = (idx == 6U) ? (base_h + exit_err_rad) : base_h;
        float start_h = r->heading_rad;
        for (unsigned i = 1U; i <= 60U; ++i) {
            float dh = start_h + (target_h - start_h) * (float)i / 60.0f - r->heading_rad;
            rig_feed_pivot(r, 0x00U, dh);
        }
        uint8_t cmask = (idx == 6U) ? exit_mask : 0x18U;
        for (unsigned i = 0; i < 20U && r->car.route.state == ROUTE_EXECUTING; ++i) {
            rig_feed_straight(r, cmask, 18.0f);
        }
        CHECK(r->car.route.state == ROUTE_CLEARING);
        for (unsigned i = 0; i < 60U && r->car.route.index == idx; ++i) {
            rig_feed_straight(r, cmask, 20.0f);
        }
        CHECK(r->car.route.index == idx + 1U);
    }
    CHECK(r->car.route.index == 7U && r->car.route.state == ROUTE_FOLLOW);
    if (POSE_NAV_ENABLED) {
        /* Exact 4*pi unwrapped sheet gap: pose_seg_heading_rad ≈ +pi/2, odom ≈ -7*pi/2. */
        CHECK(r->car.route.pose_seg_heading_rad - r->car.odometry.heading_rad > 11.5f);
    }
}

static void test_case6_r23_multi_turn_wrap_and_pid_steering(void)
{
    case_name = "case6_r23_wrap_and_pid";
    SimRig r;
    drive_to_row19_eastbound(&r, -0.10f, 0x0cU);
    CHECK(r.car.post_turn_aligning);
    CHECK(!r.car.exit_accelerating);

    /* 1) Even with -0.10 rad skew AND post_turn_aligning active, off-center 0x06U (pos=-4)
     * must preserve full Position PID steering (right > left by >= 8 cm/s) while keeping
     * outer target slow-capped <= POST_TURN_UNALIGNED_SPEED_CM_S. */
    for (unsigned i = 0; i < 12U; ++i) {
        rig_feed_straight(&r, 0x06U, 24.0f);
        CHECK(r.car.post_turn_aligning);
        CHECK(r.car.state == LINE_TRACKING);
        float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        CHECK(peak <= POST_TURN_UNALIGNED_SPEED_CM_S + 0.05f);
        if (i >= LINE_CONFIRM_SAMPLES) {
            CHECK(r.car.right_target_cm_s - r.car.left_target_cm_s >= 8.0f);
        }
    }

    /* 2) Cross hollow resistor (0x66) & branch (0xf8 -> CANDIDATE -> passing CLEARING) on
     * the -7*pi/2 wrapped sheet: wrapped passage/hold heading error must stay small
     * (never spin at +150 cm/s from +4*pi unwrap mismatch). */
    for (unsigned i = 0; i < 20U; ++i) {
        uint8_t m = (i < 6U) ? 0x66U : (i < 12U) ? 0xf8U : 0x18U;
        rig_feed_straight(&r, m, 24.0f);
        CHECK(r.car.state != LINE_STOPPED);
        CHECK(fabsf(r.car.left_target_cm_s - r.car.right_target_cm_s) < 20.0f);
    }
    printf("PASS %s (invert=%d imu=%d pose=%d)\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
}

static void test_case7_closed_loop_r23_outer_edge_grazing(void)
{
    case_name = "case7_closed_loop_r23";
    SimRig r;
    drive_to_row19_eastbound(&r, -0.09f, 0x18U);
    CHECK(r.car.post_turn_aligning);

    float vl = 20.0f, vr = 20.0f;
    float seg_x = 0.0f, axle_lat = 0.8f;
    float err_h = r.car.odometry.heading_rad + 3.5f * k_pi; /* relative to -7*pi/2 East axis */
    const float dt = 0.005f;
    const float yaw_scale = MPU6050_ENABLED ? 1.0f : ODOMETRY_HEADING_SCALE;
    bool unlocked = false;

    for (unsigned step = 0; step < 320U; ++step) {
        float pwml = r.car.command.enabled ? r.car.command.left : 0.0f;
        float pwmr = r.car.command.enabled ? r.car.command.right : 0.0f;
        for (int w = 0; w < 2; ++w) {
            float v = (w == 0) ? vl : vr;
            float pwm = (w == 0) ? pwml : pwmr;
            float ac = coast_decel_cm_s2(v);
            float dv = (pwm <= 0.0f) ? -ac
                : fminf(320.0f * fmaxf(0.0f, 1.0f - v / VEHICLE_MAX_SPEED_CM_S),
                        (pwm / SPEED_FEEDFORWARD - v) /
                            fmaxf(0.12f, fmaxf(20.0f, v) / coast_decel_cm_s2(fmaxf(20.0f, v))));
            v = fmaxf(0.0f, v + dv * dt);
            if (w == 0) vl = v;
            else vr = v;
        }
        float dl = vl * dt, dr = vr * dt;
        float ds = 0.5f * (dl + dr);
        float dtheta = (vl - vr) / WHEEL_TRACK_CM * yaw_scale * dt;
        err_h += dtheta;
        seg_x += ds * cosf(err_h);
        axle_lat += ds * sinf(err_h);

        float sensor_lat = axle_lat + GRAY_FORWARD_OFFSET_CM * sinf(err_h);
        uint8_t mask = line_bits_at(sensor_lat, 0.0f);
        if (seg_x >= 10.0f && seg_x < 16.0f) {
            /* Hollow resistor R23 outer rails at +-2.2 cm with center gap. */
            uint8_t top = line_bits_at(sensor_lat, -2.2f);
            uint8_t bot = line_bits_at(sensor_lat, 2.2f);
            if (top || bot) mask = (uint8_t)(top | bot);
        }
        if (seg_x >= 50.0f) break;

        rig_feed_motion(&r, mask, dl, dr, dtheta);
        CHECK(r.car.state != LINE_STOPPED);
        CHECK(fabsf(err_h) < 0.25f);
        if (!unlocked && !r.car.post_turn_aligning) {
            unlocked = true;
            float v_avg = 0.5f * (r.car.odometry.left_speed_cm_s + r.car.odometry.right_speed_cm_s);
            CHECK(v_avg <= POST_TURN_UNALIGNED_SPEED_CM_S + 2.0f);
        }
    }
    CHECK(unlocked);
    CHECK(fabsf(axle_lat) < 2.5f);
    printf("PASS %s (invert=%d imu=%d pose=%d): final_lat=%.2f err_h=%.3f\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED,
           (double)axle_lat, (double)err_h);
}

static void test_case8_heading_bias_blocks_accel_until_strict_align(void)
{
    case_name = "case8_strict_heading_blocks_accel";
    SimRig r;
    /* 0.08 rad (~4.6 deg) heading error (> POST_TURN_ALIGNED_HEADING_RAD = 0.05 rad):
     * even with sustained centered narrow line, acceleration MUST stay gated
     * until heading strictly enters <= POST_TURN_ALIGNED_HEADING_RAD. */
    drive_to_turn_clearing(&r, 0.08f, 0x0cU);
    for (unsigned i = 0; i < 60U && r.car.route.index == 0U; ++i) {
        rig_feed_straight(&r, 0x0cU, 20.0f);
    }
    CHECK(r.car.route.index == 1U && r.car.route.state == ROUTE_FOLLOW);
    CHECK(r.car.post_turn_aligning);

    for (unsigned i = 0; i < 60U; ++i) {
        rig_feed_straight(&r, 0x18U, 60.0f);
        CHECK(r.car.post_turn_aligning);
        CHECK(!r.car.exit_accelerating);
        float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        CHECK(peak <= POST_TURN_UNALIGNED_SPEED_CM_S + 0.05f);
    }

    /* Once heading strictly converges within <= POST_TURN_ALIGNED_HEADING_RAD,
     * post_turn_aligning unlocks and accelerates rapidly. */
    for (unsigned i = 0; i < 30U && r.car.post_turn_aligning; ++i) {
        float target_h = -0.5f * k_pi + 0.01f;
        float dh = (target_h - r.heading_rad) * 0.25f;
        rig_feed_motion(&r, 0x18U, 0.3f, 0.3f, dh);
    }
    CHECK(!r.car.post_turn_aligning);
    CHECK(r.car.exit_accelerating);

    for (unsigned i = 0; i < 30U; ++i) {
        rig_feed_straight(&r, 0x18U, 150.0f);
    }
    float peak = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
    CHECK(peak > POST_TURN_UNALIGNED_SPEED_CM_S + 40.0f);
    printf("PASS %s (invert=%d imu=%d pose=%d): peak=%.1f\n",
           case_name, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED,
           (double)peak);
}

int main(void)
{
    test_case1_centered_and_aligned_fast_accel();
    test_case2_off_center_slow_then_fast();
    test_case3a_resistor_bar_misaligned_trap();
    test_case3b_closed_loop_resistor_recovery();
    test_case4_multi_turn_no_stale_samples();
    test_case5_wrapped_heading_hexagon();
    test_case8_heading_bias_blocks_accel_until_strict_align();
    test_case6_r23_multi_turn_wrap_and_pid_steering();
    test_case7_closed_loop_r23_outer_edge_grazing();
    printf("PASS post_turn_align_accel: invert=%d imu=%d pose=%d checks=%u\n",
           GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED, checks);
    return 0;
}
