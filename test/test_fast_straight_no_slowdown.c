/* Regression suite for opt/speed racing straight optimization:
 * 1. Rows with junction_count >= 3 raise cruise_speed to 160 cm/s (and support up to 190 cm/s),
 *    and do NOT slow down when crossing mid-row components (hollow resistors, side-on
 *    transistors) or intermediate junctions/bars.
 * 2. Rows with junction_count < 3 keep their exact table speeds and original slowdown behavior.
 * 3. Turn speeds are untouched across all schemes.
 * 4. Closed-loop pre-turn braking (decel_engaged feedforward cut + anti-windup) brings
 *    high-speed straights (160 & 190 cm/s) cleanly down to <= turn_speed before every
 *    turning junction without overshooting or triggering ROUTE_FAILURE_ENTRY_SPEED. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROUTE_SCHEME_SELECT 1
#define route route_s1
#define route_count route_count_s1
#define route_scenario_pose pose_s1
#define route_scenario_start_pose start_pose_s1
#define route_scenario_dashed_row dashed_s1
#define route_scenario_close_corner close_s1
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 2
#define route route_s2
#define route_count route_count_s2
#define route_scenario_pose pose_s2
#define route_scenario_start_pose start_pose_s2
#define route_scenario_dashed_row dashed_s2
#define route_scenario_close_corner close_s2
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 3
#define route route_s3
#define route_count route_count_s3
#define route_scenario_pose pose_s3
#define route_scenario_start_pose start_pose_s3
#define route_scenario_dashed_row dashed_s3
#define route_scenario_close_corner close_s3
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 4
#define route route_s4
#define route_count route_count_s4
#define route_scenario_pose pose_s4
#define route_scenario_start_pose start_pose_s4
#define route_scenario_dashed_row dashed_s4
#define route_scenario_close_corner close_s4
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 8
#define route route_s8
#define route_count route_count_s8
#define route_scenario_pose pose_s8
#define route_scenario_start_pose start_pose_s8
#define route_scenario_dashed_row dashed_s8
#define route_scenario_close_corner close_s8
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 9
#define route route_s9
#define route_count route_count_s9
#define route_scenario_pose pose_s9
#define route_scenario_start_pose start_pose_s9
#define route_scenario_dashed_row dashed_s9
#define route_scenario_close_corner close_s9
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 10
#define route route_s10
#define route_count route_count_s10
#define route_scenario_pose pose_s10
#define route_scenario_start_pose start_pose_s10
#define route_scenario_dashed_row dashed_s10
#define route_scenario_close_corner close_s10
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef ROUTE_SCHEME_SELECT

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #x); \
    exit(1); \
} } while (0)

typedef struct {
    LineFollow car;
    GraySensor sensor;
    EncoderCounts counts;
    float accum_left_cm, accum_right_cm;
    float vl_cm_s, vr_cm_s;
    float y_cm, heading_rad;
    uint32_t now_ms;
} ClosedLoopRig;

static float coast_decel_cm_s2(float v)
{
    return 130.0f + 0.25f * fmaxf(0.0f, v);
}

static uint8_t mask_for_lateral_offset(float y_sensor_cm)
{
    /* Map lateral offset to the nearest 2-channel contiguous pair (pitch 1.1 cm)
     * so single-bit floor-seam filtering never creates artificial 0x00 blanks. */
    float line_in_sensor = -y_sensor_cm;
    int pair = (int)lroundf(line_in_sensor / GRAY_SENSOR_PITCH_CM + 3.0f);
    if (pair < 0) pair = 0;
    if (pair > 6) pair = 6;
    return (uint8_t)(3U << (unsigned)pair);
}

static void rig_init(ClosedLoopRig *r, const RouteStep *steps, size_t count, float init_y_cm)
{
    memset(r, 0, sizeof(*r));
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    line_follow_init(&r->car, cal, steps, count, NULL, NULL);
    CHECK(r->car.route.valid);
    gray_sensor_init(&r->sensor);
    r->counts = (EncoderCounts){30000U, 30000U};
    r->y_cm = init_y_cm;
    for (unsigned i = 0; i < 6; ++i) {
        r->now_ms += 5U;
        GrayObservation obs = gray_sensor_update(&r->sensor, raw_for_line(0x18U),
            line_follow_have_recent_position(&r->car, r->now_ms), r->car.reliable_position);
        line_follow_update_heading(&r->car, obs, r->counts, r->now_ms, 0.005f, i == 5U, true, 0.0f);
    }
    CHECK(r->car.start_result == LINE_START_ACCEPTED);
}

static void rig_step(ClosedLoopRig *r, int forced_mask)
{
    const float dt = 0.005f;
    const float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;

    /* Advance plant from previous cycle's motor command (realistic 1-frame actuation). */
    float pwml = r->car.command.enabled ? r->car.command.left : 0.0f;
    float pwmr = r->car.command.enabled ? r->car.command.right : 0.0f;
    for (int w = 0; w < 2; ++w) {
        float v = w == 0 ? r->vl_cm_s : r->vr_cm_s;
        float pwm = w == 0 ? pwml : pwmr;
        float other_pwm = w == 0 ? pwmr : pwml;
        float ac = coast_decel_cm_s2(v);
        float dv;
        if (pwm <= 0.0f && other_pwm <= 0.0f) {
            dv = -ac;
        } else if (pwm <= 0.0f && other_pwm > 0.0f) {
            dv = -1.35f * ac; /* TB6612 single-wheel short brake when STBY=1 */
        } else {
            float v_ref = fmaxf(20.0f, v);
            float tau = fmaxf(0.12f, v_ref / coast_decel_cm_s2(v_ref));
            float v_ss = pwm / SPEED_FEEDFORWARD;
            dv = (v_ss - v) / tau;
            float drive_cap = 320.0f * fmaxf(0.0f, 1.0f - v / VEHICLE_MAX_SPEED_CM_S);
            if (dv > drive_cap) dv = drive_cap;
        }
        v = fmaxf(0.0f, v + dv * dt);
        if (w == 0) r->vl_cm_s = v;
        else r->vr_cm_s = v;
    }

    float dl = r->vl_cm_s * dt;
    float dr = r->vr_cm_s * dt;
    r->accum_left_cm += dl;
    r->accum_right_cm += dr;
    int cl = (int)lroundf(r->accum_left_cm / cm_per_count);
    int cr = (int)lroundf(r->accum_right_cm / cm_per_count);
    r->counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
    r->counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);

    float v_avg = 0.5f * (r->vl_cm_s + r->vr_cm_s);
    float dtheta = ((r->vl_cm_s - r->vr_cm_s) / WHEEL_TRACK_CM) * dt;
    r->heading_rad += dtheta;
    r->y_cm += v_avg * sinf(r->heading_rad) * dt;

    float y_sensor = r->y_cm + GRAY_FORWARD_OFFSET_CM * sinf(r->heading_rad);
    uint8_t mask = forced_mask >= 0 ? (uint8_t)forced_mask : mask_for_lateral_offset(y_sensor);

    r->now_ms += 5U;
    GrayObservation obs = gray_sensor_update(&r->sensor, raw_for_line(mask),
        line_follow_have_recent_position(&r->car, r->now_ms), r->car.reliable_position);
    float imu_h = r->heading_rad / ODOMETRY_HEADING_SCALE;
#if MPU6050_ENABLED
    line_follow_update_heading(&r->car, obs, r->counts, r->now_ms, dt, false, true, r->heading_rad);
    (void)imu_h;
#else
    line_follow_update_heading(&r->car, obs, r->counts, r->now_ms, dt, false, false, 0.0f);
    (void)imu_h;
#endif
}

static void test_route_table_contracts(void)
{
    RoutePlanner p;
    route_init(&p, route_s1, route_count_s1, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s2, route_count_s2, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s3, route_count_s3, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s4, route_count_s4, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s8, route_count_s8, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s9, route_count_s9, NULL, NULL); CHECK(p.valid);
    route_init(&p, route_s10, route_count_s10, NULL, NULL); CHECK(p.valid);

    for (size_t i = 0; i < route_count_s1; ++i) {
        if (route_s1[i].junction_count >= 3U) CHECK(route_s1[i].cruise_speed == 160);
        else CHECK(route_s1[i].cruise_speed == 80);
        CHECK(route_s1[i].turn_speed == (i == 13U ? 28.0f : 50.0f));
    }
    for (size_t i = 0; i < route_count_s4; ++i) {
        if (route_s4[i].junction_count >= 3U) CHECK(route_s4[i].cruise_speed == 160);
        else CHECK(route_s4[i].cruise_speed == 80);
        CHECK(route_s4[i].turn_speed == ((i == 7U || i == 12U) ? 28.0f : 50.0f));
    }
    for (size_t i = 0; i < route_count_s8; ++i) {
        if (route_s8[i].junction_count >= 3U) CHECK(route_s8[i].cruise_speed == 160);
        else CHECK(route_s8[i].cruise_speed == ((i == 2U || i == 5U) ? 120 : 80));
        CHECK(route_s8[i].turn_speed == 28.0f);
    }
    for (size_t i = 0; i < route_count_s9; ++i) {
        if (route_s9[i].junction_count >= 3U) CHECK(route_s9[i].cruise_speed == 160);
        else CHECK(route_s9[i].cruise_speed == 80);
        CHECK(route_s9[i].turn_speed == (i == 0U ? 28.0f : 50.0f));
        CHECK(route_s9[i].cruise_speed == route_s4[i + 12U].cruise_speed);
    }
}

static int pattern_mask_for_progress(float d)
{
    /* Place three distinct mid-row interferences well before the braking zone:
     * 1) d in [95, 102]: hollow resistor (0x3c -> 0x66 -> 0x00 -> 0x66 -> 0x3c)
     * 2) d in [135, 142]: side-on transistor (0x1f -> 0x0f -> 0x07)
     * 3) d in [175, 179]: full transverse bar / cross junction (0xff) */
    if (d >= 95.0f && d < 97.5f) return 0x3c;
    if (d >= 97.5f && d < 99.0f) return 0x66;
    if (d >= 99.0f && d < 100.2f) return 0x00;
    if (d >= 100.2f && d < 102.5f) return 0x3c;

    if (d >= 135.0f && d < 138.0f) return 0x1f;
    if (d >= 138.0f && d < 140.5f) return 0x0f;
    if (d >= 140.5f && d < 142.0f) return 0x07;

    if (d >= 175.0f && d < 179.0f) return 0xff;
    return -1;
}

static void test_fast_straight_zero_slowdown(void)
{
    const int cruises[2] = {160, 190};
    for (unsigned ci = 0; ci < 2U; ++ci) {
        int cruise = cruises[ci];
        RouteStep steps[2] = {
            {5U, 28.0f, CUSTOM_TURN, cruise, -90.0f, false, 360.0f, 0.0f, 9.0f},
            {1U, 28.0f, STOP,        80,       0.0f, false, 105.0f, 0.0f, 0.0f},
        };
        ClosedLoopRig r;
        rig_init(&r, steps, 2U, 0.0f);

        float v_before_interferences = 0.0f;
        float min_target_during = 999.0f;
        float min_meas_during = 999.0f;

        for (unsigned step = 0; step < 3000U; ++step) {
            float d = r.car.odometry.distance_cm;
            if (d >= 195.0f) break;
            int forced = pattern_mask_for_progress(d);
            rig_step(&r, forced);
            CHECK(r.car.state != LINE_STOPPED && r.car.route.failure == ROUTE_FAILURE_NONE);

            float peak_target = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
            float meas_avg = 0.5f * (r.car.odometry.left_speed_cm_s + r.car.odometry.right_speed_cm_s);

            if (d >= 90.0f && d < 94.5f) {
                v_before_interferences = fmaxf(v_before_interferences, meas_avg);
            }
            if (d >= 95.0f && d <= 192.0f) {
                /* Must NEVER drop to COMPONENT_RECOVERY_SPEED (60), turn_speed (28),
                 * AMBIGUOUS_SPEED (80), or post_turn_slow (20)! */
                if (peak_target < min_target_during) min_target_during = peak_target;
                if (meas_avg < min_meas_during) min_meas_during = meas_avg;
                CHECK(fabsf(r.heading_rad) < 0.03f);
            }
        }
        CHECK(v_before_interferences > 130.0f);
        /* Targets never dip to 80/60/28/20; measured speed never dips across all 3 features! */
        CHECK(min_target_during > 135.0f);
        CHECK(min_meas_during >= v_before_interferences - 1.5f);
        CHECK(r.car.route.junctions_seen >= 3U);
    }
}

static void test_under_three_junctions_preserved(void)
{
    /* Exact <3 junction row (junction_count = 2): encountering an intermediate
     * branch/component MUST still apply COMPONENT_RECOVERY_SPEED_CM_S (60) and
     * bar_hold MUST still cap wheel targets to step.turn_speed (28). */
    RouteStep steps[2] = {
        {2U, 28.0f, CUSTOM_TURN, 120, -90.0f, false, 185.0f, 0.0f, 9.0f},
        {1U, 28.0f, STOP,         80,   0.0f, false, 105.0f, 0.0f, 0.0f},
    };
    ClosedLoopRig r;
    rig_init(&r, steps, 2U, 0.0f);

    bool saw_recovery_cap = false;
    bool saw_bar_turn_cap = false;
    for (unsigned step = 0; step < 2000U; ++step) {
        float d = r.car.odometry.distance_cm;
        if (d >= 115.0f) break;
        int forced = -1;
        if (d >= 60.0f && d < 63.0f) forced = 0x31; /* separated component branch */
        if (d >= 85.0f && d < 88.5f) forced = 0xff; /* transverse bar before gate */
        rig_step(&r, forced);
        CHECK(r.car.state != LINE_STOPPED);
        float peak_target = fmaxf(r.car.left_target_cm_s, r.car.right_target_cm_s);
        if (d > 60.5f && d < 65.0f &&
            (r.car.route.state == ROUTE_CANDIDATE ||
             (r.car.route.state == ROUTE_CLEARING && r.car.route.passing_junction))) {
            CHECK(peak_target <= COMPONENT_RECOVERY_SPEED_CM_S + 0.05f);
            saw_recovery_cap = true;
        }
        if (d > 86.0f && route_bar_hold_active(&r.car.route, d)) {
            CHECK(peak_target <= steps[0].turn_speed + 0.05f);
            saw_bar_turn_cap = true;
        }
    }
    CHECK(saw_recovery_cap);
#if POSE_NAV_ENABLED
    CHECK(saw_bar_turn_cap);
#else
    (void)saw_bar_turn_cap;
#endif
}

static void verify_braking_row(uint16_t count, float turn_speed, int cruise_speed,
                               float seg_len, float approach_cm, bool start_at_index1)
{
    RouteStep steps[3] = {
        {1U,    50.0f,      STRAIGHT,    80,           0.0f, false, 50.0f,   0.0f, 0.0f},
        {count, turn_speed, CUSTOM_TURN, cruise_speed, 90.0f, false, seg_len, 0.0f, approach_cm},
        {1U,    turn_speed, STOP,        80,           0.0f, false, 105.0f,  0.0f, 0.0f},
    };
    RouteStep direct[2] = { steps[1], steps[2] };
    ClosedLoopRig r;
    if (start_at_index1) {
        rig_init(&r, steps, 3U, -0.8f);
        /* Transition onto index 1 as after completing a previous turn at 20 cm/s. */
        r.car.route.index = 1U;
        r.car.route.origin_cm = r.car.route.final_segment_origin_cm = r.car.odometry.distance_cm;
        r.car.route.final_segment_active = true;
        r.car.route.waypoint_x_cm[0] = 0.0f;
        r.car.route.waypoint_y_cm[0] = 110.0f;
        r.car.route.waypoint_x_cm[1] = 0.0f;
        r.car.route.waypoint_y_cm[1] = 110.0f - seg_len;
        r.vl_cm_s = r.vr_cm_s = 20.0f;
    } else {
        rig_init(&r, direct, 2U, -0.8f);
    }

    size_t target_idx = start_at_index1 ? 1U : 0U;
    float origin = r.car.route.origin_cm;
    float gate_d = origin + seg_len - ROUTE_GATE_LOOKAHEAD_CM;
    /* Row 3 Q6 early transverse bar arrives ~4.7 cm before gate_d when approach_cm == 19. */
    float corner_d = (approach_cm >= 18.5f && seg_len > 150.0f) ? (gate_d - 4.7f) : (gate_d + 1.5f);

    float peak_speed = 0.0f;
    float brake_start_d = -1.0f;
    bool reached_executing = false;

    for (unsigned step = 0; step < 5000U; ++step) {
        float d = r.car.odometry.distance_cm;
        int forced = -1;
        /* Inject a mid-row resistor at 40% of segment on long rows, then target corner at corner_d. */
        if (seg_len >= 180.0f && d - origin >= 55.0f && d - origin < 59.0f) forced = 0x3c;
        if (d >= corner_d) forced = (approach_cm >= 18.5f) ? 0xff : 0x1f;

        rig_step(&r, forced);
        CHECK(r.car.state != LINE_STOPPED);
        CHECK(r.car.route.failure == ROUTE_FAILURE_NONE);

        float meas_fast = fmaxf(r.car.odometry.left_speed_cm_s, r.car.odometry.right_speed_cm_s);
        if (meas_fast > peak_speed) peak_speed = meas_fast;

        if (r.car.route.index == target_idx && r.car.route.state == ROUTE_BRAKING) {
            if (brake_start_d < 0.0f) brake_start_d = d;
        }
        if (r.car.route.index == target_idx && r.car.route.state == ROUTE_EXECUTING) {
            reached_executing = true;
            CHECK(meas_fast <= turn_speed + 0.5f);
            if (brake_start_d >= 0.0f) {
                /* Even if 1-2 frames of ROUTE_BRAKING occurred, coast distance must be tiny (< 2.5 cm). */
                CHECK(d - brake_start_d < 2.5f);
            }
            CHECK(fabsf(r.y_cm) < 1.0f);
            break;
        }
    }
    CHECK(reached_executing);
    if (seg_len > ROUTE_LONG_SEGMENT_CM) CHECK(peak_speed > 95.0f);
}

static void test_pre_turn_braking_all_geometries(void)
{
    const int cruises[2] = {160, 190};
    for (unsigned ci = 0; ci < 2U; ++ci) {
        int c = cruises[ci];
        verify_braking_row(3U, 50.0f, c, 185.0f, 19.0f, true);  /* Row 3 (Q6 early bar) */
        verify_braking_row(5U, 50.0f, c, 265.0f,  9.0f, true);  /* Row 7 Scheme 1 */
        verify_braking_row(5U, 28.0f, c, 265.0f,  9.0f, true);  /* Row 7 Scheme 4/8 */
        verify_braking_row(5U, 28.0f, c, 215.0f,  9.0f, true);  /* Row 13 Scheme 1/4/8 */
        verify_braking_row(5U, 28.0f, c, 215.0f,  9.0f, false); /* Row 13 Scheme 9 (index 0) */
        verify_braking_row(3U, 50.0f, c,  95.0f,  6.0f, true);  /* Row 14 short 95 cm */
        verify_braking_row(6U, 50.0f, c, 245.0f, 14.0f, true);  /* Row 18 Q22 */
        verify_braking_row(4U, 50.0f, c, 135.0f,  9.0f, true);  /* Row 24 135 cm */
    }
}

int main(void)
{
    test_route_table_contracts();
    test_fast_straight_zero_slowdown();
    test_under_three_junctions_preserved();
    test_pre_turn_braking_all_geometries();
    printf("PASS fast_straight_no_slowdown: polarity=%d imu=%d pose=%d checks=%u\n",
           GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED, checks);
    return 0;
}
