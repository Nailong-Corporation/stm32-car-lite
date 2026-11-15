#include "gray_sensor.h"
#include "line_follow.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

#define NEAR_VAL(a, b, tol)                                                    \
    do {                                                                       \
        float _va = (a), _vb = (b), _vt = (tol);                               \
        if (!isfinite(_va) || fabsf(_va - _vb) > _vt) {                        \
            fprintf(stderr, "FAIL %s:%d: %s=%.6f vs %.6f (tol=%.6f)\n",       \
                    __FILE__, __LINE__, #a, (double)_va, (double)_vb,          \
                    (double)_vt);                                              \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

static const float PI_F = 3.14159265358979323846f;

/* Pull in actual Scheme 1, 2, 5, 6, 10 tables from src/route_table.c. */
#undef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 1
#define route route_s1
#define route_count route_count_s1
#define route_scenario_pose route_scenario_pose_s1
#define route_scenario_start_pose route_scenario_start_pose_s1
#define route_scenario_dashed_row route_scenario_dashed_row_s1
#define route_scenario_close_corner route_scenario_close_corner_s1
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef TURN_RIGHT_ANGLE_STRAIGHT_CM
#undef TURN_TRANSISTOR_STRAIGHT_CM
#undef TURN_Q4_STRAIGHT_CM

#undef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 2
#define route route_s2
#define route_count route_count_s2
#define route_scenario_pose route_scenario_pose_s2
#define route_scenario_start_pose route_scenario_start_pose_s2
#define route_scenario_dashed_row route_scenario_dashed_row_s2
#define route_scenario_close_corner route_scenario_close_corner_s2
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef TURN_RIGHT_ANGLE_STRAIGHT_CM
#undef TURN_TRANSISTOR_STRAIGHT_CM
#undef TURN_Q4_STRAIGHT_CM

#undef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 5
#define route route_s5
#define route_count route_count_s5
#define route_scenario_pose route_scenario_pose_s5
#define route_scenario_start_pose route_scenario_start_pose_s5
#define route_scenario_dashed_row route_scenario_dashed_row_s5
#define route_scenario_close_corner route_scenario_close_corner_s5
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef TURN_RIGHT_ANGLE_STRAIGHT_CM
#undef TURN_TRANSISTOR_STRAIGHT_CM
#undef TURN_Q4_STRAIGHT_CM

#undef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 6
#define route route_s6
#define route_count route_count_s6
#define route_scenario_pose route_scenario_pose_s6
#define route_scenario_start_pose route_scenario_start_pose_s6
#define route_scenario_dashed_row route_scenario_dashed_row_s6
#define route_scenario_close_corner route_scenario_close_corner_s6
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef TURN_RIGHT_ANGLE_STRAIGHT_CM
#undef TURN_TRANSISTOR_STRAIGHT_CM
#undef TURN_Q4_STRAIGHT_CM

#undef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 10
#define route route_s10
#define route_count route_count_s10
#define route_scenario_pose route_scenario_pose_s10
#define route_scenario_start_pose route_scenario_start_pose_s10
#define route_scenario_dashed_row route_scenario_dashed_row_s10
#define route_scenario_close_corner route_scenario_close_corner_s10
#include "../src/route_table.c"
#undef route
#undef route_count
#undef route_scenario_pose
#undef route_scenario_start_pose
#undef route_scenario_dashed_row
#undef route_scenario_close_corner
#undef TURN_RIGHT_ANGLE_STRAIGHT_CM
#undef TURN_TRANSISTOR_STRAIGHT_CM
#undef TURN_Q4_STRAIGHT_CM

static int g_active_scheme = 10;

const RouteStartPose *route_scenario_start_pose(void)
{
    switch (g_active_scheme) {
    case 1: return route_scenario_start_pose_s1();
    case 2: return route_scenario_start_pose_s2();
    case 5: return route_scenario_start_pose_s5();
    case 6: return route_scenario_start_pose_s6();
    default: return route_scenario_start_pose_s10();
    }
}

bool route_scenario_dashed_row(const RouteStep *step)
{
    switch (g_active_scheme) {
    case 1: return route_scenario_dashed_row_s1(step);
    case 2: return route_scenario_dashed_row_s2(step);
    case 5: return route_scenario_dashed_row_s5(step);
    case 6: return route_scenario_dashed_row_s6(step);
    default: return route_scenario_dashed_row_s10(step);
    }
}

bool route_scenario_close_corner(const RouteStep *step)
{
    switch (g_active_scheme) {
    case 1: return route_scenario_close_corner_s1(step);
    case 2: return route_scenario_close_corner_s2(step);
    case 5: return route_scenario_close_corner_s5(step);
    case 6: return route_scenario_close_corner_s6(step);
    default: return route_scenario_close_corner_s10(step);
    }
}

static uint8_t to_raw_mask(uint8_t line_mask)
{
    return GRAY_INVERT_ENABLED ? (uint8_t)~line_mask : line_mask;
}

static float wrap_angle(float rad)
{
    while (rad > PI_F) rad -= 2.0f * PI_F;
    while (rad < -PI_F) rad += 2.0f * PI_F;
    return rad;
}

static OdometryCalibration make_calibration(void)
{
    return (OdometryCalibration){
        .left_diameter_cm = LEFT_WHEEL_DIAMETER_CM,
        .right_diameter_cm = RIGHT_WHEEL_DIAMETER_CM,
        .left_counts_per_rev = LEFT_COUNTS_PER_WHEEL_REV,
        .right_counts_per_rev = RIGHT_COUNTS_PER_WHEEL_REV,
        .track_cm = WHEEL_TRACK_CM,
        .left_sign = ENCODER_LEFT_SIGN,
        .right_sign = ENCODER_RIGHT_SIGN,
        .confirmed = true
    };
}

typedef struct {
    LineFollow follow;
    GraySensor sensor;
    EncoderCounts counts;
    uint32_t now_ms;
    float dt_s;
    float left_speed_cm_s;
    float right_speed_cm_s;
    float left_rem_cm;
    float right_rem_cm;
    float cm_per_tick;
    float body_heading_rad;
    float axle_x_cm;
    float axle_y_cm;
    bool use_imu;
} SchemeRig;

static void scheme_rig_start(SchemeRig *rig, int scheme, const RouteStep *steps,
                             size_t count, size_t start_index,
                             float start_world_x, float start_world_y,
                             float start_world_h, bool use_imu)
{
    memset(rig, 0, sizeof(*rig));
    g_active_scheme = scheme;
    rig->use_imu = use_imu;
    rig->dt_s = (float)CONTROL_PERIOD_MS / 1000.0f;
    rig->cm_per_tick = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                       ODOMETRY_DISTANCE_SCALE;
    gray_sensor_init(&rig->sensor);
    line_follow_init(&rig->follow, make_calibration(), steps, count, NULL, NULL);

    float rel_h = wrap_angle(start_world_h - rig->follow.route.start_heading_rad);
    rig->body_heading_rad = rig->follow.route.start_heading_rad + rel_h;
    rig->axle_x_cm = start_world_x;
    rig->axle_y_cm = start_world_y;

    for (unsigned i = 0U; i < LINE_CONFIRM_SAMPLES; ++i) {
        rig->now_ms += CONTROL_PERIOD_MS;
        GrayObservation o = gray_sensor_update(&rig->sensor, to_raw_mask(0x18U), false, 0.0f);
        line_follow_update_heading_sample(&rig->follow, o, rig->counts, rig->now_ms,
                                          rig->dt_s, false,
                                          use_imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,
                                          rel_h);
    }
    rig->now_ms += CONTROL_PERIOD_MS;
    GrayObservation o = gray_sensor_update(&rig->sensor, to_raw_mask(0x18U), false, 0.0f);
    line_follow_update_heading_sample(&rig->follow, o, rig->counts, rig->now_ms,
                                      rig->dt_s, true,
                                      use_imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,
                                      rel_h);
    CHECK(rig->follow.start_result == LINE_START_ACCEPTED);

    /* Position vehicle on requested slice entry while keeping full table waypoints intact. */
    float dx = start_world_x - rig->follow.route.start_x_cm;
    float dy = start_world_y - rig->follow.route.start_y_cm;
    float ch = cosf(rig->follow.route.start_heading_rad);
    float sh = sinf(rig->follow.route.start_heading_rad);
    rig->follow.imu_heading_offset_rad = 0.0f;
    rig->follow.odometry.x_cm = dx * ch + dy * sh;
    rig->follow.odometry.y_cm = -dx * sh + dy * ch;
    rig->follow.odometry.heading_rad = rel_h;
    rig->follow.odometry.sensor_x_cm = rig->follow.odometry.x_cm +
                                       GRAY_FORWARD_OFFSET_CM * cosf(rel_h);
    rig->follow.odometry.sensor_y_cm = rig->follow.odometry.y_cm +
                                       GRAY_FORWARD_OFFSET_CM * sinf(rel_h);
    rig->follow.route.index = start_index;
    rig->follow.route.entry_heading = rel_h;
    rig->follow.route.action_start_heading = rel_h;
    rig->follow.route.origin_cm = rig->follow.odometry.distance_cm;
    rig->follow.route.final_segment_origin_cm = rig->follow.odometry.distance_cm;
    rig->follow.route.segment_ms = rig->now_ms;
}

static void scheme_rig_step(SchemeRig *rig, uint8_t line_mask)
{
    const float tau = 0.025f;
    float alpha = rig->dt_s / (tau + rig->dt_s);
    rig->left_speed_cm_s += alpha * (rig->follow.left_target_cm_s - rig->left_speed_cm_s);
    rig->right_speed_cm_s += alpha * (rig->follow.right_target_cm_s - rig->right_speed_cm_s);

    rig->left_rem_cm += rig->left_speed_cm_s * rig->dt_s;
    rig->right_rem_cm += rig->right_speed_cm_s * rig->dt_s;

    int32_t dl_ticks = (int32_t)llroundf(rig->left_rem_cm / rig->cm_per_tick);
    int32_t dr_ticks = (int32_t)llroundf(rig->right_rem_cm / rig->cm_per_tick);
    float dl_cm = (float)dl_ticks * rig->cm_per_tick;
    float dr_cm = (float)dr_ticks * rig->cm_per_tick;
    rig->left_rem_cm -= dl_cm;
    rig->right_rem_cm -= dr_cm;

    rig->counts.left = (uint16_t)((int32_t)rig->counts.left + ENCODER_LEFT_SIGN * dl_ticks);
    rig->counts.right = (uint16_t)((int32_t)rig->counts.right + ENCODER_RIGHT_SIGN * dr_ticks);

    bool imu_active = MPU6050_ENABLED && rig->use_imu;
    float yaw_gain = imu_active ? 1.0f : ODOMETRY_HEADING_SCALE;
    float dtheta = (dl_cm - dr_cm) / WHEEL_TRACK_CM * yaw_gain;
    float ds = 0.5f * (dl_cm + dr_cm);
    float mid_h = rig->body_heading_rad + 0.5f * dtheta;
    rig->axle_x_cm += ds * cosf(mid_h);
    rig->axle_y_cm += ds * sinf(mid_h);
    rig->body_heading_rad += dtheta;

    rig->now_ms += CONTROL_PERIOD_MS;
    GrayObservation obs = gray_sensor_update(&rig->sensor, to_raw_mask(line_mask),
                                             rig->follow.have_reliable,
                                             rig->follow.reliable_position);
    line_follow_update_heading_sample(
        &rig->follow, obs, rig->counts, rig->now_ms, rig->dt_s, false,
        imu_active ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,
        rig->body_heading_rad - rig->follow.route.start_heading_rad);
}

static uint8_t tape_sensor_mask(float axle_x, float axle_y, float body_h,
                                float ax, float ay, float bx, float by)
{
    uint8_t mask = 0U;
    float fx = cosf(body_h), fy = sinf(body_h);
    float rx = -sinf(body_h), ry = cosf(body_h);
    float seg_dx = bx - ax, seg_dy = by - ay;
    float seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy;
    for (unsigned ch = 0U; ch < 8U; ++ch) {
        float lat = (-3.5f + (float)ch) * GRAY_SENSOR_PITCH_CM;
        float cx = axle_x + GRAY_FORWARD_OFFSET_CM * fx + lat * rx;
        float cy = axle_y + GRAY_FORWARD_OFFSET_CM * fy + lat * ry;
        float t = seg_len2 > 1e-6f
            ? fmaxf(0.0f, fminf(1.0f, ((cx - ax) * seg_dx + (cy - ay) * seg_dy) / seg_len2))
            : 0.0f;
        float px = ax + t * seg_dx, py = ay + t * seg_dy;
        if (hypotf(cx - px, cy - py) <= 1.15f)
            mask |= (uint8_t)(1U << ch);
    }
    return mask;
}

static void verify_table_invariants(void)
{
    /* Scheme 10 */
    g_active_scheme = 10;
    CHECK(route_count_s10 == 2U);
    NEAR_VAL(route_scenario_start_pose()->x_cm, 345.0f, 1e-4f);
    NEAR_VAL(route_scenario_start_pose()->y_cm, 110.0f, 1e-4f);
    NEAR_VAL(route_scenario_start_pose()->heading_rad, PI_F * 0.5f, 1e-4f);
    CHECK(route_s10[0].action == HEXAGON && route_s10[0].junction_count == 1U);
    NEAR_VAL(route_s10[0].turn_speed, 28.0f, 1e-4f);
    NEAR_VAL(route_s10[0].angle_deg, 360.0f, 1e-4f);
    NEAR_VAL(route_s10[0].segment_length_cm, 50.0f, 1e-4f);
    NEAR_VAL(route_s10[0].turn_approach_cm, HEXAGON_ARC_APPROACH_CM, 1e-4f);
    CHECK(!route_s10[0].corner_arc_enabled);

    RoutePlanner p;
    route_init(&p, route_s10, route_count_s10, NULL, NULL);
    CHECK(p.valid);
    route_start(&p, 0.0f, 0U);
    NEAR_VAL(p.waypoint_x_cm[0], 345.0f, 1e-2f);
    NEAR_VAL(p.waypoint_y_cm[0], 165.0f, 1e-2f);
    NEAR_VAL(p.waypoint_x_cm[1], 345.0f, 1e-2f);
    NEAR_VAL(p.waypoint_y_cm[1], 220.0f, 1e-2f);

    /* Schemes 1 & 5 */
    const RouteStep *cw_tables[2] = {route_s1, route_s5};
    const size_t cw_counts[2] = {route_count_s1, route_count_s5};
    const int cw_schemes[2] = {1, 5};
    const float cw_speeds[2] = {50.0f, 64.0f};
    for (unsigned i = 0U; i < 2U; ++i) {
        g_active_scheme = cw_schemes[i];
        NEAR_VAL(route_scenario_start_pose()->x_cm, 0.0f, 1e-4f);
        NEAR_VAL(route_scenario_start_pose()->y_cm, 110.0f, 1e-4f);
        NEAR_VAL(route_scenario_start_pose()->heading_rad, -PI_F * 0.5f, 1e-4f);
        CHECK(cw_tables[i][9].action == CUSTOM_TURN && cw_tables[i][9].segment_length_cm == 25.0f);
        CHECK(cw_tables[i][9].short_link_cm == 30.0f && cw_tables[i][9].angle_deg == -90.0f);
        CHECK(cw_tables[i][10].action == HEXAGON && cw_tables[i][10].angle_deg == 360.0f);
        NEAR_VAL(cw_tables[i][10].turn_speed, cw_speeds[i], 1e-4f);
        NEAR_VAL(cw_tables[i][10].segment_length_cm, 50.0f, 1e-4f);
        NEAR_VAL(cw_tables[i][10].turn_approach_cm, HEXAGON_ARC_APPROACH_CM, 1e-4f);
        CHECK(cw_tables[i][11].action == CUSTOM_TURN && cw_tables[i][11].angle_deg == -90.0f);
        CHECK(cw_tables[i][11].segment_length_cm == (cw_schemes[i] == 1 ? 40.0f : 50.0f));

        route_init(&p, cw_tables[i], cw_counts[i], NULL, NULL);
        CHECK(p.valid);
        route_start(&p, 0.0f, 0U);
        float expected_wx = (cw_schemes[i] == 1) ? 330.0f : 345.0f;
        NEAR_VAL(p.waypoint_x_cm[9], expected_wx, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[9], 110.0f, 0.5f);
        NEAR_VAL(p.waypoint_x_cm[10], expected_wx, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[10], 165.0f, 0.5f);
        NEAR_VAL(p.waypoint_x_cm[11], expected_wx, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[11], (cw_schemes[i] == 1) ? 210.0f : 220.0f, 0.5f);
    }

    /* Schemes 2 & 6 */
    const RouteStep *ccw_tables[2] = {route_s2, route_s6};
    const size_t ccw_counts[2] = {route_count_s2, route_count_s6};
    const int ccw_schemes[2] = {2, 6};
    for (unsigned i = 0U; i < 2U; ++i) {
        g_active_scheme = ccw_schemes[i];
        NEAR_VAL(route_scenario_start_pose()->x_cm, 0.0f, 1e-4f);
        NEAR_VAL(route_scenario_start_pose()->y_cm, 110.0f, 1e-4f);
        NEAR_VAL(route_scenario_start_pose()->heading_rad, -PI_F * 0.5f, 1e-4f);
        CHECK(ccw_tables[i][17].action == CUSTOM_TURN && ccw_tables[i][17].segment_length_cm == 25.0f);
        CHECK(ccw_tables[i][17].short_link_cm == 30.0f && ccw_tables[i][17].angle_deg == 90.0f);
        CHECK(ccw_tables[i][18].action == HEXAGON && ccw_tables[i][18].angle_deg == -360.0f);
        NEAR_VAL(ccw_tables[i][18].turn_speed, 28.0f, 1e-4f);
        NEAR_VAL(ccw_tables[i][18].segment_length_cm, 50.0f, 1e-4f);
        NEAR_VAL(ccw_tables[i][18].turn_approach_cm, HEXAGON_ARC_APPROACH_CM, 1e-4f);
        CHECK(ccw_tables[i][19].action == CUSTOM_TURN && ccw_tables[i][19].angle_deg == 90.0f);
        CHECK(ccw_tables[i][19].segment_length_cm == 50.0f);

        route_init(&p, ccw_tables[i], ccw_counts[i], NULL, NULL);
        CHECK(p.valid);
        route_start(&p, 0.0f, 0U);
        NEAR_VAL(p.waypoint_x_cm[17], 345.0f, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[17], 220.0f, 0.5f);
        NEAR_VAL(p.waypoint_x_cm[18], 345.0f, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[18], 165.0f, 0.5f);
        NEAR_VAL(p.waypoint_x_cm[19], 345.0f, 0.5f);
        NEAR_VAL(p.waypoint_y_cm[19], 110.0f, 0.5f);
    }
}

static void run_scheme10_sim(bool use_imu)
{
    SchemeRig rig;
    scheme_rig_start(&rig, 10, route_s10, route_count_s10, 0U, 345.0f, 110.0f, PI_F * 0.5f, use_imu);
    bool saw_following = false;
    float max_r_err = 0.0f;

    for (unsigned step = 0U; step < 6000U && rig.follow.state != LINE_STOPPED; ++step) {
        uint8_t mask = 0x00U;
        if (rig.follow.route.index == 0U) {
            if (rig.follow.route.state == ROUTE_FOLLOW ||
                rig.follow.route.state == ROUTE_CANDIDATE) {
                float sy = rig.axle_y_cm + GRAY_FORWARD_OFFSET_CM * sinf(rig.body_heading_rad);
                if (sy >= 158.0f && sy <= 168.0f) mask = 0x78U;
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             345.0f, 110.0f, 345.0f, 220.0f);
            }
        } else if (rig.follow.route.index == 1U) {
            float sy = rig.axle_y_cm + GRAY_FORWARD_OFFSET_CM * sinf(rig.body_heading_rad);
            if (sy >= 218.0f) mask = 0xFFU;
            else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                         345.0f, 110.0f, 345.0f, 220.0f);
        }
        scheme_rig_step(&rig, mask);
        if (rig.follow.route.state == ROUTE_EXECUTING &&
            rig.follow.route.hexagon.state == HEXAGON_FOLLOWING) {
            saw_following = true;
            float r_err = fabsf(hypotf(rig.axle_x_cm - rig.follow.route.hexagon.center_x_cm,
                                       rig.axle_y_cm - rig.follow.route.hexagon.center_y_cm) -
                                HEXAGON_ARC_RADIUS_CM);
            if (r_err > max_r_err) max_r_err = r_err;
        }
    }
    CHECK(saw_following);
    CHECK(max_r_err < 0.8f);
    CHECK(rig.follow.state == LINE_STOPPED);
    CHECK(rig.follow.stop_reason == LINE_STOP_ROUTE_COMPLETE);
    NEAR_VAL(rig.axle_x_cm, 345.0f, 2.0f);
}

static void run_cw_scheme_slice(int scheme, const RouteStep *steps, size_t count, bool use_imu)
{
    SchemeRig rig;
    scheme_rig_start(&rig, scheme, steps, count, 9U, 375.0f, 110.0f, PI_F, use_imu);
    const float pivot_adv = (WHEEL_TRACK_CM * 0.5f) /
                            ((MPU6050_ENABLED && use_imu) ? 1.0f : ODOMETRY_HEADING_SCALE);
    bool saw_hexagon_following = false;
    float max_r_err = 0.0f;

    for (unsigned step = 0U; step < 8000U; ++step) {
        if (rig.follow.route.index >= 12U && rig.follow.route.state == ROUTE_FOLLOW)
            break;
        CHECK(rig.follow.state != LINE_STOPPED);

        uint8_t mask = 0x00U;
        size_t idx = rig.follow.route.index;
        RouteState st = rig.follow.route.state;
        float sy = rig.axle_y_cm + GRAY_FORWARD_OFFSET_CM * sinf(rig.body_heading_rad);

        if (idx == 9U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                if (rig.axle_x_cm <= 345.0f + 14.0f + pivot_adv + 1.0f) mask = 0x1EU;
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             375.0f, 110.0f, 345.0f, 110.0f);
            } else if (st == ROUTE_EXECUTING && !rig.follow.route.turn_approaching) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 110.0f, 345.0f, 220.0f);
            } else if (st == ROUTE_CLEARING) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 110.0f, 345.0f, 220.0f);
            }
        } else if (idx == 10U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                if (sy >= 158.0f && sy <= 168.0f) mask = 0x78U;
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             345.0f, 110.0f, 345.0f, 220.0f);
            } else {
                mask = 0x00U; /* Pause / blank on HEXAGON circle */
            }
        } else if (idx == 11U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                if (rig.axle_y_cm >= 220.0f - steps[11].turn_approach_cm - pivot_adv - 1.0f) mask = 0xFFU; /* (345,220) end bar */
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             345.0f, 165.0f, 345.0f, 220.0f);
            } else if (st == ROUTE_EXECUTING && !rig.follow.route.turn_approaching) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 220.0f, 415.0f, 220.0f);
            } else if (st == ROUTE_CLEARING) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 220.0f, 415.0f, 220.0f);
            }
        }

        scheme_rig_step(&rig, mask);
        if (idx == 10U && rig.follow.route.state == ROUTE_EXECUTING &&
            rig.follow.route.hexagon.state == HEXAGON_FOLLOWING) {
            saw_hexagon_following = true;
            float r_err = fabsf(hypotf(rig.axle_x_cm - rig.follow.route.hexagon.center_x_cm,
                                       rig.axle_y_cm - rig.follow.route.hexagon.center_y_cm) -
                                HEXAGON_ARC_RADIUS_CM);
            if (r_err > max_r_err) max_r_err = r_err;
        }
    }
    CHECK(saw_hexagon_following);
    CHECK(max_r_err < 1.0f);
    CHECK(rig.follow.route.index == 12U && rig.follow.route.state == ROUTE_FOLLOW);
    CHECK(rig.follow.state != LINE_STOPPED);
}

static void run_ccw_scheme_slice(int scheme, const RouteStep *steps, size_t count, bool use_imu)
{
    SchemeRig rig;
    scheme_rig_start(&rig, scheme, steps, count, 17U, 375.0f, 220.0f, PI_F, use_imu);
    const float pivot_adv = (WHEEL_TRACK_CM * 0.5f) /
                            ((MPU6050_ENABLED && use_imu) ? 1.0f : ODOMETRY_HEADING_SCALE);
    bool saw_hexagon_following = false;
    float max_r_err = 0.0f;

    for (unsigned step = 0U; step < 8000U; ++step) {
        if (rig.follow.route.index >= 20U && rig.follow.route.state == ROUTE_FOLLOW)
            break;
        CHECK(rig.follow.state != LINE_STOPPED);

        uint8_t mask = 0x00U;
        size_t idx = rig.follow.route.index;
        RouteState st = rig.follow.route.state;
        float sx = rig.axle_x_cm + GRAY_FORWARD_OFFSET_CM * cosf(rig.body_heading_rad);
        float sy = rig.axle_y_cm + GRAY_FORWARD_OFFSET_CM * sinf(rig.body_heading_rad);

        if (idx == 17U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                /* Trigger (345,220) right turn cleanly so approach + pivot_adv lands on x=345. */
                if (rig.axle_x_cm <= 345.0f + 9.0f + pivot_adv + 1.5f) mask = 0xFFU;
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             375.0f, 220.0f, 345.0f, 220.0f);
            } else if (st == ROUTE_EXECUTING && !rig.follow.route.turn_approaching) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 220.0f, 345.0f, 110.0f);
            } else if (st == ROUTE_CLEARING) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 220.0f, 345.0f, 110.0f);
            }
        } else if (idx == 18U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                if (sy <= 172.0f && sy >= 162.0f && fabsf(sx - 345.0f) < 3.0f) mask = 0x1EU;
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             345.0f, 220.0f, 345.0f, 110.0f);
            } else {
                mask = 0x00U;
            }
        } else if (idx == 19U) {
            if (st == ROUTE_FOLLOW || st == ROUTE_CANDIDATE) {
                if (rig.axle_y_cm <= 110.0f + 14.0f + pivot_adv + 1.0f) mask = 0xF8U; /* Q13 at (345,110) right turn onto y=110 */
                else mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                             345.0f, 165.0f, 345.0f, 110.0f);
            } else if (st == ROUTE_EXECUTING && !rig.follow.route.turn_approaching) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 110.0f, 415.0f, 110.0f);
            } else if (st == ROUTE_CLEARING) {
                mask = tape_sensor_mask(rig.axle_x_cm, rig.axle_y_cm, rig.body_heading_rad,
                                        345.0f, 110.0f, 415.0f, 110.0f);
            }
        }

        scheme_rig_step(&rig, mask);
        if (idx == 18U && rig.follow.route.state == ROUTE_EXECUTING &&
            rig.follow.route.hexagon.state == HEXAGON_FOLLOWING) {
            saw_hexagon_following = true;
            float r_err = fabsf(hypotf(rig.axle_x_cm - rig.follow.route.hexagon.center_x_cm,
                                       rig.axle_y_cm - rig.follow.route.hexagon.center_y_cm) -
                                HEXAGON_ARC_RADIUS_CM);
            if (r_err > max_r_err) max_r_err = r_err;
        }
    }
    CHECK(saw_hexagon_following);
    CHECK(max_r_err < 1.0f);
    CHECK(rig.follow.route.index == 20U && rig.follow.route.state == ROUTE_FOLLOW);
    CHECK(rig.follow.state != LINE_STOPPED);
}

int main(void)
{
    verify_table_invariants();
    if (MPU6050_ENABLED) {
        run_scheme10_sim(true);
        run_cw_scheme_slice(1, route_s1, route_count_s1, true);
        run_cw_scheme_slice(5, route_s5, route_count_s5, true);
        run_ccw_scheme_slice(2, route_s2, route_count_s2, true);
        run_ccw_scheme_slice(6, route_s6, route_count_s6, true);
    }
    run_scheme10_sim(false);
    run_cw_scheme_slice(1, route_s1, route_count_s1, false);
    run_cw_scheme_slice(5, route_s5, route_count_s5, false);
    run_ccw_scheme_slice(2, route_s2, route_count_s2, false);
    run_ccw_scheme_slice(6, route_s6, route_count_s6, false);

    printf("PASS ins_hexagon_schemes invert=%d imu=%d scale=%.3f\n",
           GRAY_INVERT_ENABLED, MPU6050_ENABLED, (double)ODOMETRY_HEADING_SCALE);
    return 0;
}
