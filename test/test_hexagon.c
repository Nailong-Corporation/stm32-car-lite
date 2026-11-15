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
static RouteStartPose g_start_pose = {345.0f, 110.0f, 1.570796327f};

const RouteStartPose *route_scenario_start_pose(void)
{
    return &g_start_pose;
}

static float wrap_angle(float rad)
{
    while (rad > PI_F) rad -= 2.0f * PI_F;
    while (rad < -PI_F) rad += 2.0f * PI_F;
    return rad;
}

static uint8_t to_raw_mask(uint8_t line_mask)
{
    return GRAY_INVERT_ENABLED ? (uint8_t)~line_mask : line_mask;
}

static GrayObservation obs_from_line_mask(GraySensor *sensor, uint8_t line_mask,
                                          bool have_prev, float prev_pos)
{
    GrayObservation o = {0};
    for (unsigned i = 0U; i < SENSOR_FILTER_SAMPLES; ++i)
        o = gray_sensor_update(sensor, to_raw_mask(line_mask), have_prev, prev_pos);
    return o;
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
} SimRig;

static void rig_init(SimRig *rig, const RouteStep *steps, size_t count,
                     RouteStartPose start, bool use_imu)
{
    memset(rig, 0, sizeof(*rig));
    g_start_pose = start;
    rig->use_imu = use_imu;
    rig->dt_s = (float)CONTROL_PERIOD_MS / 1000.0f;
    rig->cm_per_tick = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                       ODOMETRY_DISTANCE_SCALE;
    rig->body_heading_rad = start.heading_rad;
    rig->axle_x_cm = start.x_cm;
    rig->axle_y_cm = start.y_cm;
    gray_sensor_init(&rig->sensor);
    line_follow_init(&rig->follow, make_calibration(), steps, count, NULL, NULL);

    /* Prime 3 centered frames before explicit START. */
    for (unsigned i = 0U; i < LINE_CONFIRM_SAMPLES; ++i) {
        rig->now_ms += CONTROL_PERIOD_MS;
        GrayObservation o = gray_sensor_update(&rig->sensor, to_raw_mask(0x18U), false, 0.0f);
        line_follow_update_heading_sample(&rig->follow, o, rig->counts, rig->now_ms,
                                          rig->dt_s, false,
                                          use_imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,
                                          rig->body_heading_rad - start.heading_rad);
    }
    rig->now_ms += CONTROL_PERIOD_MS;
    GrayObservation o = gray_sensor_update(&rig->sensor, to_raw_mask(0x18U), false, 0.0f);
    line_follow_update_heading_sample(&rig->follow, o, rig->counts, rig->now_ms,
                                      rig->dt_s, true,
                                      use_imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,
                                      rig->body_heading_rad - start.heading_rad);
    CHECK(rig->follow.start_result == LINE_START_ACCEPTED);
    CHECK(rig->follow.state == LINE_TRACKING);
    CHECK(rig->follow.route.pose_mode);
}

static void rig_step(SimRig *rig, uint8_t line_mask, HeadingSample imu_sample)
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

    bool imu_active = MPU6050_ENABLED && rig->follow.heading_source == HEADING_IMU &&
                      imu_sample == HEADING_SAMPLE_OK;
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
    line_follow_update_heading_sample(&rig->follow, obs, rig->counts, rig->now_ms,
                                      rig->dt_s, false, imu_sample,
                                      rig->body_heading_rad - rig->follow.route.start_heading_rad);
}

static uint8_t render_circle_approach_mask(float axle_x, float axle_y, float body_h,
                                           float target_angle_deg)
{
    float sx = axle_x + GRAY_FORWARD_OFFSET_CM * cosf(body_h);
    float sy = axle_y + GRAY_FORWARD_OFFSET_CM * sinf(body_h);
    /* Right vertex V0=(345,165); entry line is x=345; fork arm goes diagonally inward. */
    bool near_v0 = target_angle_deg > 0.0f ? (sy >= 158.0f && sy <= 168.0f)
                                           : (sy <= 172.0f && sy >= 162.0f);
    if (near_v0 && fabsf(sx - 345.0f) < 3.0f)
        return target_angle_deg > 0.0f ? 0x78U : 0x1EU;
    float dx = sx - 345.0f;
    if (fabsf(dx) <= 4.0f)
        return 0x18U;
    return 0x00U;
}

static void planner_step_line(RoutePlanner *p, GraySensor *s, uint8_t line_mask,
                              float *d, float h, uint32_t *t,
                              float *ax, float *ay, float track_h, float step_cm)
{
    *t += CONTROL_PERIOD_MS;
    *d += step_cm;
    *ax += step_cm * cosf(track_h);
    *ay += step_cm * sinf(track_h);
    GrayObservation o = obs_from_line_mask(s, line_mask, true, 0.0f);
    route_update_pose(p, o, *d, h, *t, *ax, *ay);
}

/* ==================== Group 1: Planner CW/CCW & Shifted Pose ==================== */

static void test_planner_cw_and_ccw_and_shifted_pose(void)
{
    /* 1a: CW +360 deg from (345,110) heading South (+pi/2), plus translated drift and entry yaw residuals. */
    const float shifts_x[3] = {0.0f, -25.0f, -25.0f};
    const float shifts_y[3] = {0.0f, 18.0f, 18.0f};
    const float yaws[3] = {0.0f, 0.10f, -0.10f};
    for (unsigned c = 0U; c < 3U; ++c) {
        RouteStep steps[] = {
            {1U, 50.0f, HEXAGON, 80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 50.0f, STOP,    80,   0.0f, false, 50.0f, 0.0f, 0.0f}
        };
        g_start_pose = (RouteStartPose){345.0f, 110.0f, PI_F * 0.5f};
        RoutePlanner p;
        GraySensor s;
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        CHECK(p.valid);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);

        float d = 0.0f;
        uint32_t t = 0U;
        float h = yaws[c];
        float ax = 345.0f + shifts_x[c];
        float ay = 110.0f + shifts_y[c];
        float seg_track_h = PI_F * 0.5f;

        /* Advance past 50 - 27.85 = 22.15 cm distance gate along x = 345 + shift. */
        while (d < 25.0f)
            planner_step_line(&p, &s, 0x18U, &d, h, &t, &ax, &ay, seg_track_h, 0.25f);
        CHECK(p.state == ROUTE_FOLLOW);

        /* Fork confirmation (0x78 center + right branch). */
        for (unsigned k = 0U; k < 5U && p.state != ROUTE_EXECUTING; ++k)
            planner_step_line(&p, &s, 0x78U, &d, h, &t, &ax, &ay, seg_track_h, 0.20f);
        CHECK(p.state == ROUTE_EXECUTING);
        CHECK(p.hexagon.state == HEXAGON_ENTERING);
        CHECK(!p.hexagon.turning && !p.hexagon.use_line);
        NEAR_VAL(p.hexagon.speed_cm_s, 50.0f, 1e-4f);

        /* Straight approach HEXAGON_ARC_APPROACH_CM (30 cm) onto shifted V0 while feeding 0x00 / 0x66. */
        float entry_d = d;
        while (d - entry_d < HEXAGON_ARC_APPROACH_CM - 0.3f) {
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, seg_track_h, 0.25f);
            CHECK(p.hexagon.state == HEXAGON_ENTERING);
            CHECK(!p.hexagon.turning && !p.hexagon.use_line);
        }
        /* Cross HEXAGON_ARC_APPROACH_CM threshold -> transitions to HEXAGON_FOLLOWING. */
        for (unsigned k = 0U; k < 4U && p.hexagon.state == HEXAGON_ENTERING; ++k)
            planner_step_line(&p, &s, 0x66U, &d, h, &t, &ax, &ay, seg_track_h, 0.25f);
        CHECK(p.hexagon.state == HEXAGON_FOLLOWING);
        CHECK(p.hexagon.turning && !p.hexagon.use_line);
        float expected_v0x = 345.0f + shifts_x[c];
        float expected_v0y = 110.0f + shifts_y[c] + d;
        NEAR_VAL(p.hexagon.center_x_cm, expected_v0x - HEXAGON_ARC_RADIUS_CM, 0.5f);
        NEAR_VAL(p.hexagon.center_y_cm, expected_v0y, 0.5f);

        /* Walk CW circle of radius R = 32.5 cm from theta=0 to 2*pi, passing blank/multi-region masks. */
        const unsigned arc_steps = 400U;
        const float ds = (2.0f * PI_F * HEXAGON_ARC_RADIUS_CM) / (float)arc_steps;
        const float dphi = (2.0f * PI_F) / (float)arc_steps;
        float phi = 0.0f;
        /* When entry yaw had residual, hbase = 0 so target tangent starts aligned with track South (pi/2). */
        h = 0.0f;
        for (unsigned k = 0U; k < arc_steps && p.state == ROUTE_EXECUTING; ++k) {
            t += CONTROL_PERIOD_MS;
            d += ds;
            phi += dphi;
            h = phi;
            ax = p.hexagon.center_x_cm + HEXAGON_ARC_RADIUS_CM * cosf(phi);
            ay = p.hexagon.center_y_cm + HEXAGON_ARC_RADIUS_CM * sinf(phi);
            uint8_t m = (k % 3U == 0U) ? 0x00U : ((k % 3U == 1U) ? 0x99U : 0xFFU);
            GrayObservation o = obs_from_line_mask(&s, m, false, 0.0f);
            route_update_pose(&p, o, d, h, t, ax, ay);
            CHECK(p.state == ROUTE_EXECUTING || p.state == ROUTE_CLEARING);
        }
        CHECK(p.state == ROUTE_CLEARING);
        CHECK(p.hexagon.state == HEXAGON_DONE);
        CHECK(p.line_exit_confirmed);
        CHECK(p.arc_just_exited);
        NEAR_VAL(p.hexagon.arc_progress_rad, 2.0f * PI_F, 0.15f);

        /* Advance ROUTE_CLEAR_POSE_CM (2.0 cm) -> completes clearing into Row 1 ROUTE_FOLLOW. */
        for (unsigned k = 0U; k < 15U && p.state == ROUTE_CLEARING; ++k)
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, seg_track_h, 0.25f);
        CHECK(p.state == ROUTE_FOLLOW && p.index == 1U);
    }

    /* 1b: CCW -360 deg from (345,220) heading North (-pi/2). */
    {
        RouteStep steps[] = {
            {1U, 28.0f, HEXAGON, 160, -360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 28.0f, STOP,    160,   90.0f, false, 50.0f, 0.0f, 0.0f}
        };
        g_start_pose = (RouteStartPose){345.0f, 220.0f, -PI_F * 0.5f};
        RoutePlanner p;
        GraySensor s;
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 28.0f, 28.0f);

        float d = 0.0f, h = 0.0f, ax = 345.0f, ay = 220.0f;
        uint32_t t = 0U;
        float track_h = -PI_F * 0.5f;
        while (d < 25.0f)
            planner_step_line(&p, &s, 0x18U, &d, h, &t, &ax, &ay, track_h, 0.25f);
        for (unsigned k = 0U; k < 5U && p.state != ROUTE_EXECUTING; ++k)
            planner_step_line(&p, &s, 0x1EU, &d, h, &t, &ax, &ay, track_h, 0.20f);
        CHECK(p.state == ROUTE_EXECUTING && p.hexagon.state == HEXAGON_ENTERING);

        while (p.hexagon.state == HEXAGON_ENTERING)
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, track_h, 0.25f);
        CHECK(p.hexagon.state == HEXAGON_FOLLOWING);
        /* Heading North (-pi/2) with dir=-1: inward left normal points West (-x). Center x = 345 - 32.5 = 312.5! */
        NEAR_VAL(p.hexagon.center_x_cm, 312.5f, 0.2f);
        NEAR_VAL(p.hexagon.center_y_cm, 220.0f - d, 0.2f);

        const unsigned arc_steps = 400U;
        const float ds = (2.0f * PI_F * HEXAGON_ARC_RADIUS_CM) / (float)arc_steps;
        const float dphi = (2.0f * PI_F) / (float)arc_steps;
        float phi = 0.0f;
        for (unsigned k = 0U; k < arc_steps && p.state == ROUTE_EXECUTING; ++k) {
            t += CONTROL_PERIOD_MS;
            d += ds;
            phi += dphi;
            h = -phi;
            /* CCW from theta=0 around center: angle decreases as phi increases. */
            ax = p.hexagon.center_x_cm + HEXAGON_ARC_RADIUS_CM * cosf(-phi);
            ay = p.hexagon.center_y_cm + HEXAGON_ARC_RADIUS_CM * sinf(-phi);
            GrayObservation o = obs_from_line_mask(&s, 0x00U, false, 0.0f);
            route_update_pose(&p, o, d, h, t, ax, ay);
        }
        CHECK(p.state == ROUTE_CLEARING && p.hexagon.state == HEXAGON_DONE);
        NEAR_VAL(p.line_exit_heading_rad, -2.0f * PI_F, 0.05f);
        for (unsigned k = 0U; k < 15U && p.state == ROUTE_CLEARING; ++k)
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, track_h, 0.25f);
        CHECK(p.state == ROUTE_FOLLOW && p.index == 1U);
    }
}

/* ==================== Group 2: Closed-Loop LineFollow Constant-Speed & Radius ==================== */

static void run_closed_loop_speed_case(float turn_speed, float angle_deg, bool use_imu)
{
    RouteStartPose start = angle_deg > 0.0f
        ? (RouteStartPose){345.0f, 110.0f, PI_F * 0.5f}
        : (RouteStartPose){345.0f, 220.0f, -PI_F * 0.5f};
    RouteStep steps[] = {
        {1U, turn_speed, HEXAGON, 80, angle_deg, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
        {1U, turn_speed, STOP,    80,      0.0f, false, 50.0f, 0.0f, 0.0f}
    };
    SimRig rig;
    rig_init(&rig, steps, 2U, start, use_imu);

    bool saw_following = false;
    bool saw_steady_arc = false;
    float max_radius_err_cm = 0.0f;
    float max_speed_err_cm_s = 0.0f;
    float exit_x = 0.0f, exit_y = 0.0f, exit_h = 0.0f;

    for (unsigned step = 0U; step < 5000U; ++step) {
        if (rig.follow.route.index > 0U && rig.follow.route.state == ROUTE_FOLLOW)
            break;
        CHECK(rig.follow.state != LINE_STOPPED);
        uint8_t mask = 0x18U;
        if ((rig.follow.route.state == ROUTE_FOLLOW ||
             rig.follow.route.state == ROUTE_CANDIDATE) &&
            rig.follow.route.index == 0U)
            mask = render_circle_approach_mask(rig.axle_x_cm, rig.axle_y_cm,
                                               rig.body_heading_rad, angle_deg);
        else if (rig.follow.route.state == ROUTE_EXECUTING ||
                 rig.follow.route.state == ROUTE_CLEARING)
            mask = 0x00U;

        rig_step(&rig, mask, use_imu ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA);

        if (rig.follow.route.state == ROUTE_EXECUTING &&
            rig.follow.route.hexagon.state == HEXAGON_FOLLOWING) {
            saw_following = true;
            CHECK(!rig.follow.pid.primed);
            float cx = rig.follow.route.hexagon.center_x_cm;
            float cy = rig.follow.route.hexagon.center_y_cm;
            float r_err = fabsf(hypotf(rig.axle_x_cm - cx, rig.axle_y_cm - cy) -
                                HEXAGON_ARC_RADIUS_CM);
            if (r_err > max_radius_err_cm) max_radius_err_cm = r_err;

            if (rig.follow.startup_elapsed_s >= STARTUP_RAMP_TIME_S - 1e-4f &&
                rig.follow.route.hexagon.arc_progress_rad > 0.6f) {
                float center_spd = 0.5f * (rig.follow.left_target_cm_s +
                                           rig.follow.right_target_cm_s);
                float expected = fminf(turn_speed, WHEEL_TARGET_MAX_CM_S);
                float sp_err = fabsf(center_spd - expected);
                if (fabsf(rig.follow.base - expected) <= 0.05f) {
                    saw_steady_arc = true;
                    if (sp_err > max_speed_err_cm_s) max_speed_err_cm_s = sp_err;
                    if (angle_deg > 0.0f) {
                        CHECK(rig.follow.left_target_cm_s > rig.follow.right_target_cm_s);
                    } else {
                        CHECK(rig.follow.right_target_cm_s > rig.follow.left_target_cm_s);
                    }
                    float yaw_gain = (MPU6050_ENABLED && use_imu) ? 1.0f : ODOMETRY_HEADING_SCALE;
                    float expected_half_diff = (expected * (WHEEL_TRACK_CM / (2.0f * HEXAGON_ARC_RADIUS_CM))) /
                                               yaw_gain;
                    float actual_half_diff = fabsf(rig.follow.correction);
                    NEAR_VAL(actual_half_diff, expected_half_diff, 1.5f);
                }
            }
        }
        if (rig.follow.route.state == ROUTE_CLEARING &&
            rig.follow.route.index == 0U && exit_x == 0.0f) {
            exit_x = rig.axle_x_cm;
            exit_y = rig.axle_y_cm;
            exit_h = rig.body_heading_rad;
        }
    }
    CHECK(saw_following);
    CHECK(saw_steady_arc);
    CHECK(rig.follow.route.index == 1U && rig.follow.route.state == ROUTE_FOLLOW);
    CHECK(max_radius_err_cm < 0.8f);
    CHECK(max_speed_err_cm_s <= 0.25f);
    /* Circle tangent closes back onto x=345 near V0=(345,165) (allowing small gate confirmation offset <=3 cm along y). */
    NEAR_VAL(exit_x, 345.0f, 1.5f);
    NEAR_VAL(exit_y, 165.0f, 4.0f);
    NEAR_VAL(wrap_angle(exit_h - start.heading_rad), 0.0f, 0.08f);
}

static void test_closed_loop_constant_speed_and_radius(void)
{
    const float speeds[3] = {28.0f, 50.0f, 64.0f};
    for (unsigned s = 0U; s < 3U; ++s) {
        if (MPU6050_ENABLED) {
            run_closed_loop_speed_case(speeds[s], 360.0f, true);
            run_closed_loop_speed_case(speeds[s], -360.0f, true);
        }
        run_closed_loop_speed_case(speeds[s], 360.0f, false);
        run_closed_loop_speed_case(speeds[s], -360.0f, false);
    }
}

/* ==================== Group 3: Gray PID Pause, Immunity & Post-HEXAGON Gap ==================== */

static void test_gray_pid_pause_and_immunity(void)
{
    RouteStartPose start = {345.0f, 110.0f, PI_F * 0.5f};
    RouteStep steps[] = {
        {1U, 28.0f, HEXAGON, 80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
        {1U, 28.0f, STOP,    80,   0.0f, false, 50.0f, 0.0f, 0.0f}
    };
    /* 5 parallel rigs experiencing wildly different gray patterns throughout HEXAGON. */
    enum { NUM_PATTERNS = 5 };
    SimRig rigs[NUM_PATTERNS];
    for (unsigned i = 0U; i < NUM_PATTERNS; ++i)
        rig_init(&rigs[i], steps, 2U, start, MPU6050_ENABLED != 0);

    bool checked_arc = false;
    for (unsigned step = 0U; step < 4000U; ++step) {
        if (rigs[0].follow.route.index > 0U && rigs[0].follow.route.state == ROUTE_FOLLOW)
            break;
        for (unsigned i = 0U; i < NUM_PATTERNS; ++i) {
            uint8_t mask = 0x18U;
            if ((rigs[i].follow.route.state == ROUTE_FOLLOW ||
                 rigs[i].follow.route.state == ROUTE_CANDIDATE) &&
                rigs[i].follow.route.index == 0U) {
                mask = render_circle_approach_mask(rigs[i].axle_x_cm, rigs[i].axle_y_cm,
                                                   rigs[i].body_heading_rad, 360.0f);
            } else if (rigs[i].follow.route.state == ROUTE_EXECUTING) {
                if (i == 0U) mask = 0x00U; /* Sustained >5s / >230cm loss */
                else if (i == 1U) mask = 0xFFU; /* Full white bar */
                else if (i == 2U) mask = ((step / 12U) % 2U == 0U) ? 0x66U : 0x99U; /* Ambiguous/hollow */
                else if (i == 3U) mask = ((step / 10U) % 2U == 0U) ? 0x01U : 0x80U; /* Extreme edge bias */
                else {
                    /* Synthetic ~287 deg false branch/center crossing sequence */
                    float prog = rigs[i].follow.route.hexagon.arc_progress_rad;
                    if (prog >= 4.7f && prog <= 5.3f) mask = (step % 20U < 10U) ? 0x70U : 0x18U;
                    else mask = 0x00U;
                }
            } else {
                mask = 0x00U;
            }
            rig_step(&rigs[i], mask,
                     MPU6050_ENABLED ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA);
            CHECK(rigs[i].follow.state != LINE_STOPPED);
            CHECK(rigs[i].follow.stop_reason == LINE_STOP_NONE);
        }
        if (rigs[0].follow.route.state == ROUTE_EXECUTING &&
            rigs[0].follow.route.hexagon.state == HEXAGON_FOLLOWING)
            checked_arc = true;

        if (rigs[0].follow.route.state == ROUTE_EXECUTING ||
            (rigs[0].follow.route.state == ROUTE_CLEARING && rigs[0].follow.route.index == 0U)) {
            for (unsigned i = 0U; i < NUM_PATTERNS; ++i) {
                CHECK(!rigs[i].follow.pid.primed);
                CHECK(rigs[i].follow.route.state == rigs[0].follow.route.state);
                CHECK(rigs[i].follow.route.hexagon.state == rigs[0].follow.route.hexagon.state);
                NEAR_VAL(rigs[i].follow.left_target_cm_s, rigs[0].follow.left_target_cm_s, 1e-5f);
                NEAR_VAL(rigs[i].follow.right_target_cm_s, rigs[0].follow.right_target_cm_s, 1e-5f);
            }
        }
    }
    CHECK(checked_arc);
    CHECK(rigs[0].follow.odometry.distance_cm > 230.0f);
    CHECK(rigs[0].now_ms > 5000U);
    for (unsigned i = 0U; i < NUM_PATTERNS; ++i) {
        CHECK(rigs[i].follow.route.index == 1U);
        CHECK(rigs[i].follow.route.state == ROUTE_FOLLOW);
    }

    /* Post-HEXAGON Row 11 (50 cm to (345,220)): 38 cm continuous 0x00 (>30 cm normal pose limit),
     * then >=4-channel branch 0x0F at (345,220) authorizes -90 deg without prior centered frames. */
    {
        RouteStep post_steps[] = {
            {1U, 50.0f, HEXAGON,     80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 50.0f, CUSTOM_TURN, 80, -90.0f, false, 50.0f, 0.0f, 9.0f},
            {1U, 50.0f, STOP,        80,   0.0f, false, 50.0f, 0.0f, 0.0f}
        };
        SimRig gap_rig;
        rig_init(&gap_rig, post_steps, 3U, start, MPU6050_ENABLED != 0);
        for (unsigned k = 0U; k < 4000U && !(gap_rig.follow.route.index == 1U &&
             gap_rig.follow.route.state == ROUTE_FOLLOW); ++k) {
            uint8_t m = (gap_rig.follow.route.index == 0U &&
                         (gap_rig.follow.route.state == ROUTE_FOLLOW ||
                          gap_rig.follow.route.state == ROUTE_CANDIDATE))
                ? render_circle_approach_mask(gap_rig.axle_x_cm, gap_rig.axle_y_cm,
                                              gap_rig.body_heading_rad, 360.0f)
                : 0x00U;
            rig_step(&gap_rig, m, MPU6050_ENABLED ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA);
            CHECK(gap_rig.follow.state != LINE_STOPPED);
        }
        CHECK(gap_rig.follow.route.index == 1U && gap_rig.follow.route.state == ROUTE_FOLLOW);
        float row11_start_d = gap_rig.follow.odometry.distance_cm;
        while (gap_rig.follow.odometry.distance_cm - row11_start_d < 38.0f) {
            rig_step(&gap_rig, 0x00U, MPU6050_ENABLED ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA);
            CHECK(gap_rig.follow.state != LINE_STOPPED);
            CHECK(gap_rig.follow.route.index == 1U && gap_rig.follow.route.state == ROUTE_FOLLOW);
        }
        /* Now feed >=4-channel branch 0x0F (without 3 centered frames beforehand). */
        for (unsigned k = 0U; k < 40U && gap_rig.follow.route.state != ROUTE_EXECUTING; ++k) {
            rig_step(&gap_rig, 0x0FU, MPU6050_ENABLED ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA);
            CHECK(gap_rig.follow.state != LINE_STOPPED);
        }
        CHECK(gap_rig.follow.route.index == 1U);
        CHECK(gap_rig.follow.route.state == ROUTE_EXECUTING);
    }
}

/* ==================== Group 4: Safety Guards, Mid-Arc IMU Fault, Crawl, Legacy ==================== */

static void test_safety_guards_and_legacy(void)
{
    /* 4a: Planner WRONG_WAY, TURN_LIMIT, ACTION_TIMEOUT, and legacy ENTRY_SPEED. */
    {
        RouteStep steps[] = {
            {1U, 50.0f, HEXAGON, 80, 360.0f, false, 0.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {0U, 50.0f, STOP,    80,   0.0f, false, 5.0f, 0.0f, 0.0f}
        };
        g_start_pose = (RouteStartPose){345.0f, 110.0f, PI_F * 0.5f};
        GraySensor s;
        RoutePlanner p;
        float d, h;
        uint32_t t;

        /* Wrong way: net turn < -JUNCTION_WRONG_WAY_RAD */
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        d = 0.0f; h = 0.0f; t = 0U;
        for (unsigned k = 0U; k < 5U; ++k) {
            t += 5U; d += 0.1f;
            route_update_pose(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, h, t, 345.0f, 110.0f + d);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        t += 5U; d += 0.1f; h = -(JUNCTION_WRONG_WAY_RAD + 0.05f);
        route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, h, t, 345.0f, 110.0f + d);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_WRONG_WAY);

        /* Over-angle turn limit */
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        d = 0.0f; h = 0.0f; t = 0U;
        for (unsigned k = 0U; k < 5U; ++k) {
            t += 5U; d += 0.1f;
            route_update_pose(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, h, t, 345.0f, 110.0f + d);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        t += 5U; d += 0.1f; h = 2.0f * PI_F + HEXAGON_OVERANGLE_RAD + 0.05f;
        route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, h, t, 345.0f, 110.0f + d);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_TURN_LIMIT);

        /* Action timeout by ms and by distance */
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        d = 0.0f; t = 0U;
        for (unsigned k = 0U; k < 5U; ++k) {
            t += 5U; d += 0.1f;
            route_update_pose(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, 0.0f, t, 345.0f, 110.0f + d);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, 0.0f,
                          p.hexagon.action_ms + HEXAGON_ACTION_TIMEOUT_MS, 345.0f, 140.0f);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_ACTION_TIMEOUT);

        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        d = 0.0f; t = 0U;
        for (unsigned k = 0U; k < 5U; ++k) {
            t += 5U; d += 0.1f;
            route_update_pose(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, 0.0f, t, 345.0f, 110.0f + d);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f),
                          p.entry_cm + HEXAGON_ACTION_MAX_CM + 1.0f, 0.0f, t + 5U, 345.0f, 140.0f);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_ACTION_TIMEOUT);

        /* Legacy pose-only entry guard (segment_length==0 && turn_approach_cm==0) stuck away from V0 */
        RouteStep legacy_steps[] = {
            {1U, 50.0f, HEXAGON, 80, 360.0f, false, 0.0f, 0.0f, 0.0f},
            {0U, 50.0f, STOP,    80,   0.0f, false, 5.0f, 0.0f, 0.0f}
        };
        gray_sensor_init(&s);
        route_init(&p, legacy_steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        d = 0.0f; t = 0U;
        for (unsigned k = 0U; k < 5U; ++k) {
            t += 5U; d += 0.1f;
            route_update_pose(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, 0.0f, t, 0.0f, 0.0f);
        }
        CHECK(p.state == ROUTE_EXECUTING && p.hexagon.state == HEXAGON_ENTERING);
        route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f),
                          p.entry_cm + HEXAGON_ENTRY_APPROACH_MAX_CM + 0.5f, 0.0f,
                          t + 5U, 0.0f, 0.0f);
        CHECK(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_ENTRY_SPEED);
    }

    /* 4b: Mid-arc IMU fault fallback -> finishes 360 deg on encoder heading without stopping. */
#if MPU6050_ENABLED
    {
        RouteStartPose start = {345.0f, 110.0f, PI_F * 0.5f};
        RouteStep steps[] = {
            {1U, 28.0f, HEXAGON, 80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 28.0f, STOP,    80,   0.0f, false, 50.0f, 0.0f, 0.0f}
        };
        SimRig rig;
        rig_init(&rig, steps, 2U, start, true);
        bool fault_injected = false;
        for (unsigned step = 0U; step < 5000U; ++step) {
            if (rig.follow.route.index > 0U && rig.follow.route.state == ROUTE_FOLLOW)
                break;
            uint8_t mask = (rig.follow.route.state == ROUTE_FOLLOW ||
                            rig.follow.route.state == ROUTE_CANDIDATE)
                ? render_circle_approach_mask(rig.axle_x_cm, rig.axle_y_cm,
                                              rig.body_heading_rad, 360.0f)
                : 0x00U;
            HeadingSample hs = HEADING_SAMPLE_OK;
            if (!fault_injected &&
                rig.follow.route.state == ROUTE_EXECUTING &&
                rig.follow.route.hexagon.state == HEXAGON_FOLLOWING &&
                rig.follow.route.hexagon.arc_progress_rad >= PI_F) {
                hs = HEADING_SAMPLE_FAULT_DATA;
                fault_injected = true;
            }
            rig_step(&rig, mask, hs);
            CHECK(rig.follow.state != LINE_STOPPED);
            if (fault_injected) {
                CHECK(rig.follow.heading_source == HEADING_ENCODER);
            }
        }
        CHECK(fault_injected);
        CHECK(rig.follow.heading_source == HEADING_ENCODER);
        CHECK(rig.follow.route.index == 1U && rig.follow.route.state == ROUTE_FOLLOW);
    }
#endif

    /* 4c: Preceding turn turn_exit_search crawl (8.0 cm) into HEXAGON preserves origin_cm. */
    {
        RouteStep steps[] = {
            {1U, 28.0f, CUSTOM_TURN, 80, -90.0f, false, 25.0f, 0.0f, 9.0f},
            {1U, 28.0f, HEXAGON,     80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 28.0f, STOP,        80,   0.0f, false, 50.0f, 0.0f, 0.0f}
        };
        g_start_pose = (RouteStartPose){375.0f, 110.0f, PI_F};
        RoutePlanner p;
        GraySensor s;
        gray_sensor_init(&s);
        route_init(&p, steps, 3U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 28.0f, 28.0f);

        float d = 0.0f, h = 0.0f, ax = 375.0f, ay = 110.0f;
        uint32_t t = 0U;
        for (unsigned k = 0U; k < 10U; ++k)
            planner_step_line(&p, &s, 0x18U, &d, h, &t, &ax, &ay, PI_F, 0.30f);
        for (unsigned k = 0U; k < 5U && p.state != ROUTE_EXECUTING; ++k)
            planner_step_line(&p, &s, 0x1EU, &d, h, &t, &ax, &ay, PI_F, 0.25f);
        CHECK(p.state == ROUTE_EXECUTING);
        /* Advance turn_approach_cm (9 cm) then complete -90 deg turn away from waypoint (>14 cm)
         * so pose handoff does not fire and turn_exit_search starts. */
        while (p.turn_approaching)
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, PI_F, 0.25f);
        CHECK(p.close_corner_tracking);
        for (unsigned k = 0U; k < 6U && !p.turn_exit_search; ++k) {
            t += 5U; d += 0.1f; h -= 0.28f;
            if (h < -PI_F * 0.5f) h = -PI_F * 0.5f;
            ax = 345.0f; ay = 90.0f; /* >14 cm away from corner (345,110) */
            route_update_pose(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, h, t, ax, ay);
        }
        CHECK(p.turn_exit_search);
        float d_search_start = d;
        float crawled = 0.0f;
        while (crawled < 8.0f) {
            planner_step_line(&p, &s, 0x00U, &d, h, &t, &ax, &ay, PI_F * 0.5f, 0.25f);
            crawled = d - d_search_start;
            CHECK(p.turn_exit_search);
        }
        /* Now exit line confirms (LINE_CONFIRM_SAMPLES=3 of 0x18) -> anchor_next_segment subtracts crawl! */
        for (unsigned k = 0U; k < 4U && p.state != ROUTE_CLEARING; ++k)
            planner_step_line(&p, &s, 0x18U, &d, h, &t, &ax, &ay, PI_F * 0.5f, 0.10f);
        CHECK(p.state == ROUTE_CLEARING);
        NEAR_VAL(p.next_segment_origin_cm, d_search_start, 0.6f);
        for (unsigned k = 0U; k < 15U && p.state == ROUTE_CLEARING; ++k)
            planner_step_line(&p, &s, 0x18U, &d, h, &t, &ax, &ay, PI_F * 0.5f, 0.25f);
        CHECK(p.state == ROUTE_FOLLOW && p.index == 1U);
        NEAR_VAL(p.origin_cm, d_search_start, 0.6f);
    }

    /* 4d: Legacy !pose_mode (route_update with NaN pose) -> HEXAGON_EXITING -> ROUTE_CLEARING. */
    {
        RouteStep steps[] = {
            {1U, 50.0f, HEXAGON, 80, 360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
            {1U, 50.0f, STOP,    80,   0.0f, false, 50.0f, 0.0f, 0.0f}
        };
        GraySensor s;
        RoutePlanner p;
        gray_sensor_init(&s);
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 30.0f, 30.0f);
        float d = 0.0f, h = 0.0f;
        uint32_t t = 0U;
        while (d < 25.0f) {
            t += 5U; d += 0.25f;
            route_update(&p, obs_from_line_mask(&s, 0x18U, true, 0.0f), d, h, t);
        }
        for (unsigned k = 0U; k < 5U && p.state != ROUTE_EXECUTING; ++k) {
            t += 5U; d += 0.20f;
            route_update(&p, obs_from_line_mask(&s, 0xFFU, true, 0.0f), d, h, t);
        }
        CHECK(!p.pose_mode);
        CHECK(p.state == ROUTE_EXECUTING && p.hexagon.state == HEXAGON_ENTERING);
        while (p.hexagon.state == HEXAGON_ENTERING) {
            t += 5U; d += 0.25f;
            route_update(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, h, t);
        }
        CHECK(p.hexagon.state == HEXAGON_FOLLOWING);
        const float full_arc = 2.0f * PI_F * HEXAGON_ARC_RADIUS_CM;
        for (unsigned k = 0U; k < 300U && p.hexagon.state == HEXAGON_FOLLOWING; ++k) {
            t += 5U;
            d += full_arc / 250.0f;
            h += (2.0f * PI_F) / 250.0f;
            route_update(&p, obs_from_line_mask(&s, 0x00U, false, 0.0f), d, h, t);
        }
        CHECK(p.hexagon.state == HEXAGON_EXITING);
        for (unsigned k = 0U; k < 30U && p.state == ROUTE_EXECUTING; ++k) {
            t += 5U; d += 0.20f;
            route_update(&p, obs_from_line_mask(&s, 0x18U, true, 0.0f), d, h, t);
        }
        CHECK(p.state == ROUTE_CLEARING && p.hexagon.state == HEXAGON_DONE);
    }
}

int main(void)
{
    test_planner_cw_and_ccw_and_shifted_pose();
    test_closed_loop_constant_speed_and_radius();
    test_gray_pid_pause_and_immunity();
    test_safety_guards_and_legacy();
    printf("PASS ins_hexagon invert=%d imu=%d scale=%.3f\n",
           GRAY_INVERT_ENABLED, MPU6050_ENABLED, (double)ODOMETRY_HEADING_SCALE);
    return 0;
}
