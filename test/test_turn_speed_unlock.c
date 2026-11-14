/* Issue #20 regression: RouteStep.turn_speed must directly govern entry-speed
 * gates, pre-turn envelopes, transverse bar holds, turn-approaching straights,
 * pivot outer wheel targets, rolling corner arcs, and hexagon vertex/entry
 * speed without being clamped to a fixed 28 cm/s (or 45 cm/s) ceiling. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define ROUTE_SCHEME_SELECT 4
#define route route_scheme_4
#define route_count route_count_4
#include "../src/route_table.c"
#undef route
#undef route_count
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 3
#define route route_scheme_3
#define route_count route_count_3
#define route_scenario_pose route_scenario_pose_3
#define route_scenario_start_pose route_scenario_start_pose_3
#define route_scenario_dashed_row route_scenario_dashed_row_3
#define route_scenario_close_corner route_scenario_close_corner_3
#include "../src/route_table.c"
#undef route_scenario_close_corner
#undef route_scenario_dashed_row
#undef route_scenario_start_pose
#undef route_scenario_pose
#undef route
#undef route_count
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 5
#define route route_scheme_5
#define route_count route_count_5
#define route_scenario_pose route_scenario_pose_5
#define route_scenario_start_pose route_scenario_start_pose_5
#define route_scenario_dashed_row route_scenario_dashed_row_5
#define route_scenario_close_corner route_scenario_close_corner_5
#include "../src/route_table.c"
#undef route_scenario_close_corner
#undef route_scenario_dashed_row
#undef route_scenario_start_pose
#undef route_scenario_pose
#undef route
#undef route_count
#undef ROUTE_SCHEME_SELECT

#define ROUTE_SCHEME_SELECT 7
#define route route_scheme_7
#define route_count route_count_7
#define route_scenario_pose route_scenario_pose_7
#define route_scenario_start_pose route_scenario_start_pose_7
#define route_scenario_dashed_row route_scenario_dashed_row_7
#define route_scenario_close_corner route_scenario_close_corner_7
#include "../src/route_table.c"
#undef route_scenario_close_corner
#undef route_scenario_dashed_row
#undef route_scenario_start_pose
#undef route_scenario_pose
#undef route
#undef route_count
#undef ROUTE_SCHEME_SELECT

static unsigned checks;

#define CHECK(expr) do { \
    ++checks; \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

#define NEAR(a, b, tol) CHECK(fabsf((a) - (b)) <= (tol))

static const OdometryCalibration k_cal = {
    LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
    1560, 1560, WHEEL_TRACK_CM, -1, 1, true
};

static void step_car(LineFollow *car, GraySensor *sensor, EncoderCounts *counts,
                     uint32_t *now_ms, uint8_t line_mask,
                     float left_speed_cm_s, float right_speed_cm_s,
                     float heading_rad, bool start_req)
{
    const float dt = 0.005f;
    const float cm_per_tick = (float)M_PI * LEFT_WHEEL_DIAMETER_CM / 1560.0f *
                              ODOMETRY_DISTANCE_SCALE;
    int dl = (int)lroundf(left_speed_cm_s * dt / cm_per_tick);
    int dr = (int)lroundf(right_speed_cm_s * dt / cm_per_tick);
    counts->left = (uint16_t)(counts->left - dl);
    counts->right = (uint16_t)(counts->right + dr);
    *now_ms += 5U;
    GrayObservation obs = gray_sensor_update(
        sensor, raw_for_line(line_mask),
        line_follow_have_recent_position(car, *now_ms), car->reliable_position);
    line_follow_update_heading(car, obs, *counts, *now_ms, dt, start_req,
                               true, heading_rad);
}

/* 1. Planner entry speed limits reflect RouteStep.turn_speed across all action
 *    types (LEFT, RIGHT, CUSTOM_TURN, HEXAGON, rolling arc, lap-repeat STOP)
 *    and real route_table.c schemes (18 / 28 / 64 cm/s). */
static void test_planner_entry_speed_limits(void)
{
    const float speeds[] = {18.0f, 28.0f, 45.0f, 64.0f, 90.0f};
    for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); ++i) {
        float ts = speeds[i];
        RouteStep steps[] = {
            {1, ts, LEFT,        120,   0.0f, false, 60.0f, 0.0f, 9.0f},
            {1, ts, RIGHT,       120,   0.0f, true,  60.0f, 0.0f, 9.0f},
            {1, ts, CUSTOM_TURN, 120,  90.0f, false, 60.0f, 0.0f, 9.0f},
            {1, ts, HEXAGON,     120, 360.0f, false, 60.0f, 0.0f, 0.0f},
            {1, ts, STOP,        120,   0.0f, false, 60.0f, 0.0f, 0.0f},
        };
        RoutePlanner p;
        route_init(&p, steps, 5, NULL, NULL);
        CHECK(p.valid);
        p.repeat_count = 2; /* STOP repeats to step 0 when repeat_count > 1 */
        route_start(&p, 0.0f, 0.0f);
        for (size_t idx = 0; idx < 5; ++idx) {
            p.index = idx;
            NEAR(route_entry_speed_limit(&p), ts, 1e-4f);
            NEAR(route_planning_entry_speed_limit(&p), ts, 1e-4f);
        }
        /* Final lap STOP still requires stopping / settle gate, not cruise. */
        p.repeat_count = 1;
        p.index = 4;
        NEAR(route_entry_speed_limit(&p), ts, 1e-4f);
    }

    /* Real route_table.c schemes: scheme 3 (18), scheme 4 (28), schemes 5/7 (64). */
    RoutePlanner p3, p4, p5, p7;
    route_init(&p3, route_scheme_3, route_count_3, NULL, NULL);
    route_init(&p4, route_scheme_4, route_count_4, NULL, NULL);
    route_init(&p5, route_scheme_5, route_count_5, NULL, NULL);
    route_init(&p7, route_scheme_7, route_count_7, NULL, NULL);
    CHECK(p3.valid && p4.valid && p5.valid && p7.valid);
    NEAR(route_entry_speed_limit(&p3), 18.0f, 1e-4f);
    NEAR(route_entry_speed_limit(&p4), 28.0f, 1e-4f);
    NEAR(route_entry_speed_limit(&p5), 64.0f, 1e-4f);
    NEAR(route_entry_speed_limit(&p7), 64.0f, 1e-4f);
}

/* 2. Entry wheel-speed readiness gate uses step.turn_speed instead of 28 cm/s:
 *    at turn_speed=64 cm/s, measured 50 cm/s enters ROUTE_EXECUTING directly,
 *    while measured 72 cm/s enters ROUTE_BRAKING until wheels drop <= 64 cm/s. */
static void test_entry_wheel_speed_gate(void)
{
    RouteStep steps[] = {
        {1, 64.0f, RIGHT, 120, 0.0f, false, 60.0f, 0.0f, 9.0f},
        {1, 64.0f, STOP,  120, 0.0f, false, 60.0f, 0.0f, 0.0f},
    };

    /* Case A: 50 cm/s <= 64 cm/s -> immediate ROUTE_EXECUTING (no ROUTE_BRAKING). */
    {
        RoutePlanner p;
        route_init(&p, steps, 2, NULL, NULL);
        CHECK(p.valid);
        route_start(&p, 0.0f, 0.0f);
        route_set_speed(&p, 50.0f, 50.0f);
        float d = 0.0f;
        uint32_t ms = 0;
        for (int i = 0; i < 70; ++i) {
            d += 0.5f;
            ms += 5U;
            route_update(&p, gray_classify(0x18, true, 0.0f), d, 0.0f, ms);
        }
        CHECK(d + ROUTE_GATE_LOOKAHEAD_CM >= 60.0f);
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f;
            ms += 5U;
            route_update(&p, gray_classify(0xf8, true, 0.0f), d, 0.0f, ms);
            CHECK(p.state != ROUTE_BRAKING);
        }
        CHECK(p.state == ROUTE_EXECUTING);
    }

    /* Case B: 72 cm/s > 64 cm/s -> ROUTE_BRAKING first, then ROUTE_EXECUTING at 60 cm/s. */
    {
        RoutePlanner p;
        route_init(&p, steps, 2, NULL, NULL);
        CHECK(p.valid);
        route_start(&p, 0.0f, 0.0f);
        route_set_speed(&p, 72.0f, 72.0f);
        float d = 0.0f;
        uint32_t ms = 0;
        for (int i = 0; i < 70; ++i) {
            d += 0.5f;
            ms += 5U;
            route_update(&p, gray_classify(0x18, true, 0.0f), d, 0.0f, ms);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_BRAKING; ++i) {
            d += 0.1f;
            ms += 5U;
            route_update(&p, gray_classify(0xf8, true, 0.0f), d, 0.0f, ms);
        }
        CHECK(p.state == ROUTE_BRAKING);
        route_set_speed(&p, 60.0f, 60.0f);
        d += 0.1f;
        ms += 5U;
        route_update(&p, gray_classify(0x18, true, 0.0f), d, 0.0f, ms);
        CHECK(p.state == ROUTE_EXECUTING);
    }
}

/* Helper: run a complete controller from START into turn_approaching and pivot
 * for a given turn_speed, returning peak straight target and peak outer pivot
 * wheel target. */
static void run_controller_turn(float turn_speed, float *approach_peak,
                                float *pivot_outer_peak)
{
    RouteStep steps[] = {
        {1, turn_speed, RIGHT, 160, 0.0f, false, 120.0f, 0.0f, 9.0f},
        {1, turn_speed, STOP,  160, 0.0f, false,  80.0f, 0.0f, 0.0f},
    };
    LineFollow car;
    GraySensor sensor;
    EncoderCounts counts = {30000U, 30000U};
    uint32_t now_ms = 0U;

    line_follow_init(&car, k_cal, steps, 2, NULL, NULL);
    gray_sensor_init(&sensor);
    for (int i = 0; i < 6; ++i) {
        step_car(&car, &sensor, &counts, &now_ms, 0x18, 0.0f, 0.0f, 0.0f, i == 5);
    }
    CHECK(car.start_result == LINE_START_ACCEPTED);

    /* Cruise along the 120 cm segment (> ROUTE_LONG_SEGMENT_CM so cruise=160) at
     * measured speed just below turn_speed (accounting for <=1.37 cm/s encoder
     * tick quantization at 5 ms) until distance gate opens (>= 92.15 cm). */
    float wheel_v = turn_speed - 1.5f;
    for (int g = 0; (car.odometry.distance_cm < 96.0f || now_ms < 500U) && g < 3000; ++g) {
        step_car(&car, &sensor, &counts, &now_ms, 0x18, wheel_v, wheel_v, 0.0f, false);
        CHECK(car.state != LINE_STOPPED);
    }

    /* Confirm right-branch junction (0xf8: center + right branch S3..S7). */
    for (int g = 0; car.route.state != ROUTE_EXECUTING && g < 40; ++g) {
        step_car(&car, &sensor, &counts, &now_ms, 0xf8, wheel_v, wheel_v, 0.0f, false);
        CHECK(car.state != LINE_STOPPED);
        CHECK(car.route.state != ROUTE_BRAKING);
    }
    CHECK(car.route.state == ROUTE_EXECUTING);
    CHECK(car.route.turn_approaching);

    /* Advance through the 9 cm turn_approaching phase, letting target slew reach
     * turn_speed, then enter the RIGHT pivot (left wheel = outer wheel). */
    *approach_peak = 0.0f;
    for (int g = 0; car.route.state == ROUTE_EXECUTING && car.route.turn_approaching &&
         g < 400; ++g) {
        step_car(&car, &sensor, &counts, &now_ms, 0x18, wheel_v, wheel_v, 0.0f, false);
        CHECK(car.state != LINE_STOPPED);
        if (car.left_target_cm_s > *approach_peak)
            *approach_peak = car.left_target_cm_s;
    }
    CHECK(car.route.state == ROUTE_EXECUTING && !car.route.turn_approaching);

    *pivot_outer_peak = 0.0f;
    for (int i = 0; i < 30 && car.route.state == ROUTE_EXECUTING; ++i) {
        /* Keep cumulative yaw well below the 90-deg settle band across both IMU
         * and encoder-heading builds so full saturated outer speed is commanded. */
        step_car(&car, &sensor, &counts, &now_ms, 0x00, 10.0f, 0.0f, 0.20f, false);
        CHECK(car.state != LINE_STOPPED);
        if (car.left_target_cm_s > *pivot_outer_peak)
            *pivot_outer_peak = car.left_target_cm_s;
        /* Inner wheel (right) on a full 90 deg right pivot stays at 0 before settling. */
        NEAR(car.right_target_cm_s, 0.0f, 1e-3f);
    }
}

/* 3. Modifying turn_speed in the route table directly changes both the post-node
 *    straight approach target and the pivot outer wheel target. */
static void test_controller_pivot_and_approach_speeds(void)
{
    const float speeds[] = {18.0f, 28.0f, 48.0f, 64.0f, 80.0f};
    for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); ++i) {
        float approach_peak = 0.0f;
        float pivot_peak = 0.0f;
        run_controller_turn(speeds[i], &approach_peak, &pivot_peak);
        NEAR(approach_peak, speeds[i], 0.05f);
        NEAR(pivot_peak, speeds[i], 0.05f);
    }
}

#if POSE_NAV_ENABLED
/* 4. Pose-mode transverse 0xFF bar hold, rolling corner arc (corner_arc_enabled),
 *    and HEXAGON ring entry/vertex pivot all honor RouteStep.turn_speed > 28. */
static void test_pose_bar_hold_arc_and_hexagon(void)
{
    /* 4a. Transverse bar hold (0xFF) with turn_speed = 48 cm/s is NOT clamped to 28. */
    {
        RouteStep steps[] = {
            {1, 48.0f, CUSTOM_TURN, 120, 90.0f, false, 120.0f, 0.0f, 18.0f},
            {1, 48.0f, STOP,        120,  0.0f, false,  80.0f, 0.0f,  0.0f},
        };
        LineFollow car;
        GraySensor sensor;
        EncoderCounts counts = {30000U, 30000U};
        uint32_t now_ms = 0U;

        line_follow_init(&car, k_cal, steps, 2, NULL, NULL);
        gray_sensor_init(&sensor);
        for (int i = 0; i < 6; ++i) {
            step_car(&car, &sensor, &counts, &now_ms, 0x18, 0.0f, 0.0f, 0.0f, i == 5);
        }
        CHECK(car.start_result == LINE_START_ACCEPTED);
        while (car.odometry.distance_cm < 95.0f) {
            step_car(&car, &sensor, &counts, &now_ms, 0x18, 46.0f, 46.0f, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
        }
        /* Hit 0xFF transverse bar inside distance gate: bar_hold locks heading
         * and caps straight targets at turn_speed (48 cm/s), well above 28 cm/s. */
        float bar_peak = 0.0f;
        for (int i = 0; i < 20; ++i) {
            step_car(&car, &sensor, &counts, &now_ms, 0xff, 46.0f, 46.0f, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
            if (route_bar_hold_active(&car.route, car.odometry.distance_cm) &&
                car.left_target_cm_s > bar_peak) {
                bar_peak = car.left_target_cm_s;
            }
        }
        NEAR(bar_peak, 48.0f, 0.2f);
    }

    /* 4b. Rolling corner arc (corner_arc_enabled = true) scales axle & wheel
     *     targets with step.turn_speed (tested at 35 cm/s and 58 cm/s). */
    const float arc_speeds[] = {35.0f, 58.0f};
    for (size_t k = 0; k < sizeof(arc_speeds) / sizeof(arc_speeds[0]); ++k) {
        float ts = arc_speeds[k];
        float meas = ts - 1.5f;
        RouteStep steps[] = {
            {1, ts, RIGHT, 140, 0.0f, true,  120.0f, 0.0f, 9.0f},
            {1, ts, STOP,  140, 0.0f, false,  80.0f, 0.0f, 0.0f},
        };
        LineFollow car;
        GraySensor sensor;
        EncoderCounts counts = {30000U, 30000U};
        uint32_t now_ms = 0U;

        line_follow_init(&car, k_cal, steps, 2, NULL, NULL);
        gray_sensor_init(&sensor);
        for (int i = 0; i < 6; ++i) {
            step_car(&car, &sensor, &counts, &now_ms, 0x18, 0.0f, 0.0f, 0.0f, i == 5);
        }
        CHECK(car.start_result == LINE_START_ACCEPTED);
        /* Advance until the distance gate opens and the rolling corner node confirms. */
        while (car.odometry.distance_cm < 95.0f) {
            step_car(&car, &sensor, &counts, &now_ms, 0x18, meas, meas, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
        }
        for (int g = 0; car.route.state != ROUTE_EXECUTING && g < 60; ++g) {
            step_car(&car, &sensor, &counts, &now_ms, 0xf8, meas, meas, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
        }
        CHECK(car.route.state == ROUTE_EXECUTING);
        CHECK(route_uses_corner_arc(&car.route));
        /* Before reaching tangent entry E (proj > R): axle runs straight at ts. */
        step_car(&car, &sensor, &counts, &now_ms, 0x18, meas, meas, 0.0f, false);
        NEAR(car.route.arc_outer_cm_s, ts, 1e-3f);
        NEAR(car.left_target_cm_s, ts, 0.05f);
        NEAR(car.right_target_cm_s, ts, 0.05f);

        /* Advance axle to tangent entry (d >= 112 cm) so arc_active engages. */
        while (!car.route.arc_active && car.odometry.distance_cm < 120.0f) {
            step_car(&car, &sensor, &counts, &now_ms, 0x18, meas, meas, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
        }
        CHECK(car.route.arc_active);
        for (int i = 0; i < 6; ++i) {
            step_car(&car, &sensor, &counts, &now_ms, 0x00, meas, meas, 0.0f, false);
            CHECK(car.state != LINE_STOPPED);
        }
        float expected_outer = ts * (1.0f + WHEEL_TRACK_CM / (2.0f * CORNER_ARC_RADIUS_CM));
        NEAR(car.route.arc_outer_cm_s, expected_outer, 1e-2f);
        /* Mean of left & right targets on rolling arc equals axle speed = turn_speed,
         * with outer wheel > ts and inner wheel in (0, ts). */
        NEAR(0.5f * (car.left_target_cm_s + car.right_target_cm_s), ts, 0.05f);
        CHECK(car.left_target_cm_s > ts);
        CHECK(car.right_target_cm_s > 0.0f && car.right_target_cm_s < ts);
    }

    /* 4c. HEXAGON entry & vertex pivot use step.turn_speed (e.g. 42 cm/s > 28). */
    {
        RouteStep steps[] = {
            {1, 42.0f, HEXAGON, 120, 360.0f, false, 50.0f, 0.0f, 0.0f},
            {1, 42.0f, STOP,    120,   0.0f, false, 50.0f, 0.0f, 0.0f},
        };
        RoutePlanner p;
        route_init(&p, steps, 2, NULL, NULL);
        CHECK(p.valid);
        p.start_x_cm = 345.0f;
        p.start_y_cm = 110.0f;
        p.start_heading_rad = 0.5f * (float)M_PI;
        p.repeat_count = 1;
        route_start(&p, 0.0f, 0.0f);
        route_set_speed(&p, 38.0f, 38.0f);

        float d = 0.0f;
        uint32_t ms = 0U;
        for (int i = 0; i < 50; ++i) {
            d += 0.5f;
            ms += 5U;
            route_update_pose(&p, gray_classify(0x18, true, 0.0f),
                              d, 0.0f, ms, 345.0f, 110.0f + d);
        }
        for (int i = 0; i < 8 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.05f;
            ms += 5U;
            route_update_pose(&p, gray_classify(0x19, true, 0.0f),
                              d, 0.0f, ms, 345.0f, 110.0f + d);
        }
        CHECK(p.state == ROUTE_EXECUTING);
        CHECK(p.hexagon.state == HEXAGON_ENTERING);
        NEAR(p.hexagon.speed_cm_s, 42.0f, 1e-3f);

        /* Advance through ENTERING until the 30-deg entry vertex pivot begins. */
        int guard = 0;
        while (p.hexagon.state == HEXAGON_ENTERING && ++guard < 120) {
            d += 0.5f;
            ms += 5U;
            route_update_pose(&p, gray_classify(0x00, true, 0.0f),
                              d, 0.0f, ms, 345.0f, 110.0f + d);
        }
        CHECK(p.hexagon.state == HEXAGON_FOLLOWING);
        CHECK(p.hexagon.turning);
        NEAR(p.hexagon.speed_cm_s, 42.0f, 1e-3f);
    }
}
#endif

int main(void)
{
    test_planner_entry_speed_limits();
    test_entry_wheel_speed_gate();
    test_controller_pivot_and_approach_speeds();
#if POSE_NAV_ENABLED
    test_pose_bar_hold_arc_and_hexagon();
#endif
    printf("test_turn_speed_unlock: %u checks passed (invert=%d imu=%d pose=%d)\n",
           checks, GRAY_INVERT_ENABLED, MPU6050_ENABLED, POSE_NAV_ENABLED);
    return 0;
}
