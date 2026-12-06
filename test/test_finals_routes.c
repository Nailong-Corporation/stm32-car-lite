#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI_F 3.14159265359f

static void check_selected_scheme_table(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    assert(p.valid && p.failure == ROUTE_FAILURE_NONE);
    assert(route_count >= 1U && route_count <= ROUTE_MAX_STEPS);
    assert(route[route_count - 1U].action == STOP);
#if ROUTE_SCHEME_SELECT == 0
    assert(route_count == 1U);
#elif ROUTE_SCHEME_SELECT >= 1 && ROUTE_SCHEME_SELECT <= 6
    assert(route_count == 34U);
    /* Step 31 (v140_top -> U0, 94.70 cm) opens cleanly before the U0 sharp fork (150 deg). */
    {
        float gate_31_cm = route[31].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
        assert(gate_31_cm >= 50.0f && gate_31_cm <= 65.0f);
    }
#if ROUTE_SCHEME_SELECT >= 4
    assert(fabsf(ROUTE_START_HEADING_RAD - 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 121.7934f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == RIGHT);
    assert(route[0].angle_deg < 0.0f);
    assert(route[31].angle_deg == -150.0f && !route[31].corner_arc_enabled);
    assert(route[32].angle_deg == -58.0f && !route[32].corner_arc_enabled);
#else
    assert(fabsf(ROUTE_START_HEADING_RAD + 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 158.2066f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == LEFT);
    assert(route[0].angle_deg > 0.0f);
    assert(route[31].angle_deg == 150.0f && !route[31].corner_arc_enabled);
    assert(route[32].angle_deg == 58.0f && !route[32].corner_arc_enabled);
#endif
#endif
}

#if ROUTE_SCHEME_SELECT == 1
static void test_72deg_bend_gate_confirm(void)
{
    const float angles[2] = { 72.0f, -72.0f };
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(45.0f, 90, 55.0f, angles[k], true, 0.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && route_uses_corner_arc(&p));
        p.start_x_cm = 0.0f;
        p.start_y_cm = 0.0f;
        p.start_heading_rad = 0.0f;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 45.0f, 45.0f);

        float d = 24.0f;
        uint32_t now = 100U;
        uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
        uint16_t side_mask = (angles[k] > 0.0f)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x3000U : 0x60U)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x000CU : 0x06U);
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(side_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING);
        assert(route_uses_corner_arc(&p));
    }
}

static void test_180deg_unwrapped_pivot(void)
{
    const float angles[2] = { 180.0f, -180.0f };
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    const float cm_per_count = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                               ODOMETRY_DISTANCE_SCALE;

    for (int k = 0; k < 2; ++k) {
        const float dir = angles[k] > 0.0f ? 1.0f : -1.0f;
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(25.3f, 75, 45.0f, angles[k], false, 2.0f),
            ROUTE_STOP(200.0f, 120, 50.0f),
        };
        LineFollow f;
        line_follow_init(&f, cal, steps, 2U, NULL, NULL);
        assert(f.route.valid);
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;

        uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
        uint16_t full_mask = (uint16_t)GRAY_MASK_ALL;
        EncoderCounts counts = { 30000U, 30000U };
        uint32_t now = 0U;
        for (unsigned i = 0; i < 4U; ++i) {
            now += CONTROL_PERIOD_MS;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(center_mask, true, 0.0f),
                                              counts, now, 0.002f, i == 3U,
                                              HEADING_SAMPLE_OK, 0.0f);
        }
        assert(f.state == LINE_TRACKING);

        /* Trigger step 0 with slight jitter opposite to turn direction so target-h > pi */
        float h = -dir * 0.02f;
        float vl = 20.0f, vr = 20.0f, al = 0.0f, ar = 0.0f;
        bool saw_executing = false;
        bool reached_clearing = false;
        for (int step = 0; step < 3000; ++step) {
            float dt = 0.002f;
            now += CONTROL_PERIOD_MS;
            float alpha = dt / (0.025f + dt);
            vl += alpha * (f.left_target_cm_s - vl);
            vr += alpha * (f.right_target_cm_s - vr);
            al += vl * dt;
            ar += vr * dt;
            counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int)lroundf(al / cm_per_count));
            counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int)lroundf(ar / cm_per_count));
            float omega = ((vl - vr) / WHEEL_TRACK_CM) * ODOMETRY_HEADING_SCALE;
            h += omega * dt;
            uint16_t m = (f.odometry.distance_cm >= 10.0f && !saw_executing) ? full_mask : center_mask;
            line_follow_set_imu_yaw_rate(&f, true, omega);
            line_follow_update_heading_sample(&f, gray_classify(m, true, 0.0f),
                                              counts, now, dt, false,
                                              HEADING_SAMPLE_OK, h);
            assert(f.state != LINE_STOPPED);
            assert(f.route.failure == ROUTE_FAILURE_NONE);
            if (f.route.state == ROUTE_EXECUTING && !f.route.turn_approaching) {
                saw_executing = true;
                /* Must command turn in requested direction even when initial |target-h| > pi */
                if (fabsf(h) < 0.2f) {
                    assert(dir * (f.left_target_cm_s - f.right_target_cm_s) > 0.0f);
                }
            }
            if (saw_executing && (f.route.state == ROUTE_CLEARING || f.route.index >= 1U)) {
                reached_clearing = true;
                break;
            }
        }
        assert(saw_executing && reached_clearing);
        assert(fabsf(h * dir - PI_F) < 0.15f);
    }
}
#endif

int main(void)
{
    check_selected_scheme_table();
#if ROUTE_SCHEME_SELECT == 1
    test_72deg_bend_gate_confirm();
    test_180deg_unwrapped_pivot();
#endif
    printf("PASS finals_routes (scheme=%d side=%d grid=%d steps=%zu)\n",
           ROUTE_SCHEME_SELECT, ROUTE_TRACK_SIDE, ROUTE_GRID_MODE, route_count);
    return 0;
}
