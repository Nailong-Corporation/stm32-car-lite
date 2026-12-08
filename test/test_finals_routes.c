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
    assert(route_count == 37U);
    /* Step 31 (v140_top -> U0, 94.70 cm) opens cleanly before the U0 sharp fork (150 deg). */
    {
        float gate_31_cm = route[31].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
        assert(gate_31_cm >= 50.0f && gate_31_cm <= 65.0f);
    }
    /* All 16 9-grid steps (rows 10..25) must use small-radius rolling arcs cleanly;
     * rows 3 & 5 use INS HEXAGON_R (R=11.5 cm) for the U-step dashed shortcut (with rows 2 & 4
     * keeping rolling arcs active before them), row 32 uses INS HEXAGON_R (R=28.5 cm), and
     * row 34 uses CUSTOM_TURN_R rolling arc (R=14.0 cm); all other rows keep arc_radius_cm == 0.0f. */
    for (size_t i = 0U; i < route_count; ++i) {
        if (i >= 10U && i <= 25U) {
            assert(route[i].corner_arc_enabled);
            assert(fabsf(route[i].arc_radius_cm - CORNER_ARC_GRID_RADIUS_CM) < 1e-4f);
            assert(fabsf(route_step_arc_radius_cm(&route[i]) - CORNER_ARC_GRID_RADIUS_CM) < 1e-4f);
            RouteStep window[3] = { route[i], route[i + 1U], route[route_count - 1U] };
            RoutePlanner sub;
            route_init(&sub, window, 3U, NULL, NULL);
            assert(sub.valid);
            assert(route_uses_corner_arc(&sub));
            assert(sub.arc_disabled_reason == CORNER_ARC_ENABLED_OK);
            assert(fabsf(route_arc_radius_cm(&sub) - CORNER_ARC_GRID_RADIUS_CM) < 1e-4f);
        } else if (i == 2U || i == 4U) {
            assert(route[i].corner_arc_enabled);
            assert(route[i].arc_radius_cm == 0.0f);
            RouteStep window[3] = { route[i], route[i + 1U], route[route_count - 1U] };
            RoutePlanner sub;
            route_init(&sub, window, 3U, NULL, NULL);
            assert(sub.valid);
            assert(route_uses_corner_arc(&sub));
            assert(sub.arc_disabled_reason == CORNER_ARC_ENABLED_OK);
            assert(fabsf(route_arc_radius_cm(&sub) - CORNER_ARC_RADIUS_CM) < 1e-4f);
        } else if (i == 3U || i == 5U) {
            assert(route[i].action == HEXAGON && !route[i].corner_arc_enabled);
            assert(fabsf(route_step_hexagon_radius_cm(&route[i]) - 11.5f) < 1e-4f);
            RouteStep window[2] = { route[i], route[route_count - 1U] };
            RoutePlanner sub;
            route_init(&sub, window, 2U, NULL, NULL);
            assert(sub.valid && route_is_ins_hexagon_arc(&sub));
        } else if (i == 32U) {
            assert(route[i].action == HEXAGON && !route[i].corner_arc_enabled);
            assert(fabsf(route_step_hexagon_radius_cm(&route[i]) - 28.5f) < 1e-4f);
        } else if (i == 34U) {
            assert(route[i].action == CUSTOM_TURN && route[i].corner_arc_enabled);
            assert(fabsf(route_step_arc_radius_cm(&route[i]) - 14.0f) < 1e-4f);
        } else {
            assert(route[i].arc_radius_cm == 0.0f);
            assert(fabsf(route_step_arc_radius_cm(&route[i]) - CORNER_ARC_RADIUS_CM) < 1e-4f);
        }
    }
#if ROUTE_SCHEME_SELECT >= 4
    assert(fabsf(ROUTE_START_HEADING_RAD - 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 121.7934f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == RIGHT);
    assert(route[0].angle_deg < 0.0f);
    assert(route[2].action == LEFT && route[2].corner_arc_enabled);
    assert(route[3].action == HEXAGON && route[3].angle_deg == 90.0f);
    assert(route[4].action == RIGHT && route[4].corner_arc_enabled);
    assert(route[5].action == HEXAGON && route[5].angle_deg == -90.0f);
    assert(route[31].angle_deg == -150.0f && !route[31].corner_arc_enabled);
    assert(route[32].action == HEXAGON && route[32].angle_deg == 120.0f &&
           route[32].turn_speed <= 95.0f);
    assert(route[33].angle_deg == -6.0f && !route[33].corner_arc_enabled &&
           route[33].segment_length_cm <= 24.0f);
    assert(route[34].angle_deg == -72.0f && route[34].corner_arc_enabled &&
           route[34].segment_length_cm <= 50.0f);
    assert(route[35].angle_deg == -72.0f && !route[35].corner_arc_enabled);
#else
    assert(fabsf(ROUTE_START_HEADING_RAD + 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 158.2066f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == LEFT);
    assert(route[0].angle_deg > 0.0f);
    assert(route[2].action == RIGHT && route[2].corner_arc_enabled);
    assert(route[3].action == HEXAGON && route[3].angle_deg == -90.0f);
    assert(route[4].action == LEFT && route[4].corner_arc_enabled);
    assert(route[5].action == HEXAGON && route[5].angle_deg == 90.0f);
    assert(route[31].angle_deg == 150.0f && !route[31].corner_arc_enabled);
    assert(route[32].action == HEXAGON && route[32].angle_deg == -120.0f &&
           route[32].turn_speed <= 95.0f);
    assert(route[33].angle_deg == 6.0f && !route[33].corner_arc_enabled &&
           route[33].segment_length_cm <= 24.0f);
    assert(route[34].angle_deg == 72.0f && route[34].corner_arc_enabled &&
           route[34].segment_length_cm <= 50.0f);
    assert(route[35].angle_deg == 72.0f && !route[35].corner_arc_enabled);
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
static void test_figure8_center_small_turn(void)
{
    const float angles[2] = { -10.0f, 10.0f };
    for (int k = 0; k < 2; ++k) {
        const float dir = angles[k] > 0.0f ? 1.0f : -1.0f;
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(105.0f, 45, 45.0f, angles[k], false, 10.0f),
            ROUTE_STOP(72.0f, 45, 45.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && !route_uses_corner_arc(&p));
        /* Small-angle turn must keep at least target + JUNCTION_WRONG_WAY_RAD overshoot margin. */
        float target_rad = fabsf(angles[k]) * PI_F / 180.0f;
        assert(route_turn_threshold_rad(&p, JUNCTION_TURN_MAX_RAD) >=
               target_rad + JUNCTION_WRONG_WAY_RAD - 1e-4f);

        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);
        uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
        uint16_t full_mask = (uint16_t)GRAY_MASK_ALL;
        float d = 90.0f;
        uint32_t now = 200U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(full_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.turn_approaching);
        /* Advance through 10 cm approach then pivot to 12 deg (+4 deg clearing overshoot). */
        float h = 0.0f;
        for (int i = 0; i < 120 && p.state != ROUTE_CLEARING; ++i) {
            d += 0.2f;
            now += 2U;
            if (!p.turn_approaching) h += dir * 0.02f;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, h, now, d, 0.0f);
            assert(p.failure == ROUTE_FAILURE_NONE);
        }
        assert(p.state == ROUTE_CLEARING);
        /* Slight 4 deg overshoot during clearing must NOT trigger ROUTE_FAILURE_TURN_LIMIT. */
        h += dir * (4.0f * PI_F / 180.0f);
        for (int i = 0; i < 40 && p.index == 0U; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, h, now, d, 0.0f);
            assert(p.failure == ROUTE_FAILURE_NONE);
        }
        assert(p.index == 1U && p.state == ROUTE_FOLLOW);
    }
}
static void test_nine_grid_offcenter_junctions(void)
{
#if GRAY_CHANNEL_COUNT == 16U
    const Action actions[2] = { RIGHT, LEFT };
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps_r[] = {
            ROUTE_PIVOT_RIGHT(26.0f, 45, 45.0f, 7.5f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        const RouteStep steps_l[] = {
            ROUTE_PIVOT_LEFT(26.0f, 45, 45.0f, 7.5f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        const RouteStep *steps = (k == 0) ? steps_r : steps_l;
        /* Case 1: Off-center 6-bit outer L/T branch after lateral drift (no recent_center, smooth latched). */
        {
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, 40.0f, 40.0f);
            float d = 10.0f;
            uint32_t now = 100U;
            /* Simulate post-pivot lateral drift toward the turn side (latching smooth_edge_sides, no center). */
            uint16_t drift1 = (k == 0) ? 0x0C00U : 0x0030U;
            uint16_t drift2 = (k == 0) ? 0x1800U : 0x0018U;
            uint16_t drift3 = (k == 0) ? 0x3800U : 0x001CU; /* 3-bit single tape on outer side: must NOT trigger */
            for (int i = 0; i < 4; ++i) {
                d += 0.2f; now += 2U;
                uint16_t m = (i == 0) ? drift1 : (i == 1 ? drift2 : drift3);
                route_update_pose(&p, gray_classify(m, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            assert(p.state == ROUTE_FOLLOW && p.junctions_seen == 0U);
            /* Now hit 6-bit outer L/T corner (bits 10..15 or 0..5, not touching center bits 6..9). */
            uint16_t outer_branch = (k == 0) ? 0xFC00U : 0x003FU;
            for (int i = 0; i < 5 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.1f; now += 2U;
                route_update_pose(&p, gray_classify(outer_branch, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        }
        /* Case 2: 7-bit off-center T-junction (recent_center == false). */
        {
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, 40.0f, 40.0f);
            float d = 12.0f;
            uint32_t now = 100U;
            uint16_t branch7 = (k == 0) ? 0xFE00U : 0x007FU;
            for (int i = 0; i < 5 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.1f; now += 2U;
                route_update_pose(&p, gray_classify(branch7, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        }
        /* Case 3: 1-channel ADC split crossing (region_count == 2, white_count >= 6, recent_center == false). */
        {
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, 40.0f, 40.0f);
            float d = 12.0f;
            uint32_t now = 100U;
            /* Center bits 7..8 + gap at bit 9 + right bits 10..13 (6 bits, 2 regions). */
            uint16_t split_cross = (k == 0) ? 0x3D80U : 0x01BCU;
            for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.1f; now += 2U;
                route_update_pose(&p, gray_classify(split_cross, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        }
        /* Case 4: 16-ch X-crossing with 2 ADC channel dips (region_count == 3, white_count >= 10)
         * must confirm in 2 frames as strong CENTER_BRANCH instead of returning NONE. */
        {
            RoutePlanner p;
            route_init(&p, steps, 2U, NULL, NULL);
            route_start(&p, 0.0f, 0U);
            route_set_speed(&p, 40.0f, 40.0f);
            float d = 12.0f;
            uint32_t now = 100U;
            /* 14 of 16 channels white, 2 non-adjacent dips at bits 3 and 12 -> 3 regions. */
            uint16_t glitch_cross = 0xEFF7U;
            for (int i = 0; i < 3 && p.state != ROUTE_EXECUTING; ++i) {
                d += 0.1f; now += 2U;
                route_update_pose(&p, gray_classify(glitch_cross, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
            assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        }
        (void)actions;
    }
#endif
}
static void test_sharp_bend_line_end_trigger(void)
{
    const float angles[2] = { 72.0f, -72.0f };
    uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(26.0f, 45, 45.0f, angles[k], false, 7.5f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && !route_uses_corner_arc(&p));
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);
        /* Pure GRAY_NONE with no recent line must NEVER blind-turn even past gate. */
        float d = 12.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 6; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);
        /* Track slightly off-center line on opposite side (|pos| > 2.0, so have_approach_center stays false!)
         * up to L5 vertex, then cross sharp tip into GRAY_NONE: must STILL trigger (no REJECT_HISTORY). */
        uint16_t offcenter_mask = (k == 0)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x0018U : 0x06U)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x1800U : 0x60U);
        for (int i = 0; i < 4; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(offcenter_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW && !p.have_approach_center && p.capture_line_seen);
        for (int i = 0; i < 4 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        (void)center_mask;
    }
}
static void test_ins_straight_push(void)
{
    const float angles[2] = { 58.0f, -58.0f };
    uint16_t full_mask = (uint16_t)GRAY_MASK_ALL;
    uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(48.0f, 45, 45.0f, angles[k], false, 24.0f),
            ROUTE_STOP(700.0f, 200, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && route_is_ins_straight_push(&p));
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);
        /* Before crossing into blank gap: even past gate (d >= 25 cm), staying on L5->L4 or
         * the figure-8 short bar (full_mask / center_mask) must NOT prematurely trigger. */
        float d = 0.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 70; ++i) {
            d += 0.4f; now += 2U;
            uint16_t m = (i < 50) ? center_mask : full_mask;
            route_update_pose(&p, gray_classify(m, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW && p.bar_hold_state == ROUTE_BAR_HOLD_NONE);
        }
        /* Cross into blank gap between figure-8 short bar and long return straight. */
        for (int i = 0; i < 4; ++i) {
            d += 0.4f; now += 2U;
            route_update_pose(&p, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }
        /* After blank gap & past gate: hitting long return straight (>=2 bits, 2 frames) triggers,
         * and turn_approach_cm advances the axle 15 cm onto the long straight before ±58° pivot. */
        for (int i = 0; i < 4 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        assert(fabsf(p.turn_approach_cm - 15.0f) < 1e-3f);
    }
}
static void test_45deg_start_no_early_bend_trigger(void)
{
    const float angles[2] = { 45.0f, -45.0f };
    uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(45.0f, 90, 45.0f, angles[k], false, 4.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && !route_uses_corner_arc(&p));
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 40.0f, 40.0f);

        float d = 22.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);

        /* Before sensor reaches vertex (d < 45 - 17 = 28 cm): even strong wobble must NOT early-turn. */
        uint16_t strong_side = (angles[k] > 0.0f)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x3000U : 0x60U)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x000CU : 0x06U);
        for (int i = 0; i < 6; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(strong_side, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }

        /* Past d >= 28 cm: mild ~2.3 pos wobble or brief GRAY_NONE must NOT false-trigger 45° bend. */
        d = 28.5f;
        for (int i = 0; i < 4; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        uint16_t mild_side = (angles[k] > 0.0f)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x0600U : 0x30U)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x0060U : 0x0CU);
        for (int i = 0; i < 6; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(mild_side, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }
        for (int i = 0; i < 4; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }

        /* True 45° corner deflection (|pos| >= 3.0) past d >= 28 cm triggers cleanly. */
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(strong_side, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
    }
}
static void test_ins_hexagon_arc_roundabout(void)
{
    /* Invalid HEXAGON radius (<= WHEEL_TRACK_CM/2) must be rejected by route_init. */
    {
        const RouteStep bad[] = {
            ROUTE_HEXAGON_R(1.0f, 115, 105.0f, -120.0f, 0.0f, 5.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, bad, 2U, NULL, NULL);
        assert(!p.valid && p.failure == ROUTE_FAILURE_INVALID);
    }

    /* Valid INS HEXAGON_R (-120 deg / +120 deg, R=28.5 cm) enters immediately at d >= segment_length
     * without requiring gray junction evidence, anchors with R=28.5 cm, and exits cleanly. */
    const float angles[2] = { -120.0f, 120.0f };
    for (int k = 0; k < 2; ++k) {
        const float dir = angles[k] > 0.0f ? 1.0f : -1.0f;
        const float R = 28.5f;
        const float target = fabsf(angles[k]) * PI_F / 180.0f;
        const RouteStep steps[] = {
            ROUTE_HEXAGON_R(1.0f, 115, 105.0f, angles[k], 0.0f, R),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid && route_is_ins_hexagon_arc(&p));
        assert(fabsf(route_step_hexagon_radius_cm(&steps[0]) - R) < 1e-4f);
        p.start_x_cm = 0.0f;
        p.start_y_cm = 0.0f;
        p.start_heading_rad = 0.0f;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 60.0f, 60.0f);

        /* Below 1.0 cm trigger: stays ROUTE_FOLLOW even with GRAY_NONE. */
        route_update_pose(&p, gray_classify(0U, false, 0.0f), 0.5f, 0.0f, 2U, 0.5f, 0.0f);
        assert(p.state == ROUTE_FOLLOW);

        /* Reach 1.0 cm trigger: immediately enters ROUTE_EXECUTING -> HEXAGON_ENTERING -> HEXAGON_FOLLOWING. */
        route_update_pose(&p, gray_classify(0U, false, 0.0f), 1.0f, 0.0f, 4U, 1.0f, 0.0f);
        assert(p.state == ROUTE_EXECUTING && p.hexagon.state == HEXAGON_ENTERING);
        route_update_pose(&p, gray_classify(0U, false, 0.0f), 1.2f, 0.0f, 6U, 1.2f, 0.0f);
        assert(p.state == ROUTE_EXECUTING && p.hexagon.state == HEXAGON_FOLLOWING);

        /* Sweep circular arc of radius R = 28.5 cm over 120 deg -> reaches ROUTE_CLEARING. */
        float d = 1.2f;
        uint32_t now = 6U;
        const float cx = p.hexagon.center_x_cm;
        const float cy = p.hexagon.center_y_cm;
        const float a0 = p.hexagon.last_alpha_rad;
        const int nsteps = 120;
        const float dphi = (target + 0.03f) / (float)nsteps;
        for (int i = 1; i <= nsteps && p.state == ROUTE_EXECUTING; ++i) {
            float phi = dphi * (float)i;
            d += R * dphi;
            now += 2U;
            float ax = cx + R * cosf(a0 + dir * phi);
            float ay = cy + R * sinf(a0 + dir * phi);
            route_update_pose(&p, gray_classify(0U, false, 0.0f), d, dir * phi, now, ax, ay);
        }
        assert(p.state == ROUTE_CLEARING && p.hexagon.state == HEXAGON_DONE);
        assert(p.failure == ROUTE_FAILURE_NONE);
    }
}

static void test_u_step_dashed_shortcut_support(void)
{
    /* 1) corner_arc_check must allow an INS HEXAGON_R successor with a short roll trigger,
     *    while still rejecting an ordinary short gray-triggered next leg. */
    {
        const RouteStep ok_steps[] = {
            ROUTE_ARC_RIGHT(22.0f, 105, 55.0f),
            ROUTE_HEXAGON_R(7.5f, 65, 60.0f, -90.0f, 0.0f, 11.5f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, ok_steps, 3U, NULL, NULL);
        assert(p.valid && route_uses_corner_arc(&p));
        assert(p.arc_disabled_reason == CORNER_ARC_ENABLED_OK);

        const RouteStep short_gray_steps[] = {
            ROUTE_ARC_RIGHT(22.0f, 105, 55.0f),
            ROUTE_ARC_LEFT(10.0f, 65, 55.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p2;
        route_init(&p2, short_gray_steps, 3U, NULL, NULL);
        assert(p2.valid && !route_uses_corner_arc(&p2));
        assert(p2.arc_disabled_reason == CORNER_ARC_DISABLED_NEXT_LEG);
    }

#if GRAY_CHANNEL_COUNT == 16
    /* 2) 16-ch dense one-sided dashed T-junction promotion (LEFT & RIGHT) and zebra rejection. */
    const RouteStep left_steps[] = {
        ROUTE_ARC_LEFT(44.0f, 120, 60.0f),
        ROUTE_STOP(60.0f, 80, 50.0f),
    };
    const RouteStep right_steps[] = {
        ROUTE_ARC_RIGHT(44.0f, 120, 60.0f),
        ROUTE_STOP(60.0f, 80, 50.0f),
    };
    const RouteStep *step_sets[2] = { left_steps, right_steps };
    const uint16_t dash_masks[2] = { 0x01DBU, 0xDB80U }; /* 3 regions, >=2 target outer bits, far opp clear */
    for (int k = 0; k < 2; ++k) {
        RoutePlanner p;
        route_init(&p, step_sets[k], 2U, NULL, NULL);
        assert(p.valid);
        p.start_x_cm = 0.0f;
        p.start_y_cm = 0.0f;
        p.start_heading_rad = 0.0f;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 50.0f, 50.0f);

        float d = 22.0f;
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);

        /* Symmetric two-sided zebra/parallel pattern (0x6186: 3 regions, 6 white bits, both outer
         * bands lit) must NOT trigger dashed_branch because far_opp_mask is non-zero. */
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(0x6186U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);

        /* Re-establish center and present dense one-sided dashed T-junction -> enters ROUTE_EXECUTING. */
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(dash_masks[k], true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING);
    }
#endif
}

static void test_sharp_120deg_no_early_straight_wobble(void)
{
    /* Regression: on ±120° sharp CUSTOM_TURN (e.g. step 8 Apex -> B), once the segment gate
     * opens, a slightly off-center single straight line (16-ch: 5 bits, e.g. bits 3..7 = 0x00F8U
     * or bits 8..12 = 0x1F00U; 8-ch: 3 bits) must NOT be promoted to JUNCTION_EVIDENCE_CENTER_BRANCH
     * and trigger an early turn. A real sharp vertex (>=6 bits wide branch or 2-region fork)
     * must still confirm cleanly. */
    const float angles[2] = { -120.0f, 120.0f };
    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(66.0f, 165, 60.0f, angles[k], false, 8.0f),
            ROUTE_STOP(120.0f, 160, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid);
        p.start_x_cm = 0.0f;
        p.start_y_cm = 0.0f;
        p.start_heading_rad = 0.0f;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 55.0f, 55.0f);

        uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
        uint16_t wobble_5bit = (angles[k] < 0.0f)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x00F8U : 0x1CU)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x1F00U : 0x38U);
        uint16_t true_branch = (angles[k] < 0.0f)
            ? ((GRAY_CHANNEL_COUNT == 16U) ? 0x00FCU : 0x1EU)
            : ((GRAY_CHANNEL_COUNT == 16U) ? 0x3F00U : 0x78U);

        /* Advance past gate (d = 45.0 >= 66 - 23 = 43.0 cm) on clean center line. */
        float d = 45.0f;
        uint32_t now = 200U;
        for (int i = 0; i < 4; ++i) {
            d += 0.12f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }

        /* Slightly off-center 5-bit straight line must NOT early-trigger ±120° turn. */
        for (int i = 0; i < 6; ++i) {
            d += 0.12f; now += 2U;
            route_update_pose(&p, gray_classify(wobble_5bit, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }

        /* Re-establish center then present true >=6-bit sharp vertex branch -> enters ROUTE_EXECUTING. */
        for (int i = 0; i < 4; ++i) {
            d += 0.12f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.12f; now += 2U;
            route_update_pose(&p, gray_classify(true_branch, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.turn_approaching && p.failure == ROUTE_FAILURE_NONE);
    }
}
#endif

int main(void)
{
    check_selected_scheme_table();
#if ROUTE_SCHEME_SELECT == 1
    test_72deg_bend_gate_confirm();
    test_180deg_unwrapped_pivot();
    test_figure8_center_small_turn();
    test_nine_grid_offcenter_junctions();
    test_sharp_bend_line_end_trigger();
    test_ins_straight_push();
    test_45deg_start_no_early_bend_trigger();
    test_ins_hexagon_arc_roundabout();
    test_u_step_dashed_shortcut_support();
    test_sharp_120deg_no_early_straight_wobble();
#endif
    printf("PASS finals_routes (scheme=%d side=%d grid=%d steps=%zu)\n",
           ROUTE_SCHEME_SELECT, ROUTE_TRACK_SIDE, ROUTE_GRID_MODE, route_count);
    return 0;
}
