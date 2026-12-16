#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI_F 3.14159265359f

#if ROUTE_SCHEME_SELECT != 0
/* First pivot DAP: the car was yawed 0.089 rad away from the turn.
 * Keep both speed gates at 100 and require fresh tape for pivot two. */
static void test_start_chamfer_handoff(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    const float sign = route[0].angle_deg > 0 ? 1 : -1;
    const float h = -sign * 0.089f;
    const float target = sign * PI_F * 0.25f;
    GrayObservation center = gray_classify(0x0180U, true, 0);
    GrayObservation edge = gray_classify(sign > 0 ? 0xC000U : 3U, true, 0);
    GrayObservation gap = gray_classify(0, true, 0);
    assert(route_planning_entry_speed_limit(&p) == 100);
    route_set_speed(&p, 100, 100);
    for (unsigned i = 1; i <= 5; ++i)
        route_update_pose(&p, i < 4 ? center : edge, 53.3f + i * 0.2f, h, 2*i, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.turn_approaching);
    assert(fabsf(route_turn_exit_heading_rad(&p) - target) < 0.001f);
    assert(fabsf(p.action_start_heading - h) < 0.001f);
    route_update_pose(&p, gap, 54.9f, h, 16, 0, 0);
    route_update_pose(&p, gap, 69.25f, target, 300, 0, 0);
    assert(p.state == ROUTE_CLEARING);
    RoutePlanner no_line = p;
    for (unsigned i = 1; i <= 25; ++i)
        route_update_pose(&no_line, gap, 69.25f + 0.2f*i, target, 300+2*i, 0, 0);
    assert(no_line.index == 1 && no_line.state == ROUTE_FOLLOW);
    route_update_pose(&p, edge, 69.75f, target, 306, 0, 0);
    assert(p.index == 1 && p.state == ROUTE_FOLLOW && !p.candidate_count);
    assert(route_entry_speed_limit(&p) == 100);
    route_update_pose(&p, edge, 69.95f, target, 308, 0, 0);
    assert(p.state == ROUTE_CANDIDATE);
    route_set_speed(&p, 101, 100);
    route_update_pose(&p, edge, 70.15f, target, 310, 0, 0);
    assert(p.state == ROUTE_BRAKING);
    route_set_speed(&p, 100, 100);
    route_update_pose(&p, edge, 70.35f, target, 312, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.turn_approaching);
    assert(fabsf(route_turn_exit_heading_rad(&p) - 2 * target) < 0.001f);
}

#if ROUTE_SCHEME_SELECT >= 4
/* B·138 DAP 第 3 步到角为 0x1c00，下一段始终没有居中历史。
 * 顶点不在末帧记录内，以下分叉、合并及干扰序列为合成输入。 */
static void test_b_triangle_offset_apex(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 4;
    p.post_turn_slow = true;
    route_set_speed(&p, 96, 95);
    GrayObservation line = gray_classify(0x1C00U, true, 0);
    GrayObservation split = gray_classify(0xDC00U, true, line.position);
    GrayObservation wide = gray_classify(0xFC00U, true, line.position);
    assert(line.position > JUNCTION_CENTER_LIMIT);
    assert(split.region_count == 2 && !(split.line_mask & GRAY_CENTER_MASK));
    for (unsigned i = 1; i <= 120; ++i) {
        /* Too early for the apex, then an offset straight through the gate. */
        route_update_pose(&p, i >= 30 && i <= 40 ? split : line, 0.16f*i, 0, 2*i, 0, 0);
        assert(p.state == ROUTE_FOLLOW);
    }
    assert(!p.have_approach_center && p.capture_line_seen);
    const uint16_t noise[] = {0, 0x1C00U, 0x7C00U, 0x003FU, 0x003BU, 0x8400U};
    for (size_t n = 0; n < sizeof noise / sizeof noise[0]; ++n) {
        RoutePlanner q = p;
        for (unsigned i = 1; i <= 8; ++i)
            route_update_pose(&q, gray_classify(noise[n], true, line.position),
                              19.2f + 0.16f*i, 0, 240 + 2*i, 0, 0);
        assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    }
    RoutePlanner early = p;
    early.origin_cm = 6;
    for (unsigned i = 1; i <= 5; ++i)
        route_update_pose(&early, split, 19.2f + 0.16f*i, 0, 240 + 2*i, 0, 0);
    assert(early.state == ROUTE_FOLLOW && !early.junctions_seen);

    for (size_t n = 0; n < sizeof noise / sizeof noise[0]; ++n) {
        RoutePlanner interrupted = p;
        for (unsigned i = 1; i <= 3; ++i)
            route_update_pose(&interrupted, split, 19.2f + 0.16f*i, 0, 240 + 2*i, 0, 0);
        assert(interrupted.state == ROUTE_CANDIDATE);
        route_update_pose(&interrupted, gray_classify(noise[n], true, line.position),
                          19.84f, 0, 248, 0, 0);
        assert(interrupted.state == ROUTE_FOLLOW && !interrupted.candidate_count);
    }
    RoutePlanner stalled = p;
    for (unsigned i = 1; i <= 5; ++i)
        route_update_pose(&stalled, wide, 19.3f, 0, 240 + 2*i, 0, 0);
    assert(stalled.state == ROUTE_CANDIDATE);
    route_update_pose(&stalled, wide, 19.6f, 0, 300, 0, 0);
    assert(stalled.state == ROUTE_FOLLOW && !stalled.candidate_count);

    route_update_pose(&p, split, 19.36f, 0, 242, 0, 0);
    assert(p.state == ROUTE_CANDIDATE && p.candidate_sides == 2U);
    route_update_pose(&p, split, 19.52f, 0, 244, 0, 0);
    route_update_pose(&p, wide, 19.68f, 0, 246, 0, 0);
    assert(p.state == ROUTE_CANDIDATE);
    route_update_pose(&p, wide, 19.84f, 0, 248, 0, 0);
    assert(p.state == ROUTE_BRAKING && p.junctions_seen == 1);
    route_set_speed(&p, 95, 95);
    route_update_pose(&p, line, 20, 0, 250, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.turn_approaching);
    assert(fabsf(p.turn_approach_origin_cm - 19.84f) < 0.001f);
    assert(p.turn_approach_cm == 5.5f);
    assert(fabsf(route_turn_target_rad(&p) - 2 * PI_F / 3) < 0.001f);
    assert(p.last_confirmed_kind == JUNCTION_EVIDENCE_OFFSET_APEX);
    assert(p.apex_mask_by_cm[19] == 0xFC00U);
    route_start(&p, 0, 0);
    assert(!p.apex_mask_by_cm[19] && !p.apex_line_samples);
}
#endif

/* DAP step 27 -> 28: no tape at the 2 cm handoff, heading already on axis,
 * axle 3.91 cm outside. Use an exit-aligned frame for both track mirrors. */
static void test_dashed_exit_gap(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow f;
    line_follow_init(&f, cal, route, route_count, NULL, NULL);
    f.route.start_x_cm = f.route.start_y_cm = f.route.start_heading_rad = 0;
    EncoderCounts counts = {30000U, 30000U};
    GrayObservation center = gray_classify(0x0180U, true, 0);
    GrayObservation gap = gray_classify(0U, true, 0);
    for (unsigned i = 1; i <= 5; ++i)
        line_follow_update_heading_sample(&f, center, counts, i * 2, 0.002f,
                                          i == 5, HEADING_SAMPLE_OK, 0);
    assert(f.state == LINE_TRACKING);
    float sign = route[27].action == LEFT ? -1.0f : 1.0f;
    f.route.index = 27;
    f.route.state = ROUTE_CLEARING;
    f.route.entry_heading = -sign * 0.5f * PI_F;
    f.route.phase_ms = 10;
    f.route.clear_cm = 0;
    f.route.arc_just_exited = f.route.arc_anchor_valid = true;
    f.route.arc_exit_speed_cm_s = route[27].turn_speed;
    f.route.arc_anchor_x_cm = f.route.arc_anchor_y_cm = 0;
    f.route.post_turn_slow = f.route.line_exit_confirmed = true;
    f.route.line_exit_heading_rad = f.post_turn_heading_rad = 0;
    f.odometry.distance_cm = ROUTE_CLEAR_POSE_CM + 0.1f;
    f.odometry.y_cm = -sign * 3.91f;
    f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    line_follow_update_heading_sample(&f, gap, counts, 12, 0.002f, false, HEADING_SAMPLE_OK, 0);
    assert(f.route.index == 28 && f.route.state == ROUTE_FOLLOW);
    assert(f.state == LINE_GAP_HOLD && f.route.arc_just_exited);
    assert(f.route.arc_anchor_valid && sign * f.outer_omega_ref_rad_s > 0.8f);
    assert(sign * (f.left_target_cm_s - f.right_target_cm_s) > 0);
    LineFollow lost = f;
    lost.odometry.distance_cm = lost.abnormal_origin_cm + POSE_BOUNDED_LOSS_CM + 0.1f;
    line_follow_update_heading_sample(&lost, gap, counts, 14, 0.002f, false, HEADING_SAMPLE_OK, 0);
    assert(lost.state == LINE_STOPPED && lost.stop_reason == LINE_STOP_LOST);
    for (unsigned t = 14; t <= 26; t += 2)
        line_follow_update_heading_sample(&f, center, counts, t, 0.002f, false, HEADING_SAMPLE_OK, 0);
    assert(f.state == LINE_TRACKING && !f.route.arc_just_exited);
    assert(!f.route.arc_anchor_valid);
}
#endif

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
    assert(route_count == 33U);
    /* Step 28 (v140_top -> U0, 94.70 cm) opens cleanly before the U0 sharp fork (150 deg). */
    {
        float gate_28_cm = route[28].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
        assert(gate_28_cm >= 50.0f && gate_28_cm <= 65.0f);
    }
    /* Row 2 is the high-speed straight sprint across the 60 cm U-step gap;
     * all 16 9-grid steps (rows 7..22) use small-radius rolling arcs cleanly;
     * rows 25..27 use R=14.0 cm no-brake 90-degree keep-side rolling arcs (cruise==turn);
     * rows 29..30 use dual INS HEXAGON_R (R=28.5 cm) to fly through the figure-8 without gray junctions;
     * row 31 uses ins_straight_push (34 cm / gate 19 cm) to re-anchor onto ret_R->ret_L;
     * all other rows keep arc_radius_cm == 0.0f. */
    assert(route[0].turn_speed == 100 && route[1].turn_speed == 100);
    for (size_t i = 3U; i <= 5U; ++i) assert(route[i].turn_speed == 95);
    /* A missed the exit after the first left pivot. B handed off 2.8 cm right of center.
     * Include braking travel and check the measured-speed gate on both rows. */
    assert(route[4].turn_approach_cm == 5.5f);
    for (size_t row = 3U; row <= 5U; row += 2U) {
        float approach = (row == 3U && ROUTE_SCHEME_SELECT >= 4) ? 2.5f : 0.5f;
        assert(route[row].turn_approach_cm == approach);
        assert(route[row].angle_deg == (ROUTE_SCHEME_SELECT >= 4 ? 120.0f : -120.0f));
        RoutePlanner sharp;
        route_init(&sharp, route, route_count, NULL, NULL);
        route_start(&sharp, 0.0f, 0U);
        sharp.index = row;
        sharp.state = ROUTE_BRAKING;
        sharp.phase_ms = 100U;
        sharp.entry_cm = 50.0f;
        GrayObservation center = gray_classify(0x0180U, true, 0.0f);
        route_set_speed(&sharp, 96.0f, 95.0f);
        route_update_pose(&sharp, center, 50.1f, 0, 102U, 50.1f, 0);
        assert(sharp.state == ROUTE_BRAKING);
        route_set_speed(&sharp, 95.0f, 95.0f);
        route_update_pose(&sharp, center, 50.2f, 0, 104U, 50.2f, 0);
        assert(sharp.state == ROUTE_EXECUTING && sharp.turn_approaching);
        route_update_pose(&sharp, center, 49.9f + approach, 0, 106U, 49.9f + approach, 0);
        assert(sharp.turn_approaching);
        route_update_pose(&sharp, center, 50.0f + approach, 0, 108U, 50.0f + approach, 0);
        assert(!sharp.turn_approaching && sharp.state == ROUTE_EXECUTING);
        float target = route[row].angle_deg * PI_F / 180.0f;
        GrayObservation gap = gray_classify(0U, true, 0.0f);
        route_update_pose(&sharp, gap, 70, target * 0.99f, 510U, 51, 18);
        assert(sharp.state == ROUTE_EXECUTING);
        route_update_pose(&sharp, gap, 70.1f, target, 514U, 51, 18);
        assert(sharp.state == ROUTE_CLEARING);
    }
    /* B-138 DAP: no confirmed return tape. Replay both mirrors at 80 cm/s.
     * A short bar before 19 cm must not arm the exit. A missed tape must
     * start the pivot near the calibrated 27.3 + 7 cm, not beyond 42 cm. */
    {
        RoutePlanner missed;
        route_init(&missed, &route[31], 2, NULL, NULL);
        route_start(&missed, 0, 0);
        route_set_speed(&missed, 80, 80);
        for (unsigned i = 1; i <= 225; ++i) {
            float d = 0.16f * i;
            uint16_t mask = d >= 13 && d < 16 ? 0xFFFFU : 0U;
            route_update_pose(&missed, gray_classify(mask, true, 0), d, 0, 2*i, d, 0);
            if (d < 19) assert(missed.ins_gap_samples == 0);
            if (d < 34) assert(missed.state == ROUTE_FOLLOW);
            if (missed.state == ROUTE_EXECUTING && !missed.turn_approaching) break;
        }
        assert(missed.state == ROUTE_EXECUTING && !missed.turn_approaching);
        assert(missed.ins_mask_by_cm[14] == 0xFFFFU && missed.ins_mask_by_cm[27] == 0);
        assert(missed.ins_trigger_by_distance && missed.ins_trigger_mask == 0);
        assert(missed.ins_trigger_gap_samples == LINE_CONFIRM_SAMPLES);
        assert(missed.entry_cm >= 34.5f && missed.entry_cm < 35.0f);
    }
    /* The confirmed line position must survive coasting across the distance limit. */
    {
        RoutePlanner exit;
        route_init(&exit, &route[31], 2, NULL, NULL);
        route_start(&exit, 0, 0);
        route_set_speed(&exit, 96, 96);
        GrayObservation edge = gray_classify(0x0007U, true, 0);
        GrayObservation line = gray_classify(0x03C0U, true, 0);
        for (unsigned i = 1; i <= 3; ++i)
            route_update_pose(&exit, edge, 32.0f + 0.2f*i, 0, 2*i, 0, 0);
        route_update_pose(&exit, line, 32.8f, 0, 8, 0, 0);
        route_update_pose(&exit, line, 33.0f, 0, 10, 0, 0);
        assert(exit.state == ROUTE_BRAKING);
        route_set_speed(&exit, 78, 78);
        route_update_pose(&exit, line, 34.2f, 0, 26, 0, 0);
        assert(exit.state == ROUTE_EXECUTING && exit.turn_approach_origin_cm == 33.0f);
        assert(exit.turn_approach_cm == 7.0f);
        assert(!exit.ins_trigger_by_distance && exit.ins_trigger_progress_cm == 33.0f);
        assert(exit.ins_trigger_mask == line.line_mask && exit.ins_trigger_gap_samples == 3);
        route_start(&exit, 0, 30);
        assert(exit.ins_mask_by_cm[32] == 0);
        assert(exit.ins_trigger_progress_cm == 0 && exit.ins_trigger_mask == 0);
        route_set_speed(&exit, 78, 78);
        route_update_pose(&exit, gray_classify(0, true, 0), 34.1f, 0, 32, 0, 0);
        assert(exit.state == ROUTE_EXECUTING && exit.ins_trigger_by_distance);
        assert(exit.turn_approach_cm == 0.5f && exit.ins_trigger_mask == 0);
    }
    assert(route[6].turn_speed == 100 && route[23].turn_speed == 90);
    assert(route[24].turn_speed == 90 && route[28].turn_speed == 95);
    for (size_t i = 0U; i < route_count; ++i) {
        if (i == 2U) {
            assert(route[i].action == STRAIGHT && !route[i].corner_arc_enabled);
            assert(route[i].cruise_speed == 240 && fabsf(route[i].turn_speed - 240.0f) < 1e-4f);
            assert(route[i].arc_radius_cm == 0.0f);
        } else if (i >= 7U && i <= 22U) {
            assert(route[i].turn_speed == 55 && route[i].cruise_speed == (route[i].segment_length_cm == 58 ? 185 : 55));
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
        } else if (i >= 25U && i <= 27U) {
            assert((route[i].action == LEFT || route[i].action == RIGHT) &&
                   route[i].corner_arc_enabled);
            assert(route[i].turn_speed == (i == 27U ? 105 : 120));
            assert(fabsf(route[i].arc_radius_cm - 14.0f) < 1e-4f);
            assert(fabsf(route[i].turn_speed - (float)route[i].cruise_speed) < 1e-4f);
            assert(route[i].angle_deg == -1.0f || route[i].angle_deg == 1.0f);
        } else if (i == 29U || i == 30U) {
            assert(route[i].action == HEXAGON && !route[i].corner_arc_enabled);
            assert(fabsf(route_step_hexagon_radius_cm(&route[i]) - 28.5f) < 1e-4f);
            assert(fabsf(route[i].turn_speed - (float)route[i].cruise_speed) < 1e-4f);
        } else if (i == route_count - 1U) {
            assert(route[i].action == STOP && !route[i].corner_arc_enabled);
            assert(route[i].cruise_speed == 240 && fabsf(route[i].turn_speed - 240.0f) < 1e-4f);
            assert(route[i].turn_approach_cm > 0.0f);
            assert(route[i].arc_radius_cm == 0.0f);
        } else {
            assert(route[i].arc_radius_cm == 0.0f);
            assert(fabsf(route_step_arc_radius_cm(&route[i]) - CORNER_ARC_RADIUS_CM) < 1e-4f);
        }
    }
    assert(fabsf(route[24].turn_speed - (float)route[24].cruise_speed) < 1e-4f);
#if ROUTE_SCHEME_SELECT >= 4
    assert(fabsf(ROUTE_START_HEADING_RAD - 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 121.7934f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == RIGHT);
    assert(route[0].angle_deg < 0.0f);
    assert(route[2].action == STRAIGHT && !route[2].corner_arc_enabled);
    assert(route[3].action == CUSTOM_TURN && route[3].angle_deg == 120.0f);
    assert(route[28].angle_deg == -150.0f && !route[28].corner_arc_enabled);
    assert(route[29].action == HEXAGON && route[29].angle_deg == 120.0f &&
           route[29].turn_speed == 150.0f);
    assert(route[30].action == HEXAGON && route[30].angle_deg == -90.0f &&
           route[30].segment_length_cm == 30.0f &&
           route[30].turn_speed == 150.0f);
    assert(route[31].angle_deg == -60.0f && !route[31].corner_arc_enabled &&
           route[31].turn_approach_cm >= 20.0f &&
           route[31].segment_length_cm == 34.0f && route[31].turn_speed == 80.0f);
#else
    assert(fabsf(ROUTE_START_HEADING_RAD + 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 158.2066f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == LEFT);
    assert(route[0].angle_deg > 0.0f);
    assert(route[2].action == STRAIGHT && !route[2].corner_arc_enabled);
    assert(route[3].action == CUSTOM_TURN && route[3].angle_deg == -120.0f);
    assert(route[28].angle_deg == 150.0f && !route[28].corner_arc_enabled);
    assert(route[29].action == HEXAGON && route[29].angle_deg == -120.0f &&
           route[29].turn_speed == 150.0f);
    assert(route[30].action == HEXAGON && route[30].angle_deg == 90.0f &&
           route[30].segment_length_cm == 30.0f &&
           route[30].turn_speed == 150.0f);
    assert(route[31].angle_deg == 60.0f && !route[31].corner_arc_enabled &&
           route[31].turn_approach_cm >= 20.0f &&
           route[31].segment_length_cm == 34.0f && route[31].turn_speed == 80.0f);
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
         * and turn_approach_cm advances 7 cm before ±58° pivot so the pivot sweep lands on the straight. */
        for (int i = 0; i < 4 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        assert(fabsf(p.turn_approach_cm - 7.0f) < 1e-3f);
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
    /* 2) 16-ch side-dashed straight interference rejection (Rows 25/26 opposite-side & Row 27 same-side):
     *    Parallel dashes separated by >=2 dark bits must NOT false-trigger LEFT/RIGHT 90° turns
     *    even after the segment gate opens; real solid L-corners and 1-bit dropout T-bars still confirm. */
    const RouteStep left_steps[] = {
        ROUTE_ARC_LEFT(82.0f, 235, 65.0f),
        ROUTE_STOP(145.0f, 240, 65.0f),
    };
    const RouteStep right_steps[] = {
        ROUTE_ARC_RIGHT(145.0f, 240, 65.0f),
        ROUTE_STOP(81.0f, 195, 65.0f),
    };
    const RouteStep *step_sets[2] = { left_steps, right_steps };
    const float gate_d[2] = { 62.0f, 125.0f };
    /* 2-region parallel side dashes:
     *   - right side (Track A): center 0x0180 + right dash 0x7000 (5 bits) & 0x03C0 + 0xF000 (8 bits, 2-bit gap)
     *   - left side  (Track B): center 0x0180 + left  dash 0x000E (5 bits) & 0x03C0 + 0x000F (8 bits, 2-bit gap) */
    const uint16_t dash_patterns[4] = { 0x7180U, 0xF3C0U, 0x018EU, 0x03CFU };
    const uint16_t real_corner[2] = { 0x01FFU, 0xFF80U };
    for (int k = 0; k < 2; ++k) {
        RoutePlanner p;
        route_init(&p, step_sets[k], 2U, NULL, NULL);
        assert(p.valid);
        p.start_x_cm = 0.0f;
        p.start_y_cm = 0.0f;
        p.start_heading_rad = 0.0f;
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 55.0f, 55.0f);

        float d = gate_d[k];
        uint32_t now = 100U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_FOLLOW);

        /* Both opposite-side and same-side parallel dashes (with >=2-bit gap) must be ignored. */
        for (int pat = 0; pat < 4; ++pat) {
            for (int i = 0; i < 6; ++i) {
                d += 0.2f;
                now += 2U;
                route_update_pose(&p, gray_classify(dash_patterns[pat], true, 0.0f), d, 0.0f, now, d, 0.0f);
                assert(p.state == ROUTE_FOLLOW);
            }
            for (int i = 0; i < 3; ++i) {
                d += 0.2f;
                now += 2U;
                route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            }
        }

        /* Opposite-side single-region solid branch must also NOT trigger target turn. */
        uint16_t opp_corner = real_corner[1 - k];
        for (int i = 0; i < 6; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(opp_corner, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(p.state == ROUTE_FOLLOW);
        }

        /* Re-establish center and present real target-side solid 90° L-corner -> enters ROUTE_EXECUTING. */
        for (int i = 0; i < 4; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        for (int i = 0; i < 6 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f;
            now += 2U;
            route_update_pose(&p, gray_classify(real_corner[k], true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING);
    }

    /* 3) Closed-loop tracking: intermittent side dashes during ROUTE_FOLLOW must stay LINE_TRACKING
     *    (never dropping into LINE_GAP_HOLD / AMBIGUOUS_SPEED_CM_S) and never trigger LINE_STOP_LOST. */
    {
        const OdometryCalibration cal = {
            LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
            LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
            ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
        };
        const float cm_per_count = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                                   ODOMETRY_DISTANCE_SCALE;
        const RouteStep steps[] = {
            ROUTE_ARC_LEFT_KEEP(82.0f, 235, 65.0f, -1),
            ROUTE_STOP(145.0f, 240, 65.0f),
        };
        LineFollow f;
        line_follow_init(&f, cal, steps, 2U, NULL, NULL);
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;
        EncoderCounts counts = { 30000U, 30000U };
        uint32_t now = 0U;
        for (unsigned i = 0; i < 4U; ++i) {
            now += CONTROL_PERIOD_MS;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(0x0180U, true, 0.0f),
                                              counts, now, 0.002f, i == 3U,
                                              HEADING_SAMPLE_OK, 0.0f);
        }
        assert(f.state == LINE_TRACKING);
        float al = 0.0f, ar = 0.0f;
        for (int step = 0; step < 120; ++step) {
            now += CONTROL_PERIOD_MS;
            al += 120.0f * 0.002f;
            ar += 120.0f * 0.002f;
            counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int)lroundf(al / cm_per_count));
            counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int)lroundf(ar / cm_per_count));
            /* Alternate clean center, separated right dash (0x7180), and merged wide right dash (0x1F80). */
            uint16_t m = (step % 12 < 4) ? 0x0180U : ((step % 12 < 8) ? 0x7180U : 0x1F80U);
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(m, f.have_reliable, f.reliable_position),
                                              counts, now, 0.002f, false,
                                              HEADING_SAMPLE_OK, 0.0f);
            assert(f.state == LINE_TRACKING);
            assert(f.route.state == ROUTE_FOLLOW);
            assert(f.route.junctions_seen == 0U);
            assert(f.route.failure == ROUTE_FAILURE_NONE);
            /* Must NEVER be pulled right toward the right-side dash (reliable_position stays <= 0.5). */
            assert(f.reliable_position <= 0.5f);
        }
    }

    /* 4) Same-side dash Row 27 (Track A: RIGHT with keep_side=-1; Track B: LEFT with keep_side=+1):
     *    even a 10-bit bridged solid+dash mask (0xFFC0 / 0x03FF, observed on real hardware) must NOT
     *    false-trigger early inside the gate window; only real end-of-line GRAY_NONE past probe offset
     *    (130 - 17 = 113 cm) triggers the 90° arc turn cleanly. */
    {
        const RouteStep steps_a[] = {
            ROUTE_ARC_RIGHT_KEEP(130.0f, 240, 65.0f, -1),
            ROUTE_STOP(81.0f, 195, 65.0f),
        };
        RoutePlanner p;
        route_init(&p, steps_a, 2U, NULL, NULL);
        assert(p.valid && route_side_dash_keep_dir(&p) == -1);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 55.0f, 55.0f);
        float d = 107.5f;
        uint32_t now = 200U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        /* Merged 7..11-bit dashes (including real-hardware bridged 0xFFC0 = 65472) must ALL be
         * rejected inside the gate window so the car cannot turn early on a dashed square. */
        const uint16_t false_dashes_a[5] = { 0x3F80U, 0xFF00U, 0xF780U, 0xFFC0U, 0xFFE0U };
        for (int f_idx = 0; f_idx < 5; ++f_idx) {
            for (int i = 0; i < 6; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&p, gray_classify(false_dashes_a[f_idx], true, 0.0f), d, 0.0f, now, d, 0.0f);
                assert(p.state == ROUTE_FOLLOW);
            }
        }
        /* Real end-of-line GRAY_NONE past probe offset (130 - 17 = 113 cm) triggers RIGHT cleanly. */
        d = 114.0f;
        for (int i = 0; i < 4 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&p, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);

        /* Track B mirror: LEFT with keep_side=+1 rejects bridged 10-bit left dash (0x03FF) and
         * triggers LEFT cleanly on GRAY_NONE past probe offset. */
        const RouteStep steps_b[] = {
            ROUTE_ARC_LEFT_KEEP(130.0f, 240, 65.0f, 1),
            ROUTE_STOP(81.0f, 195, 65.0f),
        };
        RoutePlanner pb;
        route_init(&pb, steps_b, 2U, NULL, NULL);
        assert(pb.valid && route_side_dash_keep_dir(&pb) == 1);
        route_start(&pb, 0.0f, 0U);
        route_set_speed(&pb, 55.0f, 55.0f);
        d = 107.5f; now = 200U;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&pb, gray_classify(0x0180U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        const uint16_t false_dashes_b[4] = { 0x01FCU, 0x00FFU, 0x03FFU, 0x07FFU };
        for (int f_idx = 0; f_idx < 4; ++f_idx) {
            for (int i = 0; i < 6; ++i) {
                d += 0.2f; now += 2U;
                route_update_pose(&pb, gray_classify(false_dashes_b[f_idx], true, 0.0f), d, 0.0f, now, d, 0.0f);
                assert(pb.state == ROUTE_FOLLOW);
            }
        }
        /* GRAY_NONE before probe offset (d < 113 cm) must NOT trigger early. */
        d = 110.0f;
        for (int i = 0; i < 4; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&pb, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
            assert(pb.state == ROUTE_FOLLOW);
        }
        d = 114.0f;
        for (int i = 0; i < 4 && pb.state != ROUTE_EXECUTING; ++i) {
            d += 0.2f; now += 2U;
            route_update_pose(&pb, gray_classify(0U, true, 0.0f), d, 0.0f, now, d, 0.0f);
        }
        assert(pb.state == ROUTE_EXECUTING && pb.failure == ROUTE_FAILURE_NONE);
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

static void test_u_step_straight_gap_sprint(void)
{
    /* Verify ROUTE_STRAIGHT(22, 240, 240) crosses the 60 cm U-step blank gap without
     * losing line or slowing down to HOLD_SPEED_CM_S, holds pose (heading + lateral anchor),
     * ignores the far L-branch, and recaptures even a slightly off-center narrow line.
     * Tests both entry modes: k=0 L-branch at step_L_top; k=1 direct GRAY_NONE gap entry. */
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    const float cm_per_count = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                               ODOMETRY_DISTANCE_SCALE;
    const uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
    const uint16_t l_branch_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0xFF80U : 0xF8U;
    const uint16_t offcenter_narrow = (GRAY_CHANNEL_COUNT == 16U) ? 0x1800U : 0x60U;

    for (int k = 0; k < 2; ++k) {
        const RouteStep steps[] = {
            ROUTE_STRAIGHT_GAP(22.0f, 240, 240.0f, 50.0f),
            ROUTE_STOP(128.0f, 240, 60.0f),
        };
        LineFollow f;
        line_follow_init(&f, cal, steps, 2U, NULL, NULL);
        assert(f.route.valid);
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;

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

        float vl = 140.0f, vr = 140.0f, al = 0.0f, ar = 0.0f, h = 0.0f;
        bool saw_gap_executing = false;
        float min_gap_target = 999.0f;
        float max_gap_target = 0.0f;
        bool handed_off = false;
        for (int step = 0; step < 800; ++step) {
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

            float d = f.odometry.distance_cm;
            uint16_t m;
            if (d < 10.0f) {
                m = center_mask;
            } else if (k == 0 && d < 12.5f) {
                m = l_branch_mask;
            } else if (d < 72.5f) {
                m = 0U; /* 60 cm blank gap */
            } else if (d < 75.0f) {
                m = l_branch_mask; /* far corner step_R_top */
            } else {
                m = offcenter_narrow; /* recaptured line slightly off-center */
            }
            line_follow_set_imu_yaw_rate(&f, true, omega);
            line_follow_update_heading_sample(&f, gray_classify(m, true, 0.0f),
                                              counts, now, dt, false,
                                              HEADING_SAMPLE_OK, h);
            assert(f.state != LINE_STOPPED);
            assert(f.route.failure == ROUTE_FAILURE_NONE);
            if (d >= 15.0f && d <= 70.0f) {
                assert(f.route.state == ROUTE_EXECUTING);
                saw_gap_executing = true;
                float mean_t = 0.5f * (f.left_target_cm_s + f.right_target_cm_s);
                if (mean_t < min_gap_target) min_gap_target = mean_t;
                if (mean_t > max_gap_target) max_gap_target = mean_t;
            }
            if (f.route.index >= 1U) {
                handed_off = true;
                break;
            }
        }
        assert(saw_gap_executing && handed_off);
        /* Must never slow down to HOLD_SPEED_CM_S during the 60 cm blank gap. */
        assert(min_gap_target > HOLD_SPEED_CM_S + 20.0f);
        assert(max_gap_target >= 220.0f);
        assert(fabsf(h) < 0.05f);
    }
}
static void test_final_straight_sprint_stop_on_loss(void)
{
    /* Verify ROUTE_STOP_SPRINT(680, 240):
     * 1. Runs at full 240 cm/s all the way across the finish T-bar without braking
     *    or dropping to AMBIGUOUS_SPEED_CM_S / HOLD_SPEED_CM_S;
     * 2. Ignores a brief (<5 cm) post-gate floor seam;
     * 3. Ignores the finish T-bar (0xFFFF) and stops cleanly with ROUTE_FINISHED /
     *    LINE_STOP_ROUTE_COMPLETE only after crossing the finish line and losing the line;
     * 4. Still stops with LINE_STOP_LOST if derailed before the finish gate. */
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    const float cm_per_count = (PI_F * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                               ODOMETRY_DISTANCE_SCALE;
    const uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
    const RouteStep steps[] = {
        ROUTE_STOP_SPRINT(680.00f, 240),
    };

    /* Case 1: Full-speed sprint across finish T-bar, brief seam ignored, stop on lost line. */
    {
        LineFollow f;
        line_follow_init(&f, cal, steps, 1U, NULL, NULL);
        assert(f.route.valid && route_is_stop_sprint(&f.route));
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;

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

        float vl = 240.0f, vr = 240.0f, al = 0.0f, ar = 0.0f;
        bool saw_tbar = false;
        float min_late_target = 999.0f;
        float finish_dist = 0.0f;
        for (int step = 0; step < 2500; ++step) {
            float dt = 0.002f;
            now += CONTROL_PERIOD_MS;
            float alpha = dt / (0.020f + dt);
            vl += alpha * (f.left_target_cm_s - vl);
            vr += alpha * (f.right_target_cm_s - vr);
            al += vl * dt;
            ar += vr * dt;
            counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int)lroundf(al / cm_per_count));
            counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int)lroundf(ar / cm_per_count));

            float d = f.odometry.distance_cm;
            uint16_t m;
            if (d >= 665.0f && d < 667.0f) {
                m = 0U; /* brief 2 cm floor seam after gate (657 cm) must not trigger stop */
            } else if (d >= 700.0f && d < 703.0f) {
                m = GRAY_MASK_ALL; /* finish T-bar: must blast through at full speed */
                saw_tbar = true;
            } else if (d >= 703.0f) {
                m = 0U; /* past finish line: line lost */
            } else {
                m = center_mask;
            }

            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(m, true, 0.0f),
                                              counts, now, dt, false,
                                              HEADING_SAMPLE_OK, 0.0f);
            if (f.state == LINE_STOPPED) {
                finish_dist = d;
                break;
            }
            assert(!f.braking_active);
            if (d >= 600.0f) {
                float mean_t = 0.5f * (f.left_target_cm_s + f.right_target_cm_s);
                if (mean_t < min_late_target) min_late_target = mean_t;
            }
        }
        assert(saw_tbar);
        assert(f.state == LINE_STOPPED);
        assert(f.route.state == ROUTE_FINISHED);
        assert(f.stop_reason == LINE_STOP_ROUTE_COMPLETE);
        assert(finish_dist >= 708.0f && finish_dist < 712.0f);
        assert(min_late_target >= 235.0f);
    }

    /* Case 2: Early derailment before finish gate still stops with LINE_STOP_LOST. */
    {
        LineFollow f;
        line_follow_init(&f, cal, steps, 1U, NULL, NULL);
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;

        EncoderCounts counts = { 30000U, 30000U };
        uint32_t now = 0U;
        for (unsigned i = 0; i < 4U; ++i) {
            now += CONTROL_PERIOD_MS;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(center_mask, true, 0.0f),
                                              counts, now, 0.002f, i == 3U,
                                              HEADING_SAMPLE_OK, 0.0f);
        }
        float vl = 240.0f, vr = 240.0f, al = 0.0f, ar = 0.0f;
        for (int step = 0; step < 1200; ++step) {
            float dt = 0.002f;
            now += CONTROL_PERIOD_MS;
            float alpha = dt / (0.020f + dt);
            vl += alpha * (f.left_target_cm_s - vl);
            vr += alpha * (f.right_target_cm_s - vr);
            al += vl * dt;
            ar += vr * dt;
            counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int)lroundf(al / cm_per_count));
            counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int)lroundf(ar / cm_per_count));

            float d = f.odometry.distance_cm;
            uint16_t m = (d >= 300.0f) ? 0U : center_mask;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(m, true, 0.0f),
                                              counts, now, dt, false,
                                              HEADING_SAMPLE_OK, 0.0f);
            if (f.state == LINE_STOPPED) break;
        }
        assert(f.state == LINE_STOPPED);
        assert(f.stop_reason == LINE_STOP_LOST);
        assert(f.route.state != ROUTE_FINISHED);
    }
}

static void test_sharp_120deg_pivot_accuracy_and_exit_heading(void)
{
    /* Regression (2026-12-09 DAP repro on Track B Step 5 +120° Apex->B):
     * 1) Acute (>90 deg) pivots tighten exit tolerance to 0.008 rad (0.46 deg) so
     *    they do not exit early at err = 0.015 rad while keeping <=90 deg pivot
     *    settle dynamics untouched (preventing 45 deg overshoot before straight gap).
     * 2) On exit, line_exit_heading_rad locks the exact target heading
     *    (entry_heading + target) instead of the undershot exit sample h, so
     *    ROUTE_CLEARING finishes the final fraction of a degree forward rather
     *    than pulling backward. */
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    const float angles[2] = { 120.0f, -120.0f };
    for (int k = 0; k < 2; ++k) {
        const float sign = angles[k] > 0.0f ? 1.0f : -1.0f;
        const float target_rad = angles[k] * (float)M_PI / 180.0f;
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(66.0f, 165, 60.0f, angles[k], false, 8.0f),
            ROUTE_STOP(120.0f, 160, 50.0f),
        };
        uint16_t center_mask = (GRAY_CHANNEL_COUNT == 16U) ? 0x0180U : 0x18U;
        LineFollow f;
        line_follow_init(&f, cal, steps, 2U, NULL, NULL);
        f.route.start_x_cm = 0.0f;
        f.route.start_y_cm = 0.0f;
        f.route.start_heading_rad = 0.0f;
        EncoderCounts counts = { 30000U, 30000U };
        uint32_t now = 0U;
        for (unsigned i = 0; i < 4U; ++i) {
            now += CONTROL_PERIOD_MS;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(center_mask, true, 0.0f),
                                              counts, now, 0.002f, i == 3U,
                                              HEADING_SAMPLE_OK, 0.0f);
        }
        assert(f.state == LINE_TRACKING && f.heading_source == HEADING_IMU);

        /* Place directly into active pivot (post-approach, steady outer wheel at 60 cm/s). */
        f.route.state = ROUTE_EXECUTING;
        f.route.turn_approaching = false;
        f.route.entry_heading = 0.0f;
        f.route.action_start_heading = 0.0f;
        f.route.phase_ms = now;
        f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
        f.left_target_cm_s = (sign > 0.0f) ? 60.0f : 0.0f;
        f.right_target_cm_s = (sign > 0.0f) ? 0.0f : 60.0f;
        f.odometry.left_speed_cm_s = f.left_target_cm_s;
        f.odometry.right_speed_cm_s = f.right_target_cm_s;

        /* At err = 0.50 rad (~29 deg remaining), >90 deg acute pivot must still hold tight
         * inner wheel = 0 (settle band capped at 0.30 rad, preventing 8.5 cm wide outer arc). */
        now += CONTROL_PERIOD_MS;
        float h_mid = target_rad - sign * 0.50f;
        line_follow_set_imu_yaw_rate(&f, true, sign * 4.8f);
        line_follow_update_heading_sample(&f, gray_classify(0U, true, 0.0f),
                                          counts, now, 0.002f, false,
                                          HEADING_SAMPLE_OK, h_mid);
        assert(f.route.state == ROUTE_EXECUTING);
        float inner_mid = (sign > 0.0f) ? f.right_target_cm_s : f.left_target_cm_s;
        assert(inner_mid < 0.05f);

        /* At err = 0.015 rad (0.86 deg, previously exited early under 0.02 rad tol):
         * must stay in ROUTE_EXECUTING until within 0.008 rad. */
        now += CONTROL_PERIOD_MS;
        float h_almost = target_rad - sign * 0.015f;
        line_follow_set_imu_yaw_rate(&f, true, sign * 0.5f);
        line_follow_update_heading_sample(&f, gray_classify(0U, true, 0.0f),
                                          counts, now, 0.002f, false,
                                          HEADING_SAMPLE_OK, h_almost);
        assert(f.route.state == ROUTE_EXECUTING);

        /* Trigger exit at err = 0.006 rad (within 0.008 rad tol):
         * must enter ROUTE_CLEARING with line_exit_heading_rad == exact target_rad. */
        now += CONTROL_PERIOD_MS;
        float h_exit = target_rad - sign * 0.006f;
        line_follow_set_imu_yaw_rate(&f, true, sign * 0.4f);
        line_follow_update_heading_sample(&f, gray_classify(0U, true, 0.0f),
                                          counts, now, 0.002f, false,
                                          HEADING_SAMPLE_OK, h_exit);
        assert(f.route.state == ROUTE_CLEARING && f.route.line_exit_confirmed);
        assert(fabsf(f.route.line_exit_heading_rad - target_rad) < 1e-5f);
        assert(fabsf(f.hold_heading_rad - target_rad) < 1e-5f);

        /* Following frames in ROUTE_CLEARING at h = target - 0.004 rad with zero yaw rate:
         * once the 500 Hz LADRC observer settles (~20 ms), must steer in +sign direction
         * to close the remaining 0.004 rad, never backward toward the undershot exit sample. */
        float h_clear = target_rad - sign * 0.004f;
        for (int i = 0; i < 12; ++i) {
            now += CONTROL_PERIOD_MS;
            line_follow_set_imu_yaw_rate(&f, true, 0.0f);
            line_follow_update_heading_sample(&f, gray_classify(0U, true, 0.0f),
                                              counts, now, 0.002f, false,
                                              HEADING_SAMPLE_OK, h_clear);
        }
        float steer_diff = (f.left_target_cm_s - f.right_target_cm_s) * sign;
        assert(steer_diff > 0.0f);
    }
}
static void test_grid_exit_45deg_and_ins_gate_guard(void)
{
    /* 1. 45° 滚动圆弧行（如 248 九宫格出口 [23] G(2,3)->D_R）：未见过居中窄线前，
     * 即使 past_probe 且出现残余外侧偏位（pos=-4.2），也不得绕过 history 提前误触发转向。 */
    {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(26.0f, 90, 75.0f, -45.0f, true, 0.0f),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 55.0f, 55.0f);
        GrayObservation off_left = {
            .kind = GRAY_VALID, .line_mask = 0x000EU, .white_count = 3U,
            .region_count = 1U, .position = -5.1f
        };
        for (int i = 0; i < 6; ++i) {
            route_update(&p, off_left, 9.2f + 0.15f * (float)i, 0.0f, (uint32_t)(10 + i * 2));
        }
        assert(p.state == ROUTE_FOLLOW);
    }
    /* 2. ins_straight_push（[32] L5->L4->ret_R）：门禁开启前（d < 54 - 23 = 31 cm）
     * 出现的空白/边缘残余帧不得提前累加 ins_gap_samples，防止过门禁前在八字底边短横线误触发。 */
    {
        const RouteStep steps[] = {
            ROUTE_CUSTOM_TURN(54.0f, 160, 80.0f, 60.0f, false, 24.0f),
            ROUTE_STOP_SPRINT(680.0f, 240),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 75.0f, 75.0f);
        GrayObservation edge = {
            .kind = GRAY_VALID, .line_mask = 0x0007U, .white_count = 3U,
            .region_count = 1U, .position = -5.5f
        };
        for (int i = 0; i < 5; ++i) {
            route_update(&p, edge, 2.0f + 0.2f * (float)i, 0.0f, (uint32_t)(10 + i * 2));
        }
        assert(p.ins_gap_samples == 0U && p.state == ROUTE_FOLLOW);
    }
}

static void test_keep_side_dashed_no_early_turn(void)
{
    const RouteStep steps[] = {
        ROUTE_ARC_RIGHT_KEEP_R(64.0f, 130, 130.0f, 1, 14.0f),
        ROUTE_STOP(60.0f, 80, 50.0f),
    };
    RoutePlanner p;
    route_init(&p, steps, 2U, NULL, NULL);
    route_start(&p, 0.0f, 0U);
    route_set_speed(&p, 130.0f, 130.0f);

    uint32_t now = 0U;
    float d = 0.0f;
    /* Feed clean solid-line tracking frames into the 23 cm lookahead window (d=0..46 cm). */
    GrayObservation solid = gray_classify(0x0380U, true, 0.0f);
    for (int i = 0; i < 92; ++i) {
        now += 2U;
        d += 0.5f;
        route_update(&p, solid, d, 0.0f, now);
    }
    assert(p.state == ROUTE_FOLLOW);

    /* Inside gate_ready (d=46..51 cm): left dashed block + right-center solid line (2-region 0x071E,
     * 1-bit-gap bridged 0x07FE, or mid-bridged 0x1FFC not reaching far-right edge 0xC000) must NOT
     * trigger an early turn. */
    GrayObservation two_reg_dash = gray_classify(0x071EU, true, 0.0f);
    for (int i = 0; i < 6; ++i) {
        now += 2U;
        d += 0.25f;
        route_update(&p, two_reg_dash, d, 0.0f, now);
        assert(p.state == ROUTE_FOLLOW);
    }
    GrayObservation bridged_dash = gray_classify(0x07FEU, true, 0.0f);
    for (int i = 0; i < 6; ++i) {
        now += 2U;
        d += 0.25f;
        route_update(&p, bridged_dash, d, 0.0f, now);
        assert(p.state == ROUTE_FOLLOW);
    }
    GrayObservation mid_bridged_dash = gray_classify(0x1FFCU, true, 0.0f);
    for (int i = 0; i < 6; ++i) {
        now += 2U;
        d += 0.25f;
        route_update(&p, mid_bridged_dash, d, 0.0f, now);
        assert(p.state == ROUTE_FOLLOW);
    }

    /* Real 90-deg right L-corner (either single-region 0xFF00 or 2-region with left dash 0xFF8E)
     * MUST trigger ROUTE_CANDIDATE -> ROUTE_EXECUTING immediately without overshooting. */
    GrayObservation real_right_with_dash = gray_classify(0xFF8EU, true, 0.0f);
    for (int i = 0; i < 6; ++i) {
        now += 2U;
        d += 0.25f;
        route_update(&p, real_right_with_dash, d, 0.0f, now);
    }
    assert(p.state == ROUTE_EXECUTING || p.state == ROUTE_CANDIDATE);
}

static void test_fig8_dual_ins_hexagon_fast_passthrough(void)
{
    /* Exercise the real A-138 table, including the production pivot and sprint. */
    const RouteStep *steps = &route[29];
    RoutePlanner p;
    route_init(&p, steps, 4U, NULL, NULL);
    assert(p.valid);
    p.pose_mode = true;
    p.start_x_cm = 0.0f;
    p.start_y_cm = 0.0f;
    p.start_heading_rad = 0.0f;
    route_start(&p, 0.0f, 0U);

    const float dt = 0.002f;
    uint32_t now = 0U;
    float d = 0.0f, h = 150.0f * PI_F / 180.0f;
    float x = 750.5f, y = 78.6f;

    /* Step 0: 1 cm lead -> -120 deg R=28.5 INS arc at 150 cm/s (with +4 cm/s outer ripple). */
    for (int i = 0; i < 400 && p.index == 0U; ++i) {
        now += 2U;
        float v = 150.0f;
        float omega = (p.state == ROUTE_EXECUTING && p.hexagon.turning) ? -(v / 28.5f) : 0.0f;
        h += omega * dt;
        d += v * dt;
        x += v * dt * cosf(h);
        y += v * dt * sinf(h);
        route_set_speed(&p, 154.0f, 150.0f);
        route_update_pose(&p, gray_classify(0x0000U, true, 0.0f), d, h, now, x, y);
        assert(p.state != ROUTE_BRAKING && p.failure == ROUTE_FAILURE_NONE);
    }
    assert(p.index == 1U);
    assert(route_is_ins_hexagon_arc(&p));

    /* Step 1: 30 cm INS straight through U3 X-crossing (feed full-white, wide branch, and blank) ->
     * must stay in ROUTE_FOLLOW until d - origin >= 30 cm, then enter HEXAGON_R +90 deg without ROUTE_BRAKING. */
    float step1_origin = p.origin_cm;
    bool entered_arc1 = false;
    for (int i = 0; i < 600 && p.index == 1U; ++i) {
        now += 2U;
        float v = 150.0f;
        float omega = (p.state == ROUTE_EXECUTING && p.hexagon.turning) ? (v / 28.5f) : 0.0f;
        h += omega * dt;
        d += v * dt;
        x += v * dt * cosf(h);
        y += v * dt * sinf(h);
        uint16_t mask = (i % 3 == 0) ? 0xFFFFU : ((i % 3 == 1) ? 0xFF00U : 0x0000U);
        route_set_speed(&p, 154.0f, 152.0f);
        route_update_pose(&p, gray_classify(mask, true, 0.0f), d, h, now, x, y);
        assert(p.state != ROUTE_BRAKING && p.failure == ROUTE_FAILURE_NONE);
        if (p.state == ROUTE_EXECUTING) {
            if (!entered_arc1) {
                assert(d - step1_origin >= 29.9f);
                entered_arc1 = true;
            }
        }
    }
    assert(entered_arc1);
    assert(p.index == 2U);
    assert(route_is_ins_straight_push(&p));
    /* Exit heading should be ~120 deg (2.094 rad) and x_max within L5 (802.6 cm). */
    assert(fabsf(h - 120.0f * PI_F / 180.0f) < 0.12f);
    assert(x < 802.6f);

    /* Step 2: ins_straight_push (34 cm, gate=19 cm):
     *   0..18.5 cm: L3->L4 bar (~10 cm) + blank gap before gate must NOT arm ins_gap_samples or trigger.
     *   19..26 cm: blank gap after gate arms ins_gap_samples.
     *   27 cm: ret_R->ret_L white line triggers +60 deg pivot onto 180 deg West. */
    float step2_origin = p.origin_cm;
    for (int i = 0; i < 400 && p.state != ROUTE_EXECUTING; ++i) {
        now += 2U;
        float v = 78.0f;
        d += v * dt;
        float prog = d - step2_origin;
        uint16_t mask = 0x0000U;
        if (prog >= 9.0f && prog <= 12.0f) mask = 0x03C0U;  /* L3->L4 bar before gate */
        else if (prog >= 27.0f) mask = 0x03C0U;             /* ret_R->ret_L return straight */
        route_set_speed(&p, v, v);
        route_update_pose(&p, gray_classify(mask, true, 0.0f), d, h, now, x, y);
        if (prog < 18.5f) {
            assert(p.state == ROUTE_FOLLOW && p.ins_gap_samples == 0U);
        }
    }
    assert(p.state == ROUTE_EXECUTING && p.turn_approaching);
    assert(d - step2_origin >= 26.5f && d - step2_origin <= 29.0f);
    assert(p.turn_approach_cm == 7.0f);
    float trigger = d;
    for (int i = 0; i < 60 && p.turn_approaching; ++i) {
        d += 0.156f;
        now += 2U;
        route_update_pose(&p, gray_classify(0, true, 0), d, h, now, x, y);
    }
    assert(!p.turn_approaching && d - trigger >= 7 && d - trigger < 7.2f);
    for (int i = 0; i < 200 && p.state == ROUTE_EXECUTING; ++i) {
        h += 0.009f;
        d += 0.08f;
        now += 2U;
        route_set_speed(&p, 80, 0);
        route_update_pose(&p, gray_classify(0, true, 0), d, h, now, x, y);
    }
    assert(p.state == ROUTE_CLEARING && fabsf(h - PI_F) < 0.13f);
    for (int i = 0; i < 30 && p.index == 2U; ++i) {
        now += 2U;
        d += 0.12f;
        route_set_speed(&p, 60, 60);
        route_update_pose(&p, gray_classify(0x0180, true, 0), d, h, now, x, y);
    }
    assert(p.index == 3U && p.state == ROUTE_FOLLOW && route_is_stop_sprint(&p));
    assert(!p.post_turn_slow);
    assert(!p.ins_trigger_by_distance && p.ins_trigger_mask == 0x03C0U);
    assert(fabsf(p.ins_trigger_progress_cm - (trigger - step2_origin)) < 0.001f);
}
#endif

int main(void)
{
    check_selected_scheme_table();
#if ROUTE_SCHEME_SELECT != 0
    test_start_chamfer_handoff();
#if ROUTE_SCHEME_SELECT >= 4
    test_b_triangle_offset_apex();
#endif
    test_dashed_exit_gap();
#endif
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
    test_u_step_straight_gap_sprint();
    test_final_straight_sprint_stop_on_loss();
    test_sharp_120deg_pivot_accuracy_and_exit_heading();
    test_grid_exit_45deg_and_ins_gate_guard();
    test_keep_side_dashed_no_early_turn();
    test_fig8_dual_ins_hexagon_fast_passthrough();
#endif
    printf("PASS finals_routes (scheme=%d side=%d grid=%d steps=%zu)\n",
           ROUTE_SCHEME_SELECT, ROUTE_TRACK_SIDE, ROUTE_GRID_MODE, route_count);
    return 0;
}
