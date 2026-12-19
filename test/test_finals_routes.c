#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI_F 3.14159265359f

#if ROUTE_SCHEME_SELECT != 0
/* 在首段斜边用同侧多帧授权。前探头扫过第二折点后无需再次转弯。 */
static void test_start_corner(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    const float sign = route[0].angle_deg > 0 ? 1 : -1;
    const float h = -sign * 0.089f;
    const float target = sign * PI_F * 0.5f;
    GrayObservation center = gray_classify(0x0180U, true, 0);
    GrayObservation edge = gray_classify(sign > 0 ? 0xC000U : 3U, true, 0);
    GrayObservation gap = gray_classify(0, true, 0);
    const float limit = START_CORNER_SPEED_CM_S;
    assert(route_uses_corner_arc(&p));
    assert(route_planning_entry_speed_limit(&p) == limit);
    RoutePlanner blind = p;
    for (unsigned i = 1; i <= 12; ++i) {
        route_update_pose(&blind, i <= 4 ? center : gap, 50 + .2f*i, h, 2*i, 0, 0);
        assert(blind.state == ROUTE_FOLLOW && !blind.junctions_seen);
    }
    route_set_speed(&p, limit + 10, limit + 10);
    for (unsigned i = 1; i <= 5; ++i)
        route_update_pose(&p, i < 4 ? center : edge, 53.3f + i * 0.2f, h, 2*i, 0, 0);
    assert(p.state == ROUTE_BRAKING);
    route_set_speed(&p, limit, limit + .1f);
    route_update_pose(&p, edge, 54.45f, h, 12, 0, 0);
    assert(p.state == ROUTE_BRAKING);
    route_set_speed(&p, limit, limit);
    route_update_pose(&p, edge, 54.6f, h, 14, 0, 0);
    assert(p.state == ROUTE_EXECUTING && !p.turn_approaching && route_uses_corner_arc(&p));
    assert(fabsf(route_turn_exit_heading_rad(&p) - target) < 0.001f);
    assert(fabsf(p.arc_confirm_raw_heading_rad - h) < 0.001f);
    float r = route_arc_radius_cm(&p);
    float lead = START_CORNER_LEAD_CM;
    float d = p.arc_confirm_cm + lead - r;
    route_update_pose(&p, gap, d, 0, 100, 0, -sign*(lead-r));
    assert(p.arc_active);
    d += r * .25f * PI_F;
    route_update_pose(&p, gap, d, target/2, 200, r*.293f, -sign*(lead-.293f*r));
    assert(p.state == ROUTE_EXECUTING && p.index == 0);
    d += r * .25f * PI_F;
    route_update_pose(&p, gap, d, target, 300, r, -sign*lead);
    assert(p.state == ROUTE_CLEARING && p.line_exit_confirmed);
    for (unsigned i = 1; i <= 4; ++i)
        route_update_pose(&p, gap, d + 2 + .2f*i, target + .1f, 300+2*i, r+2+.2f*i, -sign*lead);
    assert(p.index == 1 && p.state == ROUTE_FOLLOW && !p.exit_count);
    for (unsigned i = 1; i <= LINE_CONFIRM_SAMPLES; ++i)
        route_update_pose(&p, gap, d + 3 + .2f*i, target, 308+2*i, r+3+.2f*i, -sign*lead);
    assert(p.index == 2 && p.state == ROUTE_FOLLOW && !p.junctions_seen);
}

/* 两次停车末段实测是窄线 0x0D00 和 0x0078/0x00F8。新增分支为合成输入。 */
static void test_triangle_offset_entry(void)
{
    const uint16_t lanes[] = {0x0D00, 0x00B0, 0x0078, 0x1E00, 0x00F8, 0x1F00};
    for (unsigned k = 0; k < sizeof lanes / sizeof lanes[0]; ++k) {
        RoutePlanner p;
        route_init(&p, route, route_count, NULL, NULL);
        route_start(&p, 0, 0);
        p.index = 3;
        p.origin_cm = 77.2f; /* 实测 U 入口到捕线里程 */
        route_set_speed(&p, 69, 69);
        uint16_t lane = lanes[k], branch = lane & 0xFF00U ? 3U : 0xC000U;
        GrayObservation in = gray_classify(lane, false, 0);
        GrayObservation fork = gray_classify(lane | branch, false, 0);
        for (unsigned i = 1; i <= 3; ++i)
            route_update_pose(&p, in, p.origin_cm + 50 + 0.14f*i, 0, 2*i, 0, 0);
        assert(p.state == ROUTE_EXECUTING && p.triangle_lane_mask == lane);
        assert(p.triangle_x_cm == TRIANGLE_X_FROM_GAP_CM && !p.triangle_x_corrected);
        RoutePlanner noise = p;
        for (unsigned i = 1; i <= 6; ++i)
            route_update_pose(&noise, gray_classify(lane | (branch & 0x8001U), false, 0),
                              145 + 0.14f*i, 0, 6+2*i, 0, 0);
        assert(!noise.triangle_x_corrected);
        for (unsigned i = 1; i <= 4; ++i) {
            route_update_pose(&p, fork, 145 + 0.14f*i, 0, 6+2*i, 0, 0);
            if (i < 4) assert(!p.triangle_x_corrected);
        }
        assert(p.triangle_x_corrected && fabsf(p.triangle_x_cm - 145.56f) < 0.01f);
        assert(p.node_mask_by_cm[4] == (lane | branch));
        for (unsigned i = 1; i <= 5; ++i)
            route_update_pose(&p, fork, 146 + .14f*i, 0, 14+2*i, 0, 0);
        assert(fabsf(p.triangle_x_cm - 145.56f) < 0.01f && !p.hexagon.turning);
        /* 校正只移动 X 基准，各配置按表内距离切入。 */
        float cut = p.triangle_x_cm + (ESC_ENABLED ? 39.5f : (GRAY_MASK_DISABLED ? 38.5f : 38.0f));
        route_update_pose(&p, in, cut - .1f, 0, 440, 0, 0);
        assert(!p.hexagon.turning);
        route_update_pose(&p, in, cut + .1f, 0, 442, 0, 0);
        assert(p.hexagon.turning && p.triangle_exit_valid);
        assert(fabsf(hypotf(p.triangle_exit_x_cm, p.triangle_exit_y_cm) - 27.4f) < .01f);
        route_start(&p, 0, 444);
        assert(!p.triangle_exit_valid);
        assert(!p.node_mask_by_cm[4] && !p.triangle_x_corrected);
    }
}

/* 保持末弧里程、航向和圆心不变，仅改变出口轴。预测向外时提前收紧，
 * 向内时不推向外侧，修正量到半轮距饱和。 */
static void test_return_tangent(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 31;
    p.state = ROUTE_EXECUTING;
    p.return_axis_valid = p.ins_trigger_by_distance = true;
    p.return_dy = 1;
    p.hexagon.state = HEXAGON_FOLLOWING;
    const float dir = route[31].angle_deg > 0 ? 1 : -1;
    float h = route_turn_target_rad(&p) - dir * .4f;
    const float over[] = {-3, 0, 3, 6, 10};
    float baseline = 0;
    for (unsigned i = 0; i < sizeof over / sizeof over[0]; ++i) {
        RoutePlanner q = p;
        q.return_d = -(EIGHT_RETURN_AXIS_CM - 2.4f + over[i]);
        route_update_pose(&q, gray_classify(0, false, 0), 19, h, 2, 0, 0);
        assert(q.state == ROUTE_EXECUTING && q.hexagon.turning);
        if (!i) baseline = q.hexagon.target_heading;
        float expected = .04f * fminf(6, fmaxf(0, over[i]));
        assert(fabsf(dir * (q.hexagon.target_heading - baseline) - expected) < .001f);
    }
}

/* DAP 的末弧触发段距、投影和提前量。按 60° 切线回推下环到角位置，
 * 用合成圆心重现外扩量。两侧均检查实际起弧半径、入口制动和目标航向。 */
static void check_tight_return(float lead, float old_pos, float old_link, float expected)
{
    const float dir = route[31].angle_deg > 0 ? 1 : -1;
    const float proj = old_pos - old_link * .8660254f;
    const float radius = EIGHT_LOWER_RADIUS_CM + lead / EIGHT_RETURN_LEAD_GAIN;
    const float h = dir * PI_F / 2;
    GrayObservation gap = gray_classify(0, false, 0);
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 30;
    p.state = ROUTE_EXECUTING;
    p.hexagon.state = HEXAGON_FOLLOWING;
    p.hexagon.arc_progress_rad = PI_F / 2;
    p.return_axis_valid = true;
    p.return_dy = dir;
    p.return_d = -proj;
    RoutePlanner long_link = p;
    long_link.return_d += 12;
    route_update_pose(&long_link, gap, 50, h, 2, radius, 0);
    assert(long_link.state == ROUTE_CLEARING && long_link.return_cut_cm == 0);
    route_update_pose(&p, gap, 50, h, 2, radius, 0);
    assert(p.state == ROUTE_CLEARING && fabsf(p.return_lead_cm - lead) < .001f);
    assert(p.return_cut_cm == (ESC_ENABLED ? 6 : 0));
    if (!ESC_ENABLED) return;
    route_set_speed(&p, 170, 140);
    for (unsigned i = 1; i <= 24 && p.state != ROUTE_BRAKING; ++i) {
        float d = .2f * i;
        route_update_pose(&p, gap, 50+d, h, 2+2*i, radius, dir*d*.8660254f);
    }
    assert(p.index == 31 && p.state == ROUTE_BRAKING && !p.hexagon.turning);
    assert(fabsf(p.ins_trigger_progress_cm - expected) < .01f);
    assert(p.return_pos >= 150-lead-7.8f && p.return_pos < 137);
    route_set_speed(&p, 145, 140);
    route_update_pose(&p, gap, 54.8f, h, 52, radius, dir*4.2f);
    route_update_pose(&p, gap, 55, h, 54, radius, dir*4.3f);
    assert(p.state == ROUTE_EXECUTING && p.hexagon.turning);
    assert(fabsf(hypotf(p.hexagon.center_x_cm-radius, p.hexagon.center_y_cm-dir*4.3f)-18) < .01f);
    assert(fabsf(route_turn_exit_heading_rad(&p) - h - dir*PI_F/3) < .001f);
    route_start(&p, 0, 56);
    assert(!p.return_cut_cm && !p.return_lead_cm);
}

static void test_tight_return(void)
{
    check_tight_return(6.51771259f, 143.601379f, 11.1958008f, 3.0f);
    check_tight_return(5.63257170f, 139.971115f, 7.56115723f, 3.8f);
}

/* DAP 里程与掩码，补入 2 ms 合成帧，覆盖跨 U 到三角形的连续交棒。 */
static void test_u_split_exit(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 2;
    p.state = ROUTE_EXECUTING;
    p.entry_cm = 91.3469f;
    route_set_speed(&p, 210, 212);
    GrayObservation lane = gray_classify(0x0D00, false, 0);
    for (unsigned i = 1; i <= 3; ++i)
        route_update_pose(&p, gray_classify(0, false, 0), 135+i, 0, 2*i, 0, 0);
    for (unsigned i = 4; i <= 12; ++i) {
        uint16_t mask = i < 7 ? 0x1900 : (i % 2 ? 0x0D00 : 0x0B00);
        route_update_pose(&p, gray_classify(mask, false, 0), 166+.4f*i, 0, 2*i, 0, 0);
        assert(p.state == ROUTE_EXECUTING);
    }
    for (unsigned i = 13; i <= 21; ++i)
        route_update_pose(&p, lane, 166+.4f*i, 0, 2*i, 0, 0);
    assert(p.index == 3 && p.state == ROUTE_FOLLOW && fabsf(p.origin_cm-172) < .01f);
    route_set_speed(&p, 61, 66);
    for (unsigned i = 1; i <= 3; ++i)
        route_update_pose(&p, gray_classify(0x01C0, false, 0), 222+.13f*i, 0, 42+2*i, 0, 0);
    assert(p.state == ROUTE_EXECUTING && fabsf(p.triangle_x_cm-235.7469f) < .01f);
}

static void test_triangle_gates(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    RouteStep invalid[] = {route[5], route[route_count - 1U]};
    RoutePlanner bad;
    route_init(&bad, invalid, 2, NULL, NULL);
    assert(!bad.valid);
    invalid[0] = route[3];
    route_init(&bad, invalid, 2, NULL, NULL);
    assert(!bad.valid);
    p.index = 3;
    p.origin_cm = 68.3f;
    GrayObservation center = gray_classify(0x03C0, true, 0);
    GrayObservation cross = gray_classify(0xC3C0, true, 0);
    GrayObservation gap = gray_classify(0, true, 0);
    GrayObservation bar = gray_classify(0xFFFF, true, 0);
    assert(!route_is_ins_hexagon_arc(&p));
    route_set_speed(&p, 93, 91);
    for (int i = 1; i <= 12; ++i)
        route_update_pose(&p, i < 6 ? center : cross, 117 + .2f*i, 0, 2*i, 0, 0);
    assert(p.state == ROUTE_FOLLOW && !p.candidate_count);
    /* 关扇时短计距补偿有界，晚捕线仍以 U 入口为准。 */
    for (int gap_cm = 52; gap_cm <= 64; gap_cm += 4) {
        RoutePlanner q = p;
        q.origin_cm = gap_cm;
        route_set_speed(&q, 65, 65);
        for (int i = 1; i <= 3; ++i)
            route_update_pose(&q, center, gap_cm + 50 + .2f*i, 0, 24 + 2*i, 0, 0);
        float lead = ESC_ENABLED || gap_cm >= 62 ? 0 : gap_cm == 60 ? 3 : 5;
        assert(q.state == ROUTE_EXECUTING && q.triangle_x_cm == TRIANGLE_X_FROM_GAP_CM - lead);
    }
    RoutePlanner missed = p;
    route_update_pose(&missed, gap, 142, 0, 26, 0, 0);
    assert(missed.state == ROUTE_FAILED && missed.failure == ROUTE_FAILURE_WINDOW);
    assert(!route_recover_navigation(&missed, 142, 0, 26));
    for (int i = 1; i <= 3; ++i) {
        route_update_pose(&p, center, 120 + .2f*i, 0, 24 + 2*i, 0, 0);
        if (i < 3) assert(p.state == ROUTE_FOLLOW);
    }
    assert(p.state == ROUTE_BRAKING);
    route_set_speed(&p, 69, 69);
    route_update_pose(&p, gap, 122, .01f, 62, 0, 0);
    assert(p.state == ROUTE_EXECUTING && !p.turn_approaching && p.entry_heading == 0);
    /* DAP 的厘米桶曾出现 0x000F。分别回放两侧实线，验证纠偏与弧向隔离。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        RoutePlanner q = p;
        uint16_t edge = sign < 0 ? 0x000F : 0xF000;
        GrayObservation line = gray_classify(edge, false, 0);
        route_update_pose(&q, line, 130, 0, 64, 0, 0);
        assert(q.hexagon.use_line && sign*q.hexagon.target_heading > 0);
        assert(q.triangle_lane_mask == edge && q.entry_heading == 0);
        GrayObservation reject[] = {gap, bar, cross, gray_classify(1, false, 0)};
        for (unsigned j = 0; j < sizeof reject / sizeof reject[0]; ++j) {
            route_update_pose(&q, reject[j], 131 + .14f*j, 0, 66 + 2*j, 0, 0);
            assert(!q.hexagon.use_line && q.hexagon.target_heading == 0);
        }
        route_update_pose(&q, line, q.triangle_x_cm, 0, 76, 0, 0);
        assert(!q.hexagon.use_line && q.hexagon.target_heading == 0);
        route_update_pose(&q, line, q.triangle_x_cm + 15, 0, 78, 0, 0);
        assert(q.hexagon.use_line && sign*q.hexagon.target_heading > 0);
        route_update_pose(&q, line, q.triangle_x_cm + route[3].turn_approach_cm, 0, 80, 0, 0);
        assert(q.hexagon.turning && !q.hexagon.use_line && q.entry_heading == 0);
    }
    /* 遮掉整个 X，旧版 106 cm 的停车点也必须穿过。 */
    float tangent = TRIANGLE_X_FROM_GAP_CM + route[3].turn_approach_cm;
    route_update_pose(&p, gap, tangent - .1f, 0, 902, 0, 0);
    assert(p.hexagon.state == HEXAGON_ENTERING && !p.triangle_x_corrected);
    route_update_pose(&p, gap, tangent + .1f, 0, 906, 0, 0);
    assert(p.hexagon.state == HEXAGON_FOLLOWING);
    route_update_pose(&p, gap, tangent + 100, 0, 2242, 0, 0);
    assert(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_WINDOW);

    route_start(&p, 0, 0);
    p.index = 4;
    assert(route_is_ins_hexagon_arc(&p));
    p.line_exit_heading_rad = route[3].angle_deg * PI_F / 180.0f;
    float h = p.line_exit_heading_rad + .04f;
    float link = route[4].segment_length_cm;
    route_set_speed(&p, 92, 100);
    route_update_pose(&p, bar, 20, h, 200, 0, 0);
    assert(p.state == ROUTE_FOLLOW);
    route_update_pose(&p, gap, link, h, 236, 0, 0);
    assert(p.state == ROUTE_BRAKING);
    missed = p;
    route_update_pose(&missed, gap, link + 10.2f, h, 338, 0, 0);
    assert(missed.state == ROUTE_FAILED && missed.failure == ROUTE_FAILURE_WINDOW);
    route_set_speed(&p, 69, 69);
    route_update_pose(&p, gap, link + .4f, h, 240, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.entry_heading == p.line_exit_heading_rad);
    assert(fabsf(fabsf(route_turn_exit_heading_rad(&p)) - 2*PI_F) < .001f);

    route_start(&p, 0, 0);
    p.index = 5;
    p.line_exit_heading_rad = 0;
    for (int i = 1; i <= 4; ++i)
        route_update_pose(&p, center, 16 + .2f*i, 0, 2*i, 0, 0);
    for (int i = 1; i <= 4; ++i)
        route_update_pose(&p, bar, 18 + .2f*i, 0, 8 + 2*i, 0, 0);
    assert(p.state == ROUTE_FOLLOW && !p.exit_count);
    missed = p;
    route_update_pose(&missed, gap, POSE_BOUNDED_LOSS_CM, 0, 18, 0, 0);
    assert(missed.state == ROUTE_FAILED && missed.failure == ROUTE_FAILURE_EXIT_LOST);
    missed = p;
    route_update_pose(&missed, center, 19, 0, POSE_BOUNDED_LOSS_MS, 0, 0);
    assert(missed.state == ROUTE_FAILED && missed.failure == ROUTE_FAILURE_EXIT_LOST);
    missed = p;
    for (int i = 1; i <= 4; ++i)
        route_update_pose(&missed, center, 19 + .2f*i, .2f, 16 + 2*i, 0, 0);
    assert(missed.state == ROUTE_FOLLOW && !missed.exit_count);
    for (int i = 1; i <= 6; ++i) {
        route_update_pose(&p, i == 3 ? gap : center, 19 + .2f*i, 0, 16 + 2*i, 0, 0);
        if (i < 6) assert(p.state == ROUTE_FOLLOW);
    }
    assert(p.state == ROUTE_CLEARING && p.line_exit_confirmed);
    route_update_pose(&p, center, 22.4f, 0, 50, 0, 0);
    assert(p.state == ROUTE_FOLLOW && p.index == 6 && fabsf(p.origin_cm - 20.2f) < .001f);
}

void test_triangle_simulation(void);

/* B468 在 G(3,1) 左转。相同的缺口横臂不能改变其他方案或相邻行的授权。 */
static void test_grid_468_left_arm(void)
{
    RoutePlanner start;
    route_init(&start, route, route_count, NULL, NULL);
    route_start(&start, 0, 0);
    route_set_speed(&start, 50, 50);
    GrayObservation split = gray_classify(0x00CF, true, 0);
    for (size_t i = 18; i <= 20; ++i) {
        RoutePlanner p = start;
        p.index = i;
        if (ROUTE_SCHEME_SELECT == 8 && i == 19) continue;
        for (unsigned k = 1; k <= 5; ++k)
            route_update_pose(&p, split, 17 + .15f*k, 0, 2*k, 0, 0);
        assert(p.index == i && p.state == ROUTE_FOLLOW && !p.junctions_seen);
    }
#if ROUTE_SCHEME_SELECT == 8
    start.index = 19;
    const uint16_t reject[] = {0, 0x0180, 0x001F, 0x003B, 0x01C7, 0xFF00};
    for (size_t i = 0; i < sizeof reject / sizeof *reject; ++i) {
        RoutePlanner p = start;
        for (unsigned k = 1; k <= 5; ++k)
            route_update_pose(&p, gray_classify(reject[i], true, 0), 17 + .15f*k, 0, 2*k, 0, 0);
        assert(p.state == ROUTE_FOLLOW && !p.junctions_seen);
    }
    /* 前弯离口时先检查本格门禁。交接帧只记一次，下一帧仍需实测轮速合格。 */
    RoutePlanner p = start;
    p.index = 18;
    p.state = ROUTE_CLEARING;
    p.arc_just_exited = p.line_exit_confirmed = p.next_segment_origin_valid = true;
    p.clear_cm = 100;
    p.next_segment_origin_cm = 95.1f;
    route_set_speed(&p, GRID_SPEED_CM_S + 1, GRID_SPEED_CM_S + 1);
    route_update_pose(&p, split, 100, 0, 2, 0, 0);
    assert(p.index == 18 && p.state == ROUTE_CLEARING);
    route_update_pose(&p, split, 100.2f, 0, 4, 0, 0);
    assert(p.index == 19 && p.state == ROUTE_CANDIDATE && p.candidate_count == 1);
    route_update_pose(&p, split, 100.2f, 0, 6, 0, 0);
    assert(!p.junctions_seen);
    route_update_pose(&p, gray_classify(0x04FF, true, 0), 100.4f, 0, 8, 0, 0);
    assert(p.state == ROUTE_BRAKING && p.junctions_seen == 1);
    route_set_speed(&p, 50, 50);
    route_update_pose(&p, split, 100.5f, 0, 10, 0, 0);
    assert(p.state == ROUTE_EXECUTING && route_current_action(&p) == LEFT);

    /* 单次扫满左外六路后缺一路。断帧或空白不能续证。 */
    p = start;
    route_update_pose(&p, gray_classify(0x003F, true, 0), 13, 0, 2, 0, 0);
    assert(p.state == ROUTE_CANDIDATE && !p.junctions_seen);
    GrayObservation fading = gray_classify(0x003B, true, 0);
    RoutePlanner q = p;
    route_update_pose(&q, fading, 13.2f, 0, 4 + CONTROL_MAX_INTERVAL_MS, 0, 0);
    assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    q = p;
    route_update_pose(&q, gray_classify(0, true, 0), 13.2f, 0, 4, 0, 0);
    route_update_pose(&q, fading, 13.4f, 0, 6, 0, 0);
    assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    route_update_pose(&p, fading, 13.2f, 0, 4, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.junctions_seen == 1);

    /* 无横臂时不按里程转弯，也不借用下一格的路口。 */
    p = start;
    route_update_pose(&p, gray_classify(0x0180, true, 0), 34, 0, 2, 0, 0);
    assert(p.state == ROUTE_FOLLOW);
    route_update_pose(&p, split, 34.1f, 0, 4, 0, 0);
    assert(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_WINDOW && !p.junctions_seen);
    assert(!route_recover_navigation(&p, 34.2f, 0, 6));
#endif
}

/* 格内每一对相邻圆弧都用同一组门禁、方向和断帧反例。 */
static void test_grid_handoffs(void)
{
    for (size_t i = 7; i <= 22; ++i) {
        RoutePlanner p;
        route_init(&p, route, route_count, NULL, NULL);
        route_start(&p, 0, 0);
        route_set_speed(&p, 50, 50);
        p.index = i;
        p.state = ROUTE_CLEARING;
        p.arc_just_exited = p.line_exit_confirmed = p.next_segment_origin_valid = true;
        p.clear_cm = 100;
        p.next_segment_origin_cm = 92;
        float axis = p.line_exit_heading_rad = route[i].action == LEFT ? -PI_F/2 : PI_F/2;
        bool left = route[i+1].action == LEFT || route[i+1].angle_deg < 0;
        GrayObservation branch = gray_classify(left ? 0x003F : 0xFC00, true, 0);
        GrayObservation wrong = gray_classify(left ? 0xFF00 : 0x00FF, true, 0);
        GrayObservation full = gray_classify(0xFFFF, true, 0);
        RoutePlanner q = p;
        route_update_pose(&q, wrong, 100, axis, 2, 0, 0);
        assert(q.index == i && q.state == ROUTE_CLEARING);
        q = p;
        route_update_pose(&q, gray_classify(0xE007, true, 0), 100, axis, 2, 0, 0);
        assert(q.index == i && q.state == ROUTE_CLEARING);
        q = p;
        route_update_pose(&q, full, 100, axis, 12, 0, 0);
        assert(q.index == i && q.state == ROUTE_CLEARING);
        if (route[i+1].segment_length_cm > 40) {
            /* 双格段的中间十字即使持续存在也不提前交棒。 */
            route_update_pose(&p, full, 100, axis, 2, 0, 0);
            route_update_pose(&p, full, 100.2f, axis, 4, 0, 0);
            assert(p.index == i && p.state == ROUTE_CLEARING && !p.junctions_seen);
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            q = p;
            float h = axis + (k == 2 ? .30f : .13f);
            GrayObservation o = k && i < 22 ? branch : full;
            route_update_pose(&q, o, 100, h, 2, 0, 0);
            assert(q.index == i+1 && q.state == ROUTE_CANDIDATE && q.candidate_count == 1);
            assert(!q.junctions_seen);
            route_update_pose(&q, o, 100.1f, h, 4, 0, 0);
            assert(q.state == ROUTE_EXECUTING && q.junctions_seen == 1);
            assert(q.arc_confirm_raw_heading_rad == h);
            assert(q.arc_base_heading_rad == (k == 2 ? h : axis));
        }
    }
}

/* A·138 DAP 在第 6 步到角时看到 0xFDFF，32 ms 后交棒已无线。
 * 补齐的轴位姿、连续帧、轮速和镜像为合成数据。 */
static void test_grid_first_cross(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 6;
    p.start_heading_rad = 0;
    route_set_speed(&p, GRID_SPEED_CM_S + 1, GRID_SPEED_CM_S + 1);
    float sign = copysignf(1, route[6].angle_deg);
    float angle = sign * .7861743f;
    GrayObservation cross = gray_classify(sign < 0 ? 0xFDFF : 0xFFBF, true, 0);
    GrayObservation gap = gray_classify(0, true, 0);
    GrayObservation lane = gray_classify(0x0180, true, 0);
    for (int i = 1; i <= 4; ++i)
        route_update_pose(&p, lane, 84+.1f*i, 0, 2*i, 0, 0);
    for (int i = 0; i < 2; ++i)
        route_update_pose(&p, gray_classify(0x0DE0, true, 0), 85.08f+.2f*i, 0, 10+2*i, 0, 0);
    assert(p.state == ROUTE_EXECUTING && p.index == 6);
    route_update_pose(&p, lane, 93, 0, 14, 8, 0);
    assert(p.arc_active);
    float x = p.arc_anchor_x_cm + 12, y = sign * 12;
    route_update_pose(&p, cross, 116, sign*.77f, 16, x, y);
    assert(p.index == 6 && p.state == ROUTE_EXECUTING);
    RoutePlanner before = p;
    /* 第 7 步新原点尚不足 5 cm 时不能借用宽横线。 */
    RoutePlanner early = before;
    route_update_pose(&early, cross, 116.1f, angle, 18, p.arc_anchor_x_cm+6, sign*6);
    assert(early.index == 6 && early.state == ROUTE_CLEARING);
    route_update_pose(&early, cross, 116.2f, angle, 20, p.arc_anchor_x_cm+6, sign*6);
    assert(early.index == 6 && early.state == ROUTE_CLEARING);
    /* 到角帧可启动候选，但单帧、重复里程、失线和采样中断均不授权。 */
    route_update_pose(&p, cross, 116.1f, angle, 18, x, y);
    assert(p.index == 7 && p.state == ROUTE_CANDIDATE && p.candidate_count == 1);
    assert(!p.junctions_seen && p.entry_cm - p.origin_cm >= 5);
    RoutePlanner q = p;
    route_update_pose(&q, gap, 116.2f, angle, 20, x, y);
    assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    q = p;
    route_update_pose(&q, cross, 116.2f, angle, 30, x, y);
    assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    q = p;
    route_update_pose(&q, cross, 116.1f, angle, 20, x, y);
    assert(q.state == ROUTE_CANDIDATE && !q.junctions_seen);
    route_update_pose(&p, cross, 116.2f, angle, 20, x, y);
    assert(p.state == ROUTE_BRAKING && p.index == 7 && p.junctions_seen == 1);
    route_set_speed(&p, 50, 50);
    route_update_pose(&p, gap, 116.3f, angle, 22, x, y);
    assert(p.state == ROUTE_EXECUTING && route_uses_corner_arc(&p) && p.index == 7);
    /* 到角之后才扫到首格，也不等固定 2 cm。普通窄线不提前交棒。 */
    route_update_pose(&before, lane, 116.1f, angle, 18, x, y);
    assert(before.index == 6 && before.state == ROUTE_CLEARING);
    route_update_pose(&before, cross, 116.2f, angle, 20, x, y);
    assert(before.index == 7 && before.state == ROUTE_CANDIDATE && !before.junctions_seen);
}

static void test_grid_entry_y(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 6;
    route_set_speed(&p, 90, 90);
    const GrayObservation y = gray_classify(0x781E, true, 0);
    const GrayObservation center = gray_classify(0x0180, true, 0);
    const float probe = route[6].segment_length_cm - GRAY_FORWARD_OFFSET_CM;
    const float h = copysignf(.05f, -route[6].angle_deg);
    /* 未见来线、未过门禁、探头未到、历史太远、单帧、空白均不能授权。 */
    for (int k = 0; k < 5; ++k) {
        RoutePlanner q = p;
        float d = probe + (k == 1 ? -7 : k == 2 ? -1 : 4);
        if (k == 4) q.index = 23;
        for (int i = 1; i <= 4; ++i)
            route_update(&q, k ? center : y, d - (k == 3 ? 9 : 4) + .1f*i, 0, 2*i);
        for (int i = 0; i < 4; ++i)
            route_update(&q, y, d + .1f*i, h, 10+2*i);
        assert(q.state == ROUTE_FOLLOW && !q.junctions_seen);
    }
    for (int i = 1; i <= 4; ++i)
        route_update(&p, center, probe + .1f*i, 0, 2*i);
    route_update(&p, y, probe+3, h, 10);
    assert(p.state == ROUTE_CANDIDATE && !p.junctions_seen);
    route_update(&p, gray_classify(0, true, 0), probe+3.2f, h, 12);
    assert(p.state == ROUTE_FOLLOW && !p.junctions_seen);
    route_update(&p, y, probe+3.4f, h, 14);
    route_update(&p, y, probe+3.4f, h, 16);
    assert(p.state == ROUTE_CANDIDATE && !p.junctions_seen);
    route_set_speed(&p, 120, 120);
    route_update(&p, y, probe+3.6f, h, 18);
    assert(p.state == ROUTE_BRAKING && p.junctions_seen == 1);
    route_set_speed(&p, 90, 90);
    route_update(&p, y, probe+3.8f, h, 20);
    assert(p.state == ROUTE_EXECUTING && route_uses_corner_arc(&p));
    assert(fabsf(p.arc_base_heading_rad) < .001f && p.arc_confirm_raw_heading_rad == h);
    assert(fabsf(p.arc_corner_cm - (probe+3.6f + GRAY_FORWARD_OFFSET_CM -
                 CORNER_ARC_CONFIRM_LAG_CM - GRID_ENTRY_SPLIT_LAG_CM)) < .001f);
}

/* DAP A·138 第 6 步。末 64 帧滤波后只有 0x0580、0x0500，S9 始终未见白。
 * 重复该窗口覆盖 30 cm 保护线，里程及镜像为合成输入。 */
static void test_grid_approach_split_lane(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    const bool mirror = ROUTE_SCHEME_IS_B;
    const uint16_t strong = mirror ? 0x01A0U : 0x0580U;
    const uint16_t weak = mirror ? 0x00A0U : 0x0500U;
    const uint16_t clean = mirror ? 0x0030U : 0x0C00U;
    const float sign = mirror ? -1.0f : 1.0f;
    LineFollow f;
    line_follow_init(&f, cal, route, route_count, NULL, NULL);
    EncoderCounts counts = {30000, 30000};
    for (unsigned i = 1; i <= 5; ++i)
        line_follow_update_heading_sample(&f, gray_classify(0x0180, true, 0), counts,
                                          2*i, .002f, i == 5, HEADING_SAMPLE_OK, 0);
    f.route.index = 6;
    f.odometry.distance_cm = 40.82f;
    f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    line_follow_update_heading_sample(&f, gray_classify(clean, true, 0), counts,
                                      12, .002f, false, HEADING_SAMPLE_OK, 0);
    assert(f.state == LINE_TRACKING && fabsf(f.reliable_position - sign*2.8f) < .01f);
    LineFollow seed = f;
    const unsigned weak_frames[] = {0, 14, 15, 33, 34, 45, 46, 49, 50};
    for (unsigned i = 0; i < 160; ++i) {
        uint16_t mask = strong;
        for (unsigned j = 0; j < sizeof weak_frames / sizeof *weak_frames; ++j)
            if (i % 64 == weak_frames[j]) mask = weak;
        counts.left += 250 * ENCODER_LEFT_SIGN;
        counts.right += 250 * ENCODER_RIGHT_SIGN;
        GrayObservation o = gray_classify(mask, true, f.reliable_position);
        line_follow_update_heading_sample(&f, o, counts, 14+2*i, .002f, false, HEADING_SAMPLE_OK, 0);
        assert(f.route.state == ROUTE_FOLLOW && f.route.index == 6 && !f.route.junctions_seen);
        assert(f.observation.line_mask == mask && f.observation.region_count == 2);
        assert(f.route.previous_line_mask == mask && !f.route.previous_line_valid);
        assert(f.state == (i < 3 ? LINE_GAP_HOLD : LINE_TRACKING));
    }
    assert(f.odometry.distance_cm > 71 && f.state == LINE_TRACKING);
    assert(fabsf(f.reliable_position - sign * (14.0f/15.0f)) < .01f);
    assert(!f.abnormal && !f.single_line_count && !f.valid_count);

    /* 确认后最多容两帧弱证据。总线掉线立即取消，恢复后从头确认。 */
    LineFollow bus = f;
    line_follow_set_gray_health(&bus, false);
    line_follow_update_heading_sample(&bus, gray_classify(strong, true, 0), counts,
                                      334, .002f, false, HEADING_SAMPLE_OK, 0);
    assert(bus.state == LINE_GAP_HOLD && bus.observation.kind == GRAY_NONE);
    line_follow_set_gray_health(&bus, true);
    for (unsigned i = 0; i < 3; ++i) {
        line_follow_update_heading_sample(&bus, gray_classify(strong, true, 0), counts,
                                          336+2*i, .002f, false, HEADING_SAMPLE_OK, 0);
        assert(bus.state == (i < 2 ? LINE_GAP_HOLD : LINE_TRACKING));
        line_follow_update_heading_sample(&f, gray_classify(weak, true, 0), counts,
                                          334+2*i, .002f, false, HEADING_SAMPLE_OK, 0);
        assert(f.state == (i < 2 ? LINE_TRACKING : LINE_GAP_HOLD));
    }

    /* 两个孤点、宽间隔、外侧裂缝、变化的缺口和真无线均不能续期。 */
    const uint16_t reject[] = {weak, 0x0980, 0x5800, 0, strong};
    for (unsigned k = 0; k < sizeof reject / sizeof *reject; ++k) {
        LineFollow g = seed;
        for (unsigned i = 0; i < 165 && g.state != LINE_STOPPED; ++i) {
            uint16_t mask = reject[k];
            if (mask == strong && i%2) mask = mirror ? 0x0160 : 0x0680;
            EncoderCounts c = g.odometry.previous;
            c.left += 250 * ENCODER_LEFT_SIGN;
            c.right += 250 * ENCODER_RIGHT_SIGN;
            line_follow_update_heading_sample(&g, gray_classify(mask, true, g.reliable_position),
                                              c, 14+2*i, .002f, false, HEADING_SAMPLE_OK, 0);
        }
        assert(g.state == LINE_STOPPED && g.stop_reason == LINE_STOP_LOST);
    }
}

/* 回放经过多数滤波后的 KEEP 段观测。实际位移约 0.20 cm/帧，A/B 左右镜像。 */
static void dash_frame(LineFollow *f, uint16_t mask, float h)
{
    EncoderCounts c = f->odometry.previous;
    c.left += 250 * ENCODER_LEFT_SIGN;
    c.right += 250 * ENCODER_RIGHT_SIGN;
    GrayObservation o = gray_classify(mask, true, f->reliable_position);
    line_follow_set_imu_yaw_rate(f, true, 0);
    line_follow_update_heading_sample(f, o, c, f->sample_ms + 2, .002f, false, HEADING_SAMPLE_OK, h);
}

/* A·138 第 17 步离口，现场见 0x0003 → 0x0007，内轮目标被压到零。
 * 合成 2 ms 轮速反馈，分别检查左缘与镜像右缘，随后注入真实反向故障。 */
static void test_grid_edge_clear(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    RouteStep replay[33];
    for (size_t i = 0; i < route_count; ++i) replay[i] = route[i];
    for (int old = 0; old < 2; ++old) {
    /* 现场 55 cm/s 与现行速度各回放一次，原始边缘输入和反转注入不变。 */
    int target = old ? 55 : GRID_SPEED_CM_S;
    for (size_t i = 7; i <= 22; ++i) {
        replay[i].turn_speed = target;
        if (route[i].segment_length_cm == 28) replay[i].cruise_speed = target;
    }
    for (int mirror = 0; mirror <= 1; ++mirror) {
        LineFollow f;
        line_follow_init(&f, cal, replay, route_count, NULL, NULL);
        EncoderCounts counts = {30000, 30000};
        for (unsigned i = 1; i <= 5; ++i)
            line_follow_update_heading_sample(&f, gray_classify(0x0180, true, 0), counts,
                                              2*i, .002f, i == 5, HEADING_SAMPLE_OK, 0);
        f.route.index = 17;
        f.route.state = ROUTE_CLEARING;
        f.route.arc_just_exited = f.route.line_exit_confirmed = true;
        f.route.entry_heading = -route_turn_target_rad(&f.route);
        f.route.phase_ms = 10;
        f.route.arc_exit_speed_cm_s = 55;
        f.braking_slew.speed = 55;
        f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
        f.base = f.left_target_cm_s = f.right_target_cm_s = 55;
        f.odometry.left_speed_cm_s = f.odometry.right_speed_cm_s = 45;
        for (int i = 0; i < 10; ++i) {
            counts.left += (mirror ? 105 : 26)*ENCODER_LEFT_SIGN;
            counts.right += (mirror ? 26 : 105)*ENCODER_RIGHT_SIGN;
            uint16_t mask = mirror ? (i < 3 ? 0xC000 : 0xE000) : (i < 3 ? 3 : 7);
            line_follow_set_imu_yaw_rate(&f, true, mirror ? 1 : -1);
            line_follow_update_heading_sample(&f, gray_classify(mask, true, 0), counts,
                                              12+2*i, .002f, false, HEADING_SAMPLE_OK, 0);
            assert(f.state == LINE_TRACKING && f.route.state == ROUTE_CLEARING);
            float outer = mirror ? f.left_target_cm_s : f.right_target_cm_s;
            float inner = mirror ? f.right_target_cm_s : f.left_target_cm_s;
            assert(old ? fabsf(outer - 55) < .01f : outer >= 55 && outer <= target + .01f);
            assert(inner >= .30f*outer-.01f && inner < outer);
        }
        if (mirror) counts.right -= 284 * ENCODER_RIGHT_SIGN;
        else counts.left -= 284 * ENCODER_LEFT_SIGN;
        line_follow_update_heading_sample(&f, gray_classify(7, true, 0), counts,
                                          32, .002f, false, HEADING_SAMPLE_OK, 0);
        assert(f.stop_reason == LINE_STOP_ENCODER);
#if BLACKBOX_LOG_ENABLED
        assert(f.stop_snapshot.speed_fault == SPEED_FAULT_REVERSE);
#endif
    }
    }
}

/* 回放仍按约 98 cm/s 进门。超过当前弯速时必须先撤目标，随后由实测轮速放行。 */
static void finish_dash_braking(LineFollow *f, float h)
{
    if (ESC_ENABLED) return;
    assert(f->route.state == ROUTE_BRAKING);
    for (unsigned k = 0; k < 20 && f->route.state == ROUTE_BRAKING; ++k) {
        assert(f->left_target_cm_s == 0 && f->right_target_cm_s == 0);
        EncoderCounts c = f->odometry.previous;
        c.left += 145 * ENCODER_LEFT_SIGN;
        c.right += 145 * ENCODER_RIGHT_SIGN;
        line_follow_set_imu_yaw_rate(f, true, 0);
        line_follow_update_heading_sample(f, gray_classify(0, true, 0), c, f->sample_ms + 2,
                                          .002f, false, HEADING_SAMPLE_OK, h);
    }
    assert(f->route.state == ROUTE_EXECUTING);
    assert(f->odometry.left_speed_cm_s <= route[f->route.index].turn_speed);
    assert(f->odometry.right_speed_cm_s <= route[f->route.index].turn_speed);
}

/* DAP 按厘米存的是掩码按位或。用每个桶合成多帧，不能当作现场逐帧数据。 */
static void test_dap_jog_and_return(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 25;
    p.dash_ins_armed = true;
    route_set_speed(&p, 120, 120);
    uint16_t arm = ROUTE_SCHEME_IS_B ? 0xFF80 : 0x01FF;
    for (unsigned i = 1; i <= 6; ++i) {
        float d = 39.0f + .2f*i;
        route_update_pose(&p, gray_classify(arm, true, 0), d, 0, 2*i, d, 0);
        if (d < 40) assert(!p.candidate_count && !p.junctions_seen);
    }
    assert(p.state == ROUTE_BRAKING && p.junctions_seen == 1);
    assert(p.arc_confirm_cm >= 40 && p.arc_confirm_cm < 41);
    route_set_speed(&p, 70, 70);
    route_update_pose(&p, gray_classify(0, true, 0), 41, 0, 14, 41, 0);
    assert(p.state == ROUTE_EXECUTING && route_uses_corner_arc(&p));

    /* DAP 为每厘米 OR，并非逐帧真值。合成 349 在 28～30 cm
     * 收窄后见横臂、138 在 36～39 cm 收窄后见横臂，两侧镜像。
     * 之前已持续多厘米的同形并线，以及孤立两帧，均不能抢转。 */
    for (unsigned k = 0; k < 3; ++k) {
        route_start(&p, 0, 0);
        p.index = 25;
        p.dash_ins_armed = true;
        route_set_speed(&p, 70, 70);
        unsigned onset = k == 1 ? 40 : 31;
        uint16_t center = ROUTE_SCHEME_IS_B ? 0x0780 : 0x01E0;
        for (unsigned i = 0; i < 160; ++i) {
            float d = 22 + .16f*i;
            uint16_t mask = d >= onset - 3 && d < onset ? center : arm;
            /* 138 实车的 0x00F7 可选出四路质心，不能因此把随后
             * 33 cm 处的 0x01FF 当作真弯。 */
            if (k == 1 && d >= 29 && d < 33) mask = ROUTE_SCHEME_IS_B ? 0xEF00 : 0x00F7;
            if (k == 2 && d >= 31.32f) mask = 0;
            route_update_pose(&p, gray_classify(mask, true, 0), d, 0, 2*i, d, 0);
            if (d < onset) assert(!p.candidate_count && !p.junctions_seen);
            if (p.state == ROUTE_EXECUTING) break;
        }
        if (k == 2) {
            assert(p.state == ROUTE_FOLLOW && !p.junctions_seen);
        } else {
            assert(p.state == ROUTE_EXECUTING && route_uses_corner_arc(&p));
            assert(p.last_confirmed_kind == JUNCTION_EVIDENCE_INS);
            assert(p.arc_confirm_cm >= onset + (k ? .15f : .47f) && p.arc_confirm_cm < onset + .7f);
        }
    }

    /* 第 31 步 19～27 cm 从中心扫至右缘，之后空白。按实测终点投影
     * 161.92 cm 和 60° 斜边合成投影，检查直接回正，不叠加捕线接近距。 */
    float trigger = 0;
    const uint16_t bins[] = {480,480,496,496,15856,64960,64512,63488,57344};
    for (int scene = 0; scene < 5; ++scene) {
        route_start(&p, 0, 0);
        p.index = 31;
        p.return_axis_valid = true;
        p.return_dx = 1;
        p.return_dy = p.return_d = 0;
        route_set_speed(&p, 80, 80);
        for (unsigned i = 1; i <= 270 && p.state != ROUTE_EXECUTING; ++i) {
            float d = .16f*i;
            float proj = 161.92f + .8660254f*(d - 42.02f);
            uint16_t masks[] = {d >= 19 && d < 28 ? bins[(unsigned)d - 19] : 0,
                                0, GRAY_MASK_ALL, 0x03C0, d >= 23 && d <= 27 ? 0xFFFF : 0};
            route_update_pose(&p, gray_classify(masks[scene], true, 0), d, 0, 2*i, proj, 0);
            if (proj < EIGHT_RETURN_PROJECTION_CM) assert(p.state == ROUTE_FOLLOW);
        }
        if (!scene) trigger = p.ins_trigger_progress_cm;
        assert(p.state == ROUTE_EXECUTING && p.ins_trigger_by_distance);
        assert(p.last_confirmed_kind == JUNCTION_EVIDENCE_INS && p.ins_trigger_progress_cm == trigger);
        assert(p.return_pos >= EIGHT_RETURN_PROJECTION_CM && p.return_pos < EIGHT_RETURN_PROJECTION_CM + .16f);
        assert(!p.turn_approaching && p.ins_gap_samples == 0 && route_is_ins_hexagon_arc(&p));
    }

}

/* DAP 第三弯 110～113 cm 为分厘米 OR 掩码，114～126 cm 全空。
 * 用 0.16 cm/帧合成采样，不把 OR 掩码当作实车逐帧记录。 */
static void test_last_dash_dropout(void)
{
    const uint16_t tail[] = {0x6D80, 0xFD80, 0xFDC0, 0xFD80};
    RoutePlanner p;
    for (int mode = 0; mode < 8; ++mode) {
        route_init(&p, route, route_count, NULL, NULL);
        route_start(&p, 0, 0);
        p.index = 27;
        p.dash_ins_armed = mode != 1;
        route_set_speed(&p, 75, 75);
        for (unsigned i = 1; i <= 60 && p.state != ROUTE_EXECUTING; ++i) {
            float d = 110 + .16f*i;
            uint16_t m = d < 114 ? tail[(unsigned)d - 110] : 0;
            /* 349 横臂在 109～111 cm，112 cm 起无线。另测虚线并行和短毛刺。 */
            if (mode == 5) m = d < 112 ? 0xFDC0 : 0;
            if (mode == 6) m = d < 114 ? 0xF9C0 : 0;
            if (mode == 7) m = i <= 3 ? 0xFDC0 : 0;
            if (mode == 2 || mode == 4) m = 0;
            if (ROUTE_SCHEME_IS_B) {
                uint16_t reversed = 0;
                for (int j = 0; j < 16; ++j) reversed |= ((m >> j) & 1U) << (15-j);
                m = reversed;
            }
            if (mode == 4 && d >= 114 && i != 45) m = 0x0180;
            GrayObservation o = gray_classify(m, true, 0);
            if (mode == 2 && !m) o.kind = GRAY_AMBIGUOUS; /* 总线失败 */
            float h = (ROUTE_SCHEME_IS_B ? -1 : 1) * (mode == 3 ? .45f : .027f);
            route_update_pose(&p, o, d, h, 2*i, d, 0);
            if (d < 117 && mode != 0 && mode != 5 && mode != 7) assert(!p.candidate_count && p.state == ROUTE_FOLLOW);
        }
        if (!mode || mode >= 5) {
            assert(p.state == ROUTE_EXECUTING && p.last_confirmed_kind == JUNCTION_EVIDENCE_INS);
            float at = mode == 0 ? 111 : mode == 5 ? 110 : 117;
            assert(p.arc_confirm_cm >= at && p.arc_confirm_cm < at + 1);
        } else {
            assert(p.state == ROUTE_FOLLOW && !p.junctions_seen);
        }
    }
    RouteStep rows[33];
    for (int i = 0; i < 33; ++i) rows[i] = route[i];
    for (unsigned i = 0; i < 3; ++i) {
        const float invalid[] = {NAN, INFINITY, -INFINITY};
        for (int j = 27; j <= 29; ++j) {
            if (j == 27) rows[j].turn_speed = invalid[i];
            else rows[j].angle_deg = invalid[i];
            route_init(&p, rows, 33, NULL, NULL);
            assert(!p.valid);
            rows[j] = route[j];
        }
    }
}

/* 12-16 DAP：九宫格后入口 0x0580，原始航向与锁定轴相差约 0.054 rad。
 * 其余点按已知直线合成，A/B 都不能把缺口当成入口。 */
static void test_grid_exit_axis_and_split(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    const float sign = ROUTE_SCHEME_IS_B ? -1 : 1;
    /* 第 27 步直边相隔 30 cm 的观测均在水平轴上。即使旧轴偏了
     * 0.04 rad（低于原来的 0.05 死区），也要用实测切向。 */
    p.index = 27;
    p.start_heading_rad = 0;
    p.line_exit_heading_rad = -.04f * sign;
    p.dash_ins_armed = true;
    route_set_speed(&p, 65, 65);
    for (unsigned i = 1; i < 850 && p.state != ROUTE_EXECUTING; ++i) {
        float d = .15f*i;
        route_update_pose(&p, gray_classify(0x0180, true, 0), d, 0, 2*i, d, 0);
    }
    assert(p.state == ROUTE_EXECUTING && fabsf(p.entry_heading) < .001f);
    route_start(&p, 0, 0);
    p.index = 28;
    p.line_exit_heading_rad = -.054f * sign;
    route_set_speed(&p, 65, 65);
    uint16_t hole = ROUTE_SCHEME_IS_B ? 0x01A0 : 0x0580;
    uint16_t fork = ROUTE_SCHEME_IS_B ? 0x00A3 : 0xC500;
    for (unsigned i = 1; i <= 435; ++i) {
        float d = .15f*i;
        uint16_t mask = i <= 424 ? 0x0180 : hole;
        /* VID_20261217_092842 对应 DAP 在 47.35 cm 确认了 0xFD07。 */
        if (i >= 313 && i <= 330) mask = ROUTE_SCHEME_IS_B ? 0xE0BF : 0xFD07;
        if (i >= 370 && i < 380) mask = 0xFFFF;
        route_update_pose(&p, gray_classify(mask, true, 0), d, 0, 2*i, d, 2*sign);
        assert(p.state == ROUTE_FOLLOW && !p.return_axis_valid && !p.candidate_count);
    }
    assert(p.survey_state == 2);
    for (unsigned i = 436; i <= 439; ++i) {
        route_update_pose(&p, gray_classify(fork, true, 0), .15f*i, -.054f*sign, 2*i, .15f*i, 4*sign);
        if (i < 439) assert(!p.return_axis_valid);
    }
    assert(p.return_axis_valid && p.state == ROUTE_EXECUTING);
    assert(fabsf(p.entry_heading) < .001f && fabsf(p.return_d - 2) < .01f);
    assert(fabsf(p.arc_confirm_raw_heading_rad + .054f*sign) < .001f);
    /* U0 的授权位置不变，缩短的是授权后的直走距离。 */
    float pivot = p.turn_approach_origin_cm + (ESC_ENABLED ? 7.0f : 6.0f);
    GrayObservation gap = gray_classify(0, false, 0);
    route_update_pose(&p, gap, pivot - .1f, 0, 980, pivot - .1f, 4*sign);
    assert(p.turn_approaching);
    route_update_pose(&p, gap, pivot + .1f, 0, 982, pivot + .1f, 4*sign);
    assert(!p.turn_approaching && p.state == ROUTE_EXECUTING);

    /* 两次实测起弯点沿 60° 切向回推。分别验证投影下限与外扩兜底。 */
    const float lead[] = {5.083108f, 4.818349f};
    const float pos[] = {147.585f, 147.805f};
    const float link[] = {32.599f, 22.920f};
    for (unsigned k = 0; k < 2; ++k) {
        route_start(&p, 0, 0);
        p.index = 31;
        p.return_axis_valid = true;
        p.return_d = 0;
        p.return_dy = sign;
        p.return_lead_cm = lead[k];
        route_set_speed(&p, 100, 100);
        for (unsigned i = 1; i <= 180 && p.state != ROUTE_EXECUTING; ++i) {
            float d = .2f*i;
            float y = pos[k] + (d - link[k])*.8660254f;
            route_update_pose(&p, gray_classify(i%2 ? 0xFDFF : 0, true, 0), d, 0, 2*i, 0, sign*y);
        }
        assert(p.state == ROUTE_EXECUTING && p.ins_trigger_by_distance);
        float expected = ESC_ENABLED ? link[k] + (EIGHT_RETURN_PROJECTION_CM - lead[k] - pos[k])/.8660254f
                                     : (k ? 14.317f : 23.840f);
        assert(p.ins_trigger_progress_cm >= expected - .01f && p.ins_trigger_progress_cm < expected + .21f);
    }
}

static void test_keep_ins_steering(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    bool right_dash = !ROUTE_SCHEME_IS_B;
    uint16_t pair = right_dash ? 0x7180 : 0x018E;
    uint16_t merged = right_dash ? 0xFFC0 : 0x03FF;
    uint16_t dash = right_dash ? 0x7000 : 0x000E;
    float drift = right_dash ? .035f : -.035f;
    LineFollow seed;
    line_follow_init(&seed, cal, route, route_count, NULL, NULL);
    for (unsigned i = 1; i <= 5; ++i)
        line_follow_update_heading_sample(&seed, gray_classify(0x0180, true, 0),
                                          (EncoderCounts){30000,30000}, 2*i, .002f,
                                          i == 5, HEADING_SAMPLE_OK, 0);
    seed.route.index = 27;
    seed.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    for (int i = 0; i < 18; ++i) dash_frame(&seed, 0x0180, 0);
    LineFollow f = seed;
    for (int dir = -1; dir <= 1; dir += 2) {
        LineFollow lost = seed;
        for (int i = 0; i < 5; ++i) dash_frame(&lost, dir > 0 ? 0x0100 : 0x0080, 0);
        assert(lost.abnormal && lost.last_reliable_ms == seed.last_reliable_ms);
        assert(fabsf(lost.hold_heading_rad - lost.route.line_exit_heading_rad - dir*.10f) < .001f);
    }
    for (int i = 0; i < 8; ++i) dash_frame(&f, pair, 0);
    assert(f.state == LINE_TRACKING && fabsf(f.reliable_position) < .01f);
    uint32_t last = f.last_reliable_ms, clean = f.heading_history_last_ms;
    for (int k = 0; k < 2; ++k) {
        LineFollow straight = f;
        for (int i = 0; i < 15; ++i) {
            dash_frame(&straight, k ? merged : dash, 0);
            assert(fabsf(straight.outer_omega_ref_rad_s) < .001f);
            assert(straight.last_reliable_ms == last && straight.abnormal);
            assert(line_follow_recommended_esc_throttle(&straight) ==
                   (ESC_ENABLED ? ESC_FAST_ARC_THROTTLE : ESC_CRUISE_THROTTLE));
        }
    }
    for (int i = 0; i < 12; ++i) {
        dash_frame(&f, merged, drift);
        assert(f.observation.line_mask == merged && f.route.state == ROUTE_FOLLOW);
        assert(f.last_reliable_ms == last && f.heading_history_last_ms == clean);
        assert(f.abnormal && f.state == LINE_TRACKING);
        assert(fabsf(f.outer_omega_ref_rad_s + HEADING_HOLD_KP_RAD_S_PER_RAD*drift) < .001f);
    }
    for (int i = 1; i <= 3; ++i) {
        dash_frame(&f, pair, 0);
        assert(f.abnormal == (i < 3));
    }
    assert(f.state == LINE_TRACKING && f.last_reliable_ms == f.sample_ms);
    for (int i = 0; i < 165 && f.state != LINE_STOPPED; ++i)
        dash_frame(&f, dash, 0);
    assert(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_LOST);

    /* 编码器降级也不能跟外侧虚线。宽带超过保速窗后降速，不能无限续期。 */
    f = seed;
    line_follow_update_heading_sample(&f, gray_classify(0x0180, true, 0), f.odometry.previous,
                                      f.sample_ms + 2, .002f, false, HEADING_SAMPLE_FAULT_DATA, 0);
    assert(f.heading_source == HEADING_ENCODER);
    last = f.last_reliable_ms;
    for (int i = 0; i < 35; ++i) dash_frame(&f, merged, 0);
    assert(f.state == LINE_GAP_HOLD && f.last_reliable_ms == last && f.abnormal);
    assert(fabsf(f.outer_omega_ref_rad_s) < .01f);
    dash_frame(&f, dash, 0);
    assert(f.state == LINE_GAP_HOLD && f.last_reliable_ms == last);

    /* 靠很早以前的中心记忆，或者只见外侧虚线，不得在门禁后凭空起弧。 */
    f = seed;
    f.odometry.distance_cm = route[27].segment_length_cm - GRAY_FORWARD_OFFSET_CM;
    for (int i = 0; i < 10; ++i) dash_frame(&f, i < 5 ? dash : 0, 0);
    assert(f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);

    /* 首弯同一段距下，全排没有方向，转向侧七路横臂则能校正起转点。 */
    f = seed;
    f.route.index = 25;
    f.route.dash_ins_armed = true;
    f.odometry.distance_cm = DASH_INS_TRIGGER_CM - 5;
    for (int i = 0; i < 5; ++i) dash_frame(&f, GRAY_MASK_ALL, 0);
    assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count);
    for (int i = 0; i < 4; ++i) dash_frame(&f, right_dash ? 0x007F : 0xFE00, 0);
    assert(f.route.junctions_seen == 1 && f.route.last_confirmed_kind == JUNCTION_EVIDENCE_INS);

    /* 对正后实线向守线侧滑出，短时失线仍须向实线靠拢。 */
    f = seed;
    f.route.index = 26;
    f.route.dash_ins_armed = true;
    f.route.last_confirmed_kind = JUNCTION_EVIDENCE_INS;
    for (int i = 0; i < 5; ++i) dash_frame(&f, right_dash ? 0x0030 : 0x0C00, 0);
    last = f.last_reliable_ms;
    for (int i = 0; i < 10; ++i) {
        dash_frame(&f, 0, 0);
        assert(f.last_reliable_ms == last && !f.route.arc_just_exited);
        assert((right_dash ? -1 : 1) * f.outer_omega_ref_rad_s > 0);
        assert(fabsf(f.hold_heading_rad) <= DASH_EXIT_MAX_RAD);
    }

    /* 第 26 步 DAP 分厘米 OR 掩码回放，按约 0.2 cm/帧合成。
     * 线上 5～6 路实线须恢复控制，不能让右侧虚线参与质心。 */
    f = seed;
    f.route.index = 26;
    f.route.dash_ins_armed = true;
    f.odometry.distance_cm = 14;
    f.reliable_position = right_dash ? -.933f : .933f;
    for (int i = 0; i < 145; ++i) {
        int cm = (int)f.odometry.distance_cm;
        bool six = cm < 21 || (cm >= 34 && cm < 40);
        uint16_t m = six ? 0x0DF8 : (cm >= 26 && cm < 33 ? 0x00F8 : 0x0CF8);
        if (!right_dash) m = six ? 0x1FB0 : (m == 0x00F8 ? 0x1F00 : 0x1F30);
        dash_frame(&f, m, 0);
        assert(f.route.index == 26 && f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);
        assert(f.state == LINE_TRACKING && f.observation.line_mask == m);
        assert(fabsf(f.reliable_position - (right_dash ? -1 : 1)*(six ? 1.866667f : 2.333333f)) < .001f);
    }
    /* 已授权的三段直边不受普通失线时距截断，空白不能更新可靠时间。 */
    for (unsigned step = 25; step <= 27; ++step) {
        f = seed;
        f.route.index = step;
        f.route.dash_ins_armed = true;
        last = f.last_reliable_ms;
        for (int i = 0; i < 165; ++i) dash_frame(&f, 0, 0);
        assert(f.state == LINE_GAP_HOLD && f.abnormal && f.last_reliable_ms == last);
        assert(f.odometry.distance_cm - f.abnormal_origin_cm > POSE_BOUNDED_LOSS_CM);
        f.last_reliable_ms = f.sample_ms - POSE_BOUNDED_LOSS_MS;
        dash_frame(&f, 0, 0);
        assert(f.state == LINE_GAP_HOLD && f.route.index == step);
        line_follow_set_gray_health(&f, false);
        for (int i = 0; i < 110 && f.state != LINE_STOPPED; ++i) dash_frame(&f, 0, 0);
        assert(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_FAULT);
    }

    /* 第三弯旧窗口 113～117 cm 内，即使断线或全排也不能积累候选。 */
    for (int k = 0; k < 2; ++k) {
        f = seed;
        f.route.dash_ins_armed = true;
        f.odometry.distance_cm = 112;
        for (int i = 0; i < 6; ++i) dash_frame(&f, 0x0180, 0);
        for (int i = 0; i < 17; ++i) {
            dash_frame(&f, k ? GRAY_MASK_ALL : 0, 0);
            assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count);
        }
        for (int i = 0; i < 6; ++i) dash_frame(&f, 0x0180, 0);
        for (int i = 0; i < 4; ++i) dash_frame(&f, 0, 0);
        assert(f.route.junctions_seen == 1);
    }

    /* 第 25 步现场 DAP。确认时 0x007F，20/40 ms 后 0x0DF8、0xFC00。
     * 记录没有中间帧，按 2 ms 补齐输入，入口速度和灰度取记录近似值。 */
    f = seed;
    f.route.index = 25;
    f.route.have_approach_center = f.route.have_approach_center_heading = false;
    f.route.approach_center_count = 0;
    f.odometry.distance_cm = 64.0f;
    f.odometry.left_speed_cm_s = 83.49f;
    f.odometry.right_speed_cm_s = 86.58f;
    f.route.arc_just_exited = true;
    f.route.line_exit_heading_rad = 0;
    dash_frame(&f, right_dash ? 0x000F : 0xF000, 0);
    assert(f.route.state == ROUTE_FOLLOW && !f.route.have_approach_center);
    assert(fabsf(f.outer_omega_ref_rad_s) <= 1.02f);
    float dir = right_dash ? -1 : 1;
    for (int i = -1; i <= 20; ++i) {
        uint16_t m = i < 10 ? (right_dash ? 0x007F : 0xFE00) :
                     i < 20 ? (right_dash ? 0x0DF8 : 0x1FB0) : (right_dash ? 0xFC00 : 0x003F);
        dash_frame(&f, m, dir * (i <= 0 ? 0 : .03f*i/20));
        if (i < 0) {
            assert(f.route.state == ROUTE_CANDIDATE);
            continue;
        }
        if (i == 0) finish_dash_braking(&f, 0);
        assert(f.route.state == ROUTE_EXECUTING && route_uses_corner_arc(&f.route));
        assert(dir*f.correction >= .8f*f.base && f.left_target_cm_s > 0 && f.right_target_cm_s > 0);
        if (i == 0) assert(fabsf(f.base - DASH_FIRST_SPEED_CM_S) < .01f);
    }
    /* 斜扫只见目标侧完整六路时，近期直线、门禁、连续帧与位移必须同时成立。 */
    f = seed;
    f.route.index = 25;
    f.odometry.distance_cm = 55;
    uint16_t outer = right_dash ? 0x003F : 0xFC00;
    dash_frame(&f, outer, 0);
    assert(f.route.state == ROUTE_FOLLOW);
    for (int i = 0; i < 4; ++i) dash_frame(&f, 0x0180, 0);
    dash_frame(&f, outer, 0);
    assert(f.route.state == ROUTE_CANDIDATE);
    dash_frame(&f, outer, 0);
    finish_dash_braking(&f, 0);
    assert(f.route.state == ROUTE_EXECUTING && f.route.junctions_seen == 1);

    /* 第二段直线向虚线侧偏移。先合成最靠守线侧两路的可靠观测，再回放
     * DAP 末 64 帧滤波掩码。保留失线计距，不能把反侧虚线当作新实线。 */
    f = seed;
    f.route.index = 26;
    f.odometry.distance_cm = 43;
    f.route.arc_just_exited = f.route.arc_anchor_valid = true;
    f.route.have_approach_center = f.route.have_approach_center_heading = false;
    f.route.approach_center_count = 0;
    f.route.line_exit_heading_rad = f.post_turn_heading_rad = 0;
    for (int i = 0; i < 5; ++i)
        dash_frame(&f, right_dash ? 0x0003 : 0xC000, dir * .26f);
    assert(dir*f.reliable_position > 6.5f && dir*f.outer_omega_ref_rad_s > .5f);
    last = f.last_reliable_ms;
    const uint16_t away_a[] = {0xC000, 0xE000, 0xF000, 0xF800, 0x7800};
    const uint16_t away_b[] = {0x0003, 0x0007, 0x000F, 0x001F, 0x001E};
    const int frames[] = {11, 30, 12, 4, 7};
    for (int k = 0; k < 5; ++k) {
        for (int i = 0; i < frames[k]; ++i) {
            dash_frame(&f, right_dash ? away_a[k] : away_b[k], 0);
            assert(f.abnormal && f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);
            assert(f.last_reliable_ms == last && dir*f.hold_heading_rad > .30f);
            assert(dir*f.hold_heading_rad <= DASH_EXIT_MAX_RAD && dir*f.outer_omega_ref_rad_s > 0);
        }
    }
    LineFollow lost = f;
    for (int i = 0; i < 110 && lost.state != LINE_STOPPED; ++i) dash_frame(&lost, dash, 0);
    assert(lost.state == LINE_STOPPED && lost.stop_reason == LINE_STOP_LOST);
    for (int i = 0; i < 3; ++i) dash_frame(&f, 0x0180, 0);
    assert(!f.abnormal && f.route.have_approach_center && f.state == LINE_TRACKING);

    /* 第 26 步 DAP 在上一弯到角后约 44.8 cm 已用 0x00FF 起转。
     * 段原点未保留，分别在通用门禁初开及探头到位前注入镜像宽带。 */
    const float probe = route[26].segment_length_cm - GRAY_FORWARD_OFFSET_CM;
    const uint16_t band = right_dash ? 0x00FF : 0xFF00;
    f = seed;
    f.route.index = 26;
    f.odometry.distance_cm = route[26].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
    for (int i = 0; i < 10; ++i) {
        dash_frame(&f, band, 0);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count && !f.route.junctions_seen);
    }
    for (int i = 0; i < 15; ++i) {
        dash_frame(&f, right_dash ? 0x0007 : 0xE000, 0);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);
    }
    f.odometry.distance_cm = probe - .5f;
    for (int i = 0; i < 2; ++i) dash_frame(&f, band, 0);
    assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count);
    dash_frame(&f, band, 0);
    assert(f.route.state == ROUTE_CANDIDATE && f.route.candidate_count == 1);
    dash_frame(&f, band, 0);
    finish_dash_braking(&f, 0);
    assert(f.route.state == ROUTE_EXECUTING && f.route.junctions_seen == 1);
    assert(dir*f.correction >= .8f*f.base && fabsf(f.base - DASH_CORNER_SPEED_CM_S) < .01f);

    /* 第 25 步最后一截虚线可能与实线合成半排。原始门禁和探头门禁
     * 之间、探头到位后 2 cm 内的同形干扰都不得给真实 L 角预存帧。 */
    f = seed;
    f.route.index = 25;
    f.odometry.distance_cm = route[25].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
    for (int i = 0; i < 10; ++i) {
        dash_frame(&f, band, 0);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count && !f.route.junctions_seen);
    }
    f.odometry.distance_cm = route[25].segment_length_cm - GRAY_FORWARD_OFFSET_CM;
    for (int i = 0; i < 10; ++i) {
        dash_frame(&f, band, 0);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.candidate_count && !f.route.junctions_seen);
    }
    f.odometry.distance_cm = route[25].segment_length_cm - route[25].arc_radius_cm;
    dash_frame(&f, band, 0);
    assert(f.route.state == ROUTE_CANDIDATE);
    dash_frame(&f, band, 0);
    finish_dash_braking(&f, 0);
    assert(f.route.state == ROUTE_EXECUTING && f.route.junctions_seen == 1);

    /* 合成漏口复现。最后 7 cm 的中心带缺一路，再见 10/11 路横臂、
     * 反光裂口或只有外六路。不能等到断线后才尝试计数。 */
    const uint16_t arms_a[] = {0x03FF, 0x07FF, 0x01FE, 0x03DF, 0x003F};
    const uint16_t arms_b[] = {0xFFC0, 0xFFE0, 0x7F80, 0xFBC0, 0xFC00};
    f = seed;
    f.route.index = 25;
    f.odometry.distance_cm = 49;
    for (int i = 0; i < 5; ++i) dash_frame(&f, 0x0180, 0);
    for (int i = 0; i < 36; ++i) dash_frame(&f, right_dash ? 0x0580 : 0x01A0, 0);
    assert(f.route.state == ROUTE_FOLLOW && f.route.have_approach_center);
    for (unsigned k = 0; k < sizeof arms_a / sizeof arms_a[0]; ++k) {
        LineFollow hit = f;
        uint16_t arm = right_dash ? arms_a[k] : arms_b[k];
        dash_frame(&hit, arm, 0);
        assert(hit.route.state == ROUTE_CANDIDATE && hit.route.candidate_count == 1);
        dash_frame(&hit, arm, 0);
        finish_dash_braking(&hit, 0);
        assert(hit.route.state == ROUTE_EXECUTING && hit.route.junctions_seen == 1);
        assert(dir * hit.correction >= .8f * hit.base);
        assert(hit.left_target_cm_s > 0 && hit.right_target_cm_s > 0);
    }
    /* 只见平行虚线、反侧半排或单帧横臂，禁止左转。漏口后不允许
     * 再沿原方向开到终点直线。保护停车不得进入低速搜口。 */
    dash_frame(&f, right_dash ? 0x03FF : 0xFFC0, 0);
    for (int i = 0; i < 12; ++i) {
        dash_frame(&f, i < 6 ? (right_dash ? 0x03C7 : 0xE3C0) : merged, 0);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);
    }
    while (f.state != LINE_STOPPED && f.odometry.distance_cm < 80) dash_frame(&f, 0x0180, 0);
    assert(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_ROUTE && !f.command.enabled);
    assert(f.route.failure == ROUTE_FAILURE_WINDOW && !f.route.navigation_recoveries);
    assert(f.odometry.distance_cm < DASH_FIRST_UNARMED_MAX_CM + .3f);

    /* 末弯的 10 路同侧宽带必须留在段末窗口内，且有新鲜的中心实线。 */
    f = seed;
    f.odometry.distance_cm = route[27].segment_length_cm - GRAY_SENSOR_HALF_SPAN_CM;
    for (int i = 0; i < 4; ++i) dash_frame(&f, merged, 0);
    assert(f.route.state == ROUTE_FOLLOW);
    for (int i = 0; i < 4; ++i) dash_frame(&f, 0x0180, 0);
    dash_frame(&f, merged, 0);
    assert(f.route.state == ROUTE_CANDIDATE);
    dash_frame(&f, merged, 0);
    finish_dash_braking(&f, 0);
    assert(f.route.state == ROUTE_EXECUTING && f.route.junctions_seen == 1);

    /* 健康断线与总线无数据必须区分。角点确认时的小幅偏航不累加到 90° 出口。 */
    for (size_t row = 25; row <= 27; ++row) {
        f = seed;
        f.route.index = row;
        f.odometry.distance_cm = route[row].segment_length_cm - GRAY_FORWARD_OFFSET_CM - 2;
        for (int i = 0; i < 11; ++i) dash_frame(&f, 0x0180, 0);
        LineFollow fault = f;
        line_follow_set_gray_health(&fault, false);
        for (int i = 0; i < 5; ++i) dash_frame(&fault, pair, 0);
        assert(fault.route.state == ROUTE_FOLLOW && !fault.route.junctions_seen);
        for (int i = 0; i < 8; ++i) dash_frame(&f, merged, drift);
        assert(f.route.state == ROUTE_FOLLOW && !f.route.junctions_seen);
        uint16_t corner = row == 26 ? (right_dash ? 0x71FF : 0xFF8E) : 0;
        dash_frame(&f, corner, drift);
        assert(f.route.state == ROUTE_CANDIDATE);
        dash_frame(&f, corner, drift);
        finish_dash_braking(&f, drift);
        assert(f.route.state == ROUTE_EXECUTING && f.route.junctions_seen == 1);
        assert(fabsf(f.route.arc_base_heading_rad) < .001f);
        assert(fabsf(f.route.arc_confirm_raw_heading_rad - drift) < .001f);
    }
}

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

#if ROUTE_SCHEME_SELECT == 7 || ROUTE_SCHEME_SELECT == 8
/* 468 图示的 18 个箭头。朝入口前方看，以 45° 为单位，右正左负。
 * 从实际编译出的转向和段距还原每个箭头，跨过交点时方向保持不变。 */
static void check_grid_468(void)
{
    static const int left_track[] = {
        -1, 1, 1, 3, -3, -1, 1, -1, -3, -1, 1, 3, 1, 3, -3, -1, 1, -1
    };
    const int mirror = ROUTE_SCHEME_SELECT == 7 ? 1 : -1;
    assert(route[6].action == CUSTOM_TURN && route[6].angle_deg == -45 * mirror);
    int heading = -mirror;
    size_t edge = 0;
    for (size_t i = 7; i <= 23; ++i) {
        const int count = i == 8 ? 2 : 1;
        assert(route[i].segment_length_cm == (i == 23 ? 26 : count == 2 ? 58 : 28));
        for (int j = 0; j < count; ++j) {
            assert(edge < sizeof left_track / sizeof left_track[0]);
            assert(heading == mirror * left_track[edge]);
            ++edge;
        }
        if (i == 23) break;
        assert(route[i].action == RIGHT || route[i].action == LEFT);
        heading += route[i].action == RIGHT ? 2 : -2;
        if (heading > 3) heading -= 8;
        if (heading < -3) heading += 8;
    }
    assert(edge == 18 && route[23].action == CUSTOM_TURN);
    assert(heading * 45 + route[23].angle_deg == 0);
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
#else
    assert(route_count == 33U);
#if ROUTE_GRID_MODE == 468
    assert(ROUTE_SCHEME_SELECT == (ROUTE_TRACK_SIDE == ROUTE_TRACK_A ? 7 : 8));
#endif
#if ROUTE_SCHEME_SELECT == 7 || ROUTE_SCHEME_SELECT == 8
    check_grid_468();
#endif
    /* Step 28 (v140_top -> U0, 94.70 cm) opens cleanly before the U0 sharp fork (150 deg). */
    {
        float gate_28_cm = route[28].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM;
        assert(gate_28_cm >= 45.0f && gate_28_cm <= 65.0f);
    }
    /* Row 2 is the high-speed straight sprint across the 60 cm U-step gap;
     * all 16 9-grid steps (rows 7..22) use small-radius rolling arcs cleanly;
     * rows 25..27 have independent cruise and corner speeds, with a strict measured entry gate;
     * rows 29..31 use three INS arcs through the crossing and onto the straight;
     * row 31 uses the return-axis projection or the segment distance;
     * all other rows keep arc_radius_cm == 0.0f. */
    assert(route[0].turn_speed == START_CORNER_SPEED_CM_S && fabsf(route[0].angle_deg) == 90);
    assert(route[1].action == INS_EXIT && route[1].angle_deg == 0);
    assert(route[28].turn_approach_cm == (ESC_ENABLED ? 7 : 6));
    assert(route[32].segment_length_cm == 675 && route[32].turn_approach_cm == 5);
    assert(route[3].junction_count == 1 && route[4].junction_count == 0);
    assert(route[3].turn_approach_cm == TRIANGLE_APPROACH_CM && route[4].segment_length_cm == TRIANGLE_LINK_CM);
    assert(route[4].angle_deg == route[3].angle_deg * .5f);
    assert(route[5].action == INS_EXIT && route[5].segment_length_cm == 18);
    assert(route[5].turn_speed == (ESC_ENABLED ? 90 : 71));
    assert(route[6].segment_length_cm == 100);
    /* B-138 DAP: no confirmed return tape. Replay both mirrors at 80 cm/s.
     * A short bar before 19 cm must not arm the exit. A missed tape must
     * use the calibrated 34 cm fallback on the historical table. */
    const RouteStep legacy_return[] = {
        ROUTE_CUSTOM_TURN(34, 160, 80, route[31].angle_deg, false, 24),
        ROUTE_STOP_SPRINT(680, 240),
    };
    {
        RoutePlanner missed;
        route_init(&missed, legacy_return, 2, NULL, NULL);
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
        assert(missed.ins_trigger_gap_samples == 0);
        assert(missed.entry_cm >= 34.5f && missed.entry_cm < 35.0f);
    }
    /* The line cannot trigger before the distance limit. Braking counts toward approach. */
    {
        RoutePlanner exit;
        route_init(&exit, legacy_return, 2, NULL, NULL);
        route_start(&exit, 0, 0);
        route_set_speed(&exit, 96, 96);
        GrayObservation edge = gray_classify(0x0007U, true, 0);
        GrayObservation line = gray_classify(0x03C0U, true, 0);
        for (unsigned i = 1; i <= 3; ++i)
            route_update_pose(&exit, edge, 32.0f + 0.2f*i, 0, 2*i, 0, 0);
        route_update_pose(&exit, line, 32.8f, 0, 8, 0, 0);
        route_update_pose(&exit, line, 33.0f, 0, 10, 0, 0);
        assert(exit.state == ROUTE_FOLLOW);
        route_update_pose(&exit, line, 34.0f, 0, 22, 0, 0);
        assert(exit.state == ROUTE_BRAKING);
        RoutePlanner timeout = exit;
        route_update_pose(&timeout, line, 34.1f, 0, 22 + JUNCTION_ENTRY_BRAKE_TIMEOUT_MS, 0, 0);
        assert(timeout.state == ROUTE_FAILED && timeout.failure == ROUTE_FAILURE_ENTRY_SPEED);
        assert(!route_recover_navigation(&timeout, 34.1f, 0, 23 + JUNCTION_ENTRY_BRAKE_TIMEOUT_MS));
        route_set_speed(&exit, 78, 78);
        route_update_pose(&exit, line, 34.2f, 0, 26, 0, 0);
        assert(exit.state == ROUTE_EXECUTING && exit.turn_approach_origin_cm == 34.0f);
        assert(exit.turn_approach_cm == .5f);
        assert(exit.ins_trigger_by_distance && exit.ins_trigger_progress_cm == 34.0f);
        assert(exit.ins_trigger_mask == line.line_mask && exit.ins_trigger_gap_samples == 0);
        route_start(&exit, 0, 30);
        assert(exit.ins_mask_by_cm[32] == 0);
        assert(exit.ins_trigger_progress_cm == 0 && exit.ins_trigger_mask == 0);
        route_set_speed(&exit, 78, 78);
        route_update_pose(&exit, gray_classify(0, true, 0), 34.1f, 0, 32, 0, 0);
        assert(exit.state == ROUTE_EXECUTING && exit.ins_trigger_by_distance);
        assert(exit.turn_approach_cm == 0.5f && exit.ins_trigger_mask == 0);
    }
    assert(route[6].turn_speed == GRID_ENTRY_SPEED_CM_S && route[23].turn_speed == 80);
    assert(route[24].turn_speed == JOG_ENTRY_SPEED_CM_S && route[28].turn_speed == EIGHT_ENTRY_SPEED_CM_S);
    assert(route[25].angle_deg == (ROUTE_SCHEME_IS_B ? -1 : 1));
    assert(route[25].angle_deg == -route[26].angle_deg && route[26].angle_deg == route[27].angle_deg);
    assert(route[25].segment_length_cm == 53 && route[26].segment_length_cm == 76);
    assert(route[27].segment_length_cm == 130 && route[31].segment_length_cm == EIGHT_RETURN_CM);
    for (size_t i = 0U; i < route_count; ++i) {
        if (i == 0U) {
            assert(route[i].corner_arc_enabled && route[i].arc_radius_cm == START_CORNER_RADIUS_CM);
        } else if (i == 2U) {
            assert(route[i].action == STRAIGHT && !route[i].corner_arc_enabled);
            assert(route[i].cruise_speed == GAP_CROSS_SPEED_CM_S && route[i].turn_speed == GAP_CROSS_SPEED_CM_S);
            assert(route[i].arc_radius_cm == 0.0f);
        } else if (i == 3U || i == 4U) {
            assert(route[i].action == HEXAGON && !route[i].corner_arc_enabled);
            assert(route[i].turn_speed == TRIANGLE_SPEED_CM_S && route[i].arc_radius_cm == (i == 3U ? TRIANGLE_RADIUS_CM : 14.43f));
        } else if (i >= 7U && i <= 22U) {
            assert(route[i].turn_speed == GRID_SPEED_CM_S && route[i].cruise_speed == (route[i].segment_length_cm == 58 ? 185 : GRID_SPEED_CM_S));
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
            const float speeds[] = {ESC_ENABLED ? 105 : 73, ESC_ENABLED ? 132 : 96, ESC_ENABLED ? 126 : 96};
            assert(route[i].turn_speed == speeds[i - 25U]);
            assert(fabsf(route[i].arc_radius_cm - 14.0f) < 1e-4f);
            assert(route[i].cruise_speed == (i == 25 ? 195 : 234) && route[i].turn_speed < route[i].cruise_speed);
            assert(route[i].angle_deg == -1.0f || route[i].angle_deg == 1.0f);
        } else if (i >= 29U && i <= 31U) {
            assert(route[i].action == HEXAGON && !route[i].corner_arc_enabled);
            assert(fabsf(route_step_hexagon_radius_cm(&route[i]) - (i == 29 ? EIGHT_UPPER_RADIUS_CM : i == 30 ? EIGHT_LOWER_RADIUS_CM : EIGHT_RETURN_RADIUS_CM)) < 1e-4f);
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
#if ROUTE_SCHEME_IS_B
    assert(fabsf(ROUTE_START_HEADING_RAD - 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 121.7934f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == RIGHT);
    assert(route[0].angle_deg < 0.0f);
    assert(route[2].action == STRAIGHT && !route[2].corner_arc_enabled);
    assert(route[3].angle_deg == 240.0f);
    assert(route[28].angle_deg == -150.0f && !route[28].corner_arc_enabled);
    assert(route[29].action == HEXAGON && route[29].angle_deg == 120.0f &&
           route[29].turn_speed == EIGHT_SPEED_CM_S);
    assert(route[30].action == HEXAGON && route[30].angle_deg == -90.0f &&
           route[30].segment_length_cm == EIGHT_CROSS_CM &&
           route[30].turn_speed == EIGHT_SPEED_CM_S);
    assert(route[31].angle_deg == -60.0f && !route[31].corner_arc_enabled &&
           route[31].action == HEXAGON && route[31].turn_approach_cm == 0 &&
           route[31].segment_length_cm == EIGHT_RETURN_CM && route[31].turn_speed == EIGHT_SPEED_CM_S);
#else
    assert(fabsf(ROUTE_START_HEADING_RAD + 0.5f * PI_F) < 1e-4f);
    assert(fabsf(ROUTE_START_Y_CM - 158.2066f) < 1e-3f);
    assert(ROUTE_REPEAT_ACTION == LEFT);
    assert(route[0].angle_deg > 0.0f);
    assert(route[2].action == STRAIGHT && !route[2].corner_arc_enabled);
    assert(route[3].angle_deg == -240.0f);
    assert(route[28].angle_deg == 150.0f && !route[28].corner_arc_enabled);
    assert(route[29].action == HEXAGON && route[29].angle_deg == -120.0f &&
           route[29].turn_speed == EIGHT_SPEED_CM_S);
    assert(route[30].action == HEXAGON && route[30].angle_deg == 90.0f &&
           route[30].segment_length_cm == EIGHT_CROSS_CM &&
           route[30].turn_speed == EIGHT_SPEED_CM_S);
    assert(route[31].angle_deg == 60.0f && !route[31].corner_arc_enabled &&
           route[31].action == HEXAGON && route[31].turn_approach_cm == 0 &&
           route[31].segment_length_cm == EIGHT_RETURN_CM && route[31].turn_speed == EIGHT_SPEED_CM_S);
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
        /* Neither the blank gap nor the next stripe may trigger an INS pivot. */
        for (int i = 0; i < 200 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f; now += 2U;
            route_update_pose(&p, gray_classify(center_mask, true, 0.0f), d, 0.0f, now, d, 0.0f);
            if (d < 48) assert(p.state == ROUTE_FOLLOW);
        }
        assert(p.state == ROUTE_EXECUTING && p.failure == ROUTE_FAILURE_NONE);
        assert(p.turn_approach_cm == .5f && p.ins_trigger_by_distance);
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

static void test_fig8_three_ins_arcs(void)
{
    /* Exercise the real A-138 table, including the final return arc and sprint. */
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

    /* Step 0: 1 cm lead -> -120 deg INS arc at the table speed (with +4 cm/s outer ripple). */
    for (int i = 0; i < 400 && p.index == 0U; ++i) {
        now += 2U;
        float v = EIGHT_SPEED_CM_S;
        float omega = (p.state == ROUTE_EXECUTING && p.hexagon.turning) ? -(v / steps[0].arc_radius_cm) : 0.0f;
        h += omega * dt;
        d += v * dt;
        x += v * dt * cosf(h);
        y += v * dt * sinf(h);
        route_set_speed(&p, v + 4.0f, v);
        route_update_pose(&p, gray_classify(0x0000U, true, 0.0f), d, h, now, x, y);
        assert(p.state != ROUTE_BRAKING && p.failure == ROUTE_FAILURE_NONE);
    }
    assert(p.index == 1U);
    assert(route_is_ins_hexagon_arc(&p));

    /* Step 1: INS straight through U3 X-crossing (feed full-white, wide branch, and blank) ->
     * must stay in ROUTE_FOLLOW until d - origin >= configured distance, then enter HEXAGON_R +90 deg without ROUTE_BRAKING. */
    float step1_origin = p.origin_cm;
    bool entered_arc1 = false;
    for (int i = 0; i < 600 && p.index == 1U; ++i) {
        now += 2U;
        float v = EIGHT_SPEED_CM_S;
        float omega = (p.state == ROUTE_EXECUTING && p.hexagon.turning) ? (v / steps[1].arc_radius_cm) : 0.0f;
        h += omega * dt;
        d += v * dt;
        x += v * dt * cosf(h);
        y += v * dt * sinf(h);
        uint16_t mask = (i % 3 == 0) ? 0xFFFFU : ((i % 3 == 1) ? 0xFF00U : 0x0000U);
        route_set_speed(&p, v + 4.0f, v + 2.0f);
        route_update_pose(&p, gray_classify(mask, true, 0.0f), d, h, now, x, y);
        assert(p.state != ROUTE_BRAKING && p.failure == ROUTE_FAILURE_NONE);
        if (p.state == ROUTE_EXECUTING) {
            if (!entered_arc1) {
                assert(d - step1_origin >= steps[1].segment_length_cm - 0.1f);
                entered_arc1 = true;
            }
        }
    }
    assert(entered_arc1);
    assert(p.index == 2U);
    assert(route_is_ins_hexagon_arc(&p));
    assert(fabsf(h - 120.0f * PI_F / 180.0f) < 0.12f);
    /* 模拟入口横轴。短横线、全白或空白都不能结束末弧及直线保持。 */
    p.return_axis_valid = true;
    p.return_dy = 1;
    p.return_d = y - (EIGHT_RETURN_PROJECTION_CM - 16.0f);
    float start = p.origin_cm;
    float end_arc = 0;
    bool tested_heading = false;
    for (int i = 0; i < 500 && p.index == 2U; ++i) {
        now += 2U;
        float v = EIGHT_SPEED_CM_S;
        if (p.state == ROUTE_EXECUTING && p.hexagon.turning)
            h = fminf(PI_F, h + v * dt / EIGHT_RETURN_RADIUS_CM);
        d += v * dt;
        x += v * dt * cosf(h);
        y += v * dt * sinf(h);
        route_set_speed(&p, v, v);
        /* 离弧 12 cm 前交替横杠和短线，之后持续提供居中回程线。 */
        bool aligned = end_arc && d - end_arc >= EIGHT_ALIGN_CM;
        route_update_pose(&p, gray_classify(aligned || i%2 ? 0x03c0 : 0xffff, true, 0), d, h, now, x, y);
        if (p.state == ROUTE_CLEARING && !end_arc) end_arc = d;
        if (end_arc && d - end_arc < EIGHT_ALIGN_CM) {
            assert(p.index == 2U && p.return_axis_valid);
            if (!tested_heading) {
                RoutePlanner late = p;
                route_update_pose(&late, gray_classify(0x03c0, true, 0), end_arc + EIGHT_ALIGN_CM + .1f,
                                  PI_F - .15f, now + 200, x, y);
                assert(late.state == ROUTE_CLEARING && late.index == 2 && late.return_axis_valid);
                route_update_pose(&late, gray_classify(0, true, 0), end_arc + EIGHT_RETURN_CAPTURE_MAX_CM + 1,
                                  PI_F - .15f, now + 400, x, y);
                assert(late.state == ROUTE_FAILED && !route_recover_navigation(&late, d, h, now + 402));
                tested_heading = true;
            }
        }
    }
    assert(tested_heading && end_arc > start && d - end_arc >= EIGHT_ALIGN_CM);
    assert(p.index == 3U && !p.return_axis_valid && p.state == ROUTE_FOLLOW && route_is_stop_sprint(&p));
    assert(p.post_turn_slow && p.ins_trigger_by_distance);
    assert(p.ins_trigger_progress_cm >= EIGHT_RETURN_MIN_CM && p.ins_trigger_progress_cm < EIGHT_RETURN_CM);
}
#endif

int main(void)
{
    check_selected_scheme_table();
#if ROUTE_SCHEME_SELECT != 0
    test_start_corner();
    test_triangle_offset_entry();
    test_return_tangent();
    test_tight_return();
    test_u_split_exit();
    test_triangle_gates();
    test_grid_first_cross();
    test_grid_handoffs();
    test_grid_468_left_arm();
    test_grid_entry_y();
    test_triangle_simulation();
    test_grid_approach_split_lane();
    test_grid_edge_clear();
    test_dap_jog_and_return();
    test_last_dash_dropout();
    test_grid_exit_axis_and_split();
    test_keep_ins_steering();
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
    test_fig8_three_ins_arcs();
#endif
    printf("PASS finals_routes (scheme=%d side=%d grid=%d steps=%zu)\n",
           ROUTE_SCHEME_SELECT, ROUTE_TRACK_SIDE, ROUTE_GRID_MODE, route_count);
    return 0;
}
