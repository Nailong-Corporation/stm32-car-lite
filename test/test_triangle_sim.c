/* 500 Hz 闭环仿真。三角形以交叉 X 为原点，起点倒角以首弯为原点。
 * 电机响应取自 stm32car_simulator 的 advanceWheel。默认模拟滚动与首弯响应滞后，
 * 也可用外部摩擦模型联仿，不能替代实车标定。 */
#include "line_follow.h"
#include "esc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DT 0.002
#define MIRROR (ROUTE_SCHEME_IS_B ? -1.0 : 1.0)

static double wheel(double v, float pwm, bool drive, double throttle)
{
    double tau = !drive ? .350 : (pwm == 0 ? .045 : .040);
    double free_speed = drive ? pwm * VEHICLE_MAX_SPEED_CM_S / 255.0 : 0;
    double change = (free_speed - v) * (1 - exp(-DT / tau));
    return fmax(0, v + fmax(-(700 + 220*throttle)*DT, fmin(1200*DT, change)));
}

static bool on_tape(double x, double y, double x1, double y1, double x2, double y2, double width)
{
    double a = x2 - x1, b = y2 - y1;
    double t = fmax(0, fmin(1, ((x-x1)*a + (y-y1)*b) / (a*a + b*b)));
    return hypot(x-x1-t*a, y-y1-t*b) <= width/2;
}

/* 发车局部坐标，x 向前，y 向弯内。直道 50 cm、斜边 15 cm、横段 30 cm，
 * 17 cm 前伸的探头有可能在首弯结束前就扫过第二弯。 */
static bool start_tape(double x, double y, double width)
{
    const double c = 15 / sqrt(2);
    return on_tape(x, y, -50, -15, -50, 15, width) ||
           on_tape(x, y, -50, 0, 0, 0, width) ||
           on_tape(x, y, 0, 0, c, c, width) ||
           on_tape(x, y, c, c, c, c+30, width) ||
           on_tape(x, y, c-60, c+30, c, c+30, width) ||
           on_tape(x, y, c-60, c+90, c, c+90, width) ||
           on_tape(x, y, c, c+90, c, c+180, width);
}

typedef enum {
    TRIANGLE_VISIBLE, TRIANGLE_HIDDEN, TRIANGLE_LEFT, TRIANGLE_RIGHT, TRIANGLE_EXIT_LEFT, TRIANGLE_EXIT_RIGHT, START_BOX,
    GRID_FULL, GRID_SLIP, GRID_468_SPLIT, GRID_SECOND_CROSS, GRID_SECOND_LATE, GRID_ENTRY, GRID_ENTRY_GAP, GRID_OVERLAP,
    SIDE_DASH, SIDE_DASH_LOSS, SIDE_DASH_LAG, SIDE_DASH_EARLY, SIDE_DASH_DRIFT
} Scenario;

static bool full_grid(Scenario scene)
{
    return scene == GRID_FULL || scene == GRID_SLIP || scene == GRID_468_SPLIT ||
           scene == GRID_SECOND_CROSS || scene == GRID_SECOND_LATE;
}

static bool side_dash_scene(Scenario scene)
{
    return scene == SIDE_DASH || scene == SIDE_DASH_LOSS || scene == SIDE_DASH_LAG ||
           scene == SIDE_DASH_EARLY || scene == SIDE_DASH_DRIFT;
}

/* 第 24 步角点为原点。虚线长 3 cm，空 3 cm，两端各留 8 cm。
 * 加扰时缩小线距，并在实线上遮几段 3 cm，覆盖只见虚线和连成宽带两种情况。 */
static bool dash_tape(double along, double across, double length, double w, double spacing)
{
    return along >= 8 && along < length-8 && fmod(along-8, 6) < 3 && fabs(across-spacing) <= w/2;
}

static bool jog_tape(double u, double v, double w, bool loss)
{
    double spacing = loss ? 3 : 4.5;
    if (dash_tape(v, u, 80, w, spacing) || dash_tape(u, v-80, 87.4, w, spacing) ||
        dash_tape(80-v, u-87.4, 140, w, spacing)) return true;
    if (loss && ((v >= 34 && v < 37) || (v >= 52 && v < 55) ||
                 (u >= 40 && u < 43 && v > 65) || (v < -12 && v >= -15))) return false;
    return on_tape(u,v, -30,0, 0,0, w) || on_tape(u,v, 0,0, 0,80, w) ||
           on_tape(u,v, 0,80, 87.4,80, w) || on_tape(u,v, 87.4,80, 87.4,-60, w) ||
           on_tape(u,v, 87.4,-60, 170,-60, w);
}

/* 以 D_L 为原点，沿入口直线向前为 x。绘制整张网格，保留应当直穿的交点。 */
static bool grid_tape(double x, double y, double width)
{
    const double exit_x = 120*sqrt(2);
    if (on_tape(x,y, -150,0, 0,0, width) ||
        on_tape(x,y, exit_x,0, exit_x+30,0, width) ||
        on_tape(x,y, exit_x+30,0, exit_x+30,80, width)) return true;
    const double r = (x+y)/sqrt(2), c = (x-y)/sqrt(2);
    for (int i = 0; i <= 120; i += 40)
        if (on_tape(r,c, i,0, i,120, width) || on_tape(r,c, 0,i, 120,i, width)) return true;
    return false;
}

static uint16_t sample(double x, double y, double h, double width, Scenario scene)
{
    double b = -27.4/sqrt(3), grid = b + 150;
    uint16_t mask = 0;
    for (unsigned i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
        double lateral = i*GRAY_SENSOR_PITCH_CM - GRAY_SENSOR_HALF_SPAN_CM;
        double u = x + GRAY_FORWARD_OFFSET_CM*cos(h) - lateral*sin(h);
        double v = MIRROR*(y + GRAY_FORWARD_OFFSET_CM*sin(h) + lateral*cos(h));
        if (full_grid(scene) || scene == GRID_ENTRY || scene == GRID_ENTRY_GAP || scene == GRID_OVERLAP) {
            if (grid_tape(u, v, width)) mask |= (uint16_t)(1U << i);
            continue;
        }
        if (side_dash_scene(scene)) {
            if (jog_tape(u, v, width, scene == SIDE_DASH_LOSS)) mask |= (uint16_t)(1U << i);
            continue;
        }
        if (scene == START_BOX ? start_tape(u, v, width) :
            on_tape(u, v, -178.4, 0, -148.4, 0, width) ||
            on_tape(u, v, -148.4, 0, -148.4, 60, width) ||
            on_tape(u, v, -88.4, 60, -88.4, 0, width) ||
            on_tape(u, v, -88.4, 0, 50, 0, width) ||
            on_tape(u, v, 50, 0, 25, -25*sqrt(3), width) ||
            on_tape(u, v, 25, -25*sqrt(3), b, 27.4, width) ||
            on_tape(u, v, b, 27.4, grid, 27.4, width) ||
            on_tape(u, v, grid, 27.4, grid+40, 67.4, width) ||
            on_tape(u, v, grid, 27.4, grid+40, -12.6, width))
            mask |= (uint16_t)(1U << i);
    }
    return mask;
}

static unsigned peak_triangle_ms;
static double peak_diagonal, peak_tangent, peak_exit;

static void simulate(double model, double width, double y, Scenario scene, double h)
{
    bool from_box = scene == START_BOX;
    bool hide_triangle = scene == TRIANGLE_HIDDEN;
    bool jog = side_dash_scene(scene);
    bool entry = scene == GRID_ENTRY || scene == GRID_ENTRY_GAP || scene == GRID_OVERLAP;
    bool grid = full_grid(scene) || entry;
    double x = grid ? -100 : from_box ? -73 : jog ? -24 : -174, omega = 0;
    const float initial_throttle = !ESC_ENABLED ? 0.0f : from_box ? ESC_PRECHARGE_THROTTLE : ESC_CRUISE_THROTTLE;
#ifdef TRIANGLE_FRICTION
    /* 每轮首帧发出位置和随机种子，后续以轮速换取摩擦模型积分的真实位姿。 */
    printf("start %.9g %.9g %.9g %.9g %.9g\n", x, y, model, initial_throttle, h);
#endif
    EscRamp fan = {.active = true, .precharge_done = true, .throttle = initial_throttle};
    double vl = grid ? 100 : from_box ? 0 : jog ? 90 : 220, vr = vl, dl = 0, dr = 0;
#ifndef TRIANGLE_FRICTION
    double speed = vl;
#endif
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow f;
    line_follow_init(&f, cal, route, route_count, NULL, NULL);
    f.route.start_x_cm = f.route.start_y_cm = f.route.start_heading_rad = 0;
    GraySensor gray;
    gray_sensor_init(&gray);
    EncoderCounts counts = {0};
    for (unsigned t = 2; t <= 10; t += 2)
        line_follow_update_heading_sample(&f, gray_classify(from_box ? 0 : 0x0180, true, 0),
                                          counts, t, DT, t == 10, HEADING_SAMPLE_OK, h);
    if (from_box) {
        assert(f.start_line_seeking);
    } else {
        assert(f.state == LINE_TRACKING);
        f.route.index = grid ? 6 : jog ? 24 : 2;
        f.route.final_segment_active = true;
        f.odometry.left_speed_cm_s = f.odometry.right_speed_cm_s = vl;
        f.left_target_cm_s = f.right_target_cm_s = f.base = vl;
        f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    }
    bool start_arc = false, aligned = false, checked_braking = false;
    unsigned jog_arcs = 0;
    bool injected = false;
    unsigned arcs = 0, fast_arcs = 0, entry_ms = 0;
    double max_gap_rise = 0;
    bool grid_entered = false;
    double exit_error = INFINITY, diagonal = 0, tangent = -INFINITY;
    unsigned first_arc_ms = 0;
    size_t grid_step = 6;
    double nearest_corner = INFINITY;
    for (unsigned t = 12; t < (grid ? 18000U : 6000U); t += 2) {
        RoutePlanner *p = &f.route;
        /* 将第一弯离口的实际横偏设为向虚线侧 4.5 cm，并令实车朝向与
         * 估计值相差 0.15 rad。只改变仿真底盘，控制器仍读原惯导航向。 */
        if (scene == SIDE_DASH_DRIFT && !injected && p->index == 25 && p->state == ROUTE_CLEARING) {
            y = MIRROR * (80 + 4.5);
            injected = true;
        }
        /* 到达锐角出口时只横移车身，不改惯导和传感器。 */
        if (!injected && p->index == 5 && (scene == TRIANGLE_EXIT_LEFT || scene == TRIANGLE_EXIT_RIGHT)) {
            y = MIRROR * 27.4 + (scene == TRIANGLE_EXIT_LEFT ? -6.0 : 6.0);
            injected = true;
        }
        double actual_h = h + (scene == SIDE_DASH_DRIFT && injected ? MIRROR * .15 : 0);
        uint16_t mask = sample(x, y, actual_h, width, scene);
        /* B468 的 G(3,1) 前遮住 S4、S5。过口 6 cm 后恢复，保留 7 号格顶角。 */
        if (scene == GRID_468_SPLIT && p->index == 19 && (x - MIRROR*y)/sqrt(2) > 34)
            mask &= ~0x0030U;
        /* 保留原赛道真角点，只在第二条虚线通用门禁刚开启时注入 2 cm 假分支。 */
        if (scene == SIDE_DASH_EARLY && p->index == 26) {
            float remaining = route[26].segment_length_cm - (f.odometry.distance_cm - p->origin_cm);
            if (remaining <= ROUTE_GATE_LOOKAHEAD_CM && remaining > ROUTE_GATE_LOOKAHEAD_CM - 2) {
                mask = MIRROR > 0 ? 0x00FF : 0xFF00;
                injected = true;
            }
        }
        /* 合成入口尖端遮挡，后续两臂仍由真实网格几何生成。 */
        if (scene == GRID_ENTRY_GAP && p->index == 6 && x + GRAY_FORWARD_OFFSET_CM >= 0 &&
            x + GRAY_FORWARD_OFFSET_CM <= 3.1) {
            mask = 0;
            injected = true;
        }
        if (hide_triangle && entry_ms && p->index < 5) mask = 0;
        GrayObservation o = gray_sensor_update(&gray, GRAY_INVERT_ENABLED ? (uint16_t)~mask : mask,
                                                line_follow_have_recent_position(&f, t), f.reliable_position);
        counts.left = (uint16_t)((int)(dl/f.odometry.left_cm_per_count)*ENCODER_LEFT_SIGN);
        counts.right = (uint16_t)((int)(dr/f.odometry.right_cm_per_count)*ENCODER_RIGHT_SIGN);
        line_follow_set_imu_yaw_rate(&f, true, omega);
        bool crossing = from_box && p->index == 2 && p->state == ROUTE_EXECUTING;
        float previous_base = f.base;
        line_follow_update_heading_sample(&f, o, counts, t, DT, false, HEADING_SAMPLE_OK, h);
        if (crossing && p->index == 2 && p->state == ROUTE_EXECUTING)
            max_gap_rise = fmax(max_gap_rise, (f.base - previous_base) / DT);
        if (f.state == LINE_STOPPED || p->state == ROUTE_RECOVERING || p->failure)
            fprintf(stderr, "box %d model %.3f width %.1f t %u row %zu stop %d failure %d mask %04x\n",
                    from_box, model, width, t, p->index, f.stop_reason, p->failure, (unsigned)mask);
        assert(f.state != LINE_STOPPED && p->state != ROUTE_RECOVERING && !p->failure);
        if (scene == SIDE_DASH_EARLY && p->index == 26 &&
            f.odometry.distance_cm - p->origin_cm < route[26].segment_length_cm - GRAY_FORWARD_OFFSET_CM)
            assert(p->state == ROUTE_FOLLOW && p->junctions_seen == 0);
        if (jog && p->state == ROUTE_EXECUTING && p->index < 28) {
            assert(route_uses_corner_arc(p) && !p->passing_junction && p->junctions_seen == 1);
            jog_arcs |= 1U << (p->index - 24);
        }
        if (scene == SIDE_DASH_DRIFT && p->index == 26 && x >= 54 && x < 55)
            assert(fabs(y*MIRROR - 80) < 2.5 && p->state == ROUTE_FOLLOW);
        if (jog && p->index == 28) {
            if (scene == SIDE_DASH_EARLY || scene == SIDE_DASH_DRIFT) assert(injected);
            assert(jog_arcs == 15 && fabs(actual_h) < .16 && fabs(x-103) < 10);
            assert(fabs(y*MIRROR + 60) < GRAY_SENSOR_HALF_SPAN_CM);
            return;
        }
        if (from_box && p->index == 0 && p->state == ROUTE_EXECUTING && p->arc_active) {
            assert(route_uses_corner_arc(p) && !p->passing_junction && p->junctions_seen == 1);
            assert(f.left_target_cm_s > 0 && f.right_target_cm_s > 0);
            start_arc = true;
        }
        if (from_box && p->index == 1) {
            assert(start_arc && fabs(MIRROR*h - 1.57079633) < .25);
            aligned = true;
        }
        if (from_box && p->index == 3) {
            /* 必须完成单弧、回正并真正跨过 U 后捕线。 */
            assert(start_arc && aligned && route_is_narrow_line(o));
            assert(fabs(max_gap_rise - (ESC_ENABLED ? 1425 : 825)) < .1);
            assert(MIRROR*y > 82 && MIRROR*y < 94);
            assert(fabs(x - 15/sqrt(2)) < GRAY_SENSOR_HALF_SPAN_CM);
            assert(fabs(MIRROR*h - 1.57079633) < .15);
            return;
        }
        if (p->index == 3 && p->state == ROUTE_FOLLOW) {
            float progress = f.odometry.distance_cm - p->origin_cm;
            if (progress >= 40 && progress < 41) {
                /* 捕线后没有上一弯的轮轴前移，40 cm 处仍有约 10 cm 制动余量。 */
                float limit = route[3].turn_speed;
                float cap = sqrtf(limit*limit + 2*BRAKING_SAFE_DECEL_CM_S2*(50-progress));
                assert(f.braking_active && fabsf(f.braking_slew.speed - cap) < .01f);
                checked_braking = true;
            }
        }
        if (p->index == 3 && p->state == ROUTE_EXECUTING && !entry_ms) {
            assert(checked_braking);
            /* 探头距 X 仍有余量。两次穿过 X 均不能依赖灰度触发。 */
            assert(x < -GRAY_FORWARD_OFFSET_CM - GRAY_SENSOR_HALF_SPAN_CM);
            assert(!p->triangle_x_corrected);
            entry_ms = t;
            /* 接管后车身横移，航向和编码器不变。仅白线能观测到这个误差。 */
            if (scene == TRIANGLE_LEFT) y = -4.5;
            if (scene == TRIANGLE_RIGHT) y = 4.5;
        }
        if (p->index >= 3 && p->index <= 4 && p->hexagon.turning) {
            assert(!p->turn_approaching && f.left_target_cm_s > 0 && f.right_target_cm_s > 0);
#if ESC_ENABLED
            assert(line_follow_recommended_esc_throttle(&f) == ESC_FAST_ARC_THROTTLE);
#endif
            arcs |= 1U << (p->index - 3);
            double axle = (f.left_target_cm_s + f.right_target_cm_s) * .5;
            double target = ESC_ENABLED ? 163.8 : 129.22;
            assert(axle <= target + .01);
            if (fabs(axle - target) < .01) fast_arcs |= 1U << (p->index - 3);
        }
        /* 轨迹参考向起点平移 4 cm。实体胶带、入口 X 和出口捕线判据保持原坐标。 */
        double reference_x = x + 4;
        if (p->index == 3 && p->hexagon.turning) {
            if (!first_arc_ms) first_arc_ms = t;
            /* 到 R-Apex 斜边的有符号距离，最外点应贴近切线。 */
            tangent = fmax(tangent, (reference_x - 50)*sqrt(3)/2 - MIRROR*y/2);
        }
        if (p->index == 4 && !p->hexagon.turning && p->state != ROUTE_CLEARING) {
            /* 整条弧间直线到 Apex-X-B 的法向距离。 */
            diagonal = fmax(diagonal, fabs(reference_x*sqrt(3)/2 + MIRROR*y/2));
        }
        if (entry) {
            double sign = copysign(1, route[6].angle_deg);
            if (p->index == 6 && p->state == ROUTE_EXECUTING && !grid_entered) {
                assert(x > -19 && x < -9 && route_uses_corner_arc(p));
                assert(p->junctions_seen == 1 && !p->passing_junction);
                grid_entered = true;
            }
            if (!arcs && ((p->index == 6 && p->state == ROUTE_CLEARING) || p->index == 7)) {
                assert(grid_entered && sign*(h-p->arc_base_heading_rad) >= .78539);
                arcs = 1;
            }
            if (p->index == 7)
                nearest_corner = fmin(nearest_corner, hypot(x-40/sqrt(2), y-sign*40/sqrt(2)));
            if (p->index == 7 && p->state == ROUTE_EXECUTING && arcs == 1) {
                /* 也要在格点之前起转，不能从另一边经过后再碰到相邻格。 */
                assert(x + sign*y < 40*sqrt(2));
                /* 拒绝漏掉首格后，拿更远的交点补数。 */
                assert(hypot(x-40/sqrt(2), y-sign*40/sqrt(2)) < 22);
                assert(fabs(h-sign*.785398) < .16);
                arcs = 2;
            }
            if (p->index == 8) {
                assert(arcs == 2 && nearest_corner < 15 && (scene != GRID_ENTRY_GAP || injected));
#if BLACKBOX_LOG_ENABLED
                const TurnExitDiagnostics *log = &f.turn_exit[6];
                assert(log->capture_seen && log->capture_mask && log->valid && log->handed_off);
                assert(log->confirm_progress_cm >= 77 && log->confirm_progress_cm < 91);
                assert(log->clearing_turn_rad >= .78539f && log->handoff_ms >= log->clearing_ms);
                if (scene == GRID_OVERLAP) {
                    assert(log->handoff_ms == log->clearing_ms && log->handoff_mask == log->clearing_mask);
                    assert(f.turn_exit[7].capture_ms > log->handoff_ms);
                }
                assert(f.turn_exit[7].handed_off && f.turn_exit[7].confirm_progress_cm >= 5 &&
                       f.turn_exit[7].confirm_progress_cm < route[7].segment_length_cm);
#endif
                return;
            }
        } else if (grid) {
            /* 每步检查轮轴轨迹是否经过目标角点附近，排除漏口后绕相邻格。 */
            /* A/B 共用格点坐标。独立于固件里程表，直穿段必须越过中间交点。 */
            static const int corners[][2] = {
#if ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 4
                {0,0}, {0,1}, {1,1}, {1,0}, {0,0}, {0,1}, {1,1}, {1,2}, {0,2},
                {0,3}, {1,3}, {1,2}, {3,2}, {3,1}, {2,1}, {2,2}, {3,2}, {3,3}
#elif ROUTE_SCHEME_SELECT == 2 || ROUTE_SCHEME_SELECT == 5
                {0,0}, {1,0}, {1,1}, {2,1}, {2,0}, {1,0}, {1,2}, {0,2}, {0,3},
                {1,3}, {1,2}, {2,2}, {2,3}, {3,3}, {3,2}, {2,2}, {2,3}, {3,3}
#elif ROUTE_SCHEME_SELECT == 3 || ROUTE_SCHEME_SELECT == 6
                {0,0}, {1,0}, {1,1}, {2,1}, {2,0}, {1,0}, {1,1}, {0,1}, {0,2},
                {1,2}, {1,1}, {2,1}, {2,2}, {3,2}, {3,1}, {2,1}, {2,3}, {3,3}
#else
                {0,0}, {0,1}, {2,1}, {2,0}, {1,0}, {1,1}, {2,1}, {2,2}, {1,2},
                {1,3}, {2,3}, {2,2}, {3,2}, {3,1}, {2,1}, {2,2}, {3,2}, {3,3}
#endif
            };
            const int *corner = corners[grid_step - 6];
            double r = (x+MIRROR*y)/sqrt(2), c = (x-MIRROR*y)/sqrt(2);
            nearest_corner = fmin(nearest_corner, hypot(r-40*corner[0], c-40*corner[1]));
            if (p->state == ROUTE_EXECUTING && !p->passing_junction && !arcs) {
                /* 先验上一个格点确定来向，防止从目标另一侧回绕也被算成通过。 */
                if (grid_step > 6) {
                    const int *prev = corners[grid_step - 7];
                    double lead = (40*corner[0]-r)*(corner[0]-prev[0]) +
                                  (40*corner[1]-c)*(corner[1]-prev[1]);
                    assert(lead > 0 && hypot(40*corner[0]-r,40*corner[1]-c) < 28);
                }
                arcs = 1;
            }
            if (p->index != grid_step) {
                assert(arcs == 1);
                arcs = 0;
#if BLACKBOX_LOG_ENABLED
                const TurnExitDiagnostics *log = &f.turn_exit[grid_step];
                assert(log->capture_seen && log->valid && log->handed_off);
                assert(log->capture_mask && log->capture_ms < log->clearing_ms);
                if (scene == GRID_SECOND_CROSS && grid_step == 7) {
                    assert(log->clearing_mask == GRAY_MASK_ACTIVE && log->handoff_ms == log->clearing_ms);
                }
                if (scene == GRID_SECOND_LATE && grid_step == 7)
                    assert(log->handoff_ms - log->clearing_ms <= 6U);
                if ((scene == GRID_SECOND_CROSS || scene == GRID_SECOND_LATE) && grid_step == 8)
                    assert(log->capture_ms > f.turn_exit[7].handoff_ms &&
                           log->confirm_progress_cm < route[8].segment_length_cm);
                assert(log->confirm_progress_cm + ROUTE_GATE_LOOKAHEAD_CM >=
                       route[grid_step].segment_length_cm - .001f);
#endif
                assert(p->index == grid_step + 1 && p->index <= 24);
                assert(nearest_corner < 15);
                nearest_corner = INFINITY;
                grid_step = p->index;
            }
            if (grid_step == 24) {
                assert(fabs(y) < GRAY_SENSOR_HALF_SPAN_CM && cos(h) > .98);
                return;
            }
        }
        if (!grid && p->index == 6 && !isfinite(exit_error)) {
            exit_error = fabs(y*MIRROR - 27.4);
            assert(entry_ms && first_arc_ms > entry_ms && arcs == 3 && fast_arcs == 3);
            /* 首弧开始至出口重新捕线，包含穿 X 和末弧后直行。 */
            unsigned elapsed = t - first_arc_ms;
            if (elapsed > peak_triangle_ms) peak_triangle_ms = elapsed;
            bool exit_shift = scene == TRIANGLE_EXIT_LEFT || scene == TRIANGLE_EXIT_RIGHT;
            assert(elapsed < (ESC_ENABLED ? 1800U : 2200U) + (exit_shift ? 200U : 0U));
            assert(t - entry_ms < 3500);
            assert(!hide_triangle || !p->triangle_x_corrected);
            if (diagonal > 4.0 || fabs(tangent) > 4.0 || exit_error >= 3)
                fprintf(stderr, "seed %.2f width %.1f hidden %d tangent %.2f diagonal %.2f exit %.2f\n",
                        model, width, hide_triangle, tangent, diagonal, exit_error);
            assert(diagonal <= 4.0 && fabs(tangent) <= 4.0);
            peak_diagonal = fmax(peak_diagonal, diagonal);
            peak_tangent = fmax(peak_tangent, fabs(tangent));
            peak_exit = fmax(peak_exit, exit_error);
            if (exit_shift) assert(injected && p->triangle_exit_valid);
            assert(x > 20 && x < 50 && exit_error < 3);
            double tolerance = exit_shift ?
                               ROUTE_WAYPOINT_EXIT_ANGLE_RAD : 0.06;
            assert(fabs(h*MIRROR + 6.2831853) < tolerance && route_is_narrow_line(o));
        }
        if (!grid && p->index == 6 && p->state == ROUTE_EXECUTING && !grid_entered) {
            assert(x > 109 && x < 130 && route_uses_corner_arc(p));
            grid_entered = true;
        }
        if (!grid && p->index == 7) {
            assert(grid_entered && isfinite(exit_error) && x > 130 && x < 150);
            assert(fabs(h*MIRROR + 6.2831853 - MIRROR*route[6].angle_deg*0.01745329) < .15);
            return;
        }

        bool drive = f.command.enabled && (f.command.left != 0 || f.command.right != 0);
        double throttle = esc_ramp_update(&fan, ESC_ENABLED, line_follow_recommended_esc_throttle(&f),
                                          ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, DT);
        double nl = wheel(vl, f.command.left, drive, throttle);
        double nr = wheel(vr, f.command.right, drive, throttle);
        double l = .5*(vl+nl)*DT, r = .5*(vr+nr)*DT;
        dl += l;
        dr += r;
#ifdef TRIANGLE_FRICTION
        printf("step %.9g %.9g %.9g %.9g %.9g %u %zu %d\n",
               vl, nl, vr, nr, throttle, t, p->index, (int)p->state);
        fflush(stdout);
        int n = scanf("%lf %lf %lf %lf", &x, &y, &h, &omega);
        assert(n == 4);
#else
        double rolling_speed = .5*(l+r)/DT;
        double rolling_yaw = model*(l-r)/(DT*WHEEL_TRACK_CM);
        if ((scene == SIDE_DASH_LAG || scene == SIDE_DASH_DRIFT) && p->index == 25 && p->state == ROUTE_EXECUTING) {
            /* 合成偏航滞后，检验第一段旁虚线末端起转与下一段捕线。 */
            speed = rolling_speed;
            omega += (rolling_yaw - omega)*DT/(DT + .060);
        } else if ((scene == GRID_SECOND_CROSS || scene == GRID_SECOND_LATE) && p->index == 7) {
            /* 只在首格施加低偏航增益和 30% / 35% 前冲，随后恢复正常滚动直到出格。 */
            speed = rolling_speed * (p->state == ROUTE_EXECUTING && p->arc_active ?
                                      (scene == GRID_SECOND_LATE ? 1.30 : 1.35) : 1);
            omega = .40*(l-r)/(DT*WHEEL_TRACK_CM);
        } else if (scene == GRID_SLIP && p->index >= 7) {
            /* 格内每一弯都前冲，整个格内保留偏航滞后，编码器仍按轮速计。 */
            speed = rolling_speed * (p->state == ROUTE_EXECUTING && p->arc_active ? 1.15 : 1);
            omega += (rolling_yaw - omega)*DT/(DT + .030);
        } else if (entry && p->index == 6 && model < 1) {
            speed = rolling_speed;
            /* 合成纵向滑移，轴位移超过轮速积分，探头在入口到角时扫到首格。 */
            if (scene == GRID_OVERLAP && p->state == ROUTE_EXECUTING && p->arc_active)
                speed *= 1.30;
            omega += (rolling_yaw - omega)*DT/(DT + .020);
        } else if (from_box && model < .6) {
            /* 合成低抓地扰动。内轮降速后车身仍前冲，偏航滞后，编码器按原轮速计数。 */
            speed += (rolling_speed - speed)*DT/(DT + .045);
            omega += (rolling_yaw - omega)*DT/(DT + .070);
        } else {
            speed = rolling_speed;
            omega = rolling_yaw;
        }
        x += speed*DT*cos(actual_h + omega*.5*DT);
        y += speed*DT*sin(actual_h + omega*.5*DT);
        h += omega*DT;
#endif
        vl = nl;
        vr = nr;
    }
    assert(0 && "did not reach simulation endpoint");
}

#ifdef TRIANGLE_FRICTION
int main(void)
{
    for (int seed = 0; seed <= 10; ++seed)
        for (int offset = -1; offset <= 1; ++offset)
            for (int width = 0; width < 2; ++width)
                for (int hide = 0; hide < 2; ++hide)
                    simulate(seed, 2.0 + .5*width, offset, hide ? TRIANGLE_HIDDEN : TRIANGLE_VISIBLE, 0);
    printf("PASS triangle friction scheme %d, 132 runs, max %u ms, peak tangent/diagonal/exit %.2f/%.2f/%.2f cm\n",
           ROUTE_SCHEME_SELECT, peak_triangle_ms, peak_tangent, peak_diagonal, peak_exit);
    for (int seed = 0; seed <= 10; ++seed)
        for (int offset = -1; offset <= 1; ++offset)
            for (int width = 0; width < 2; ++width)
                for (int yaw = -1; yaw <= 1; ++yaw)
                    simulate(seed, 2.0 + .5*width, offset, START_BOX, .05*yaw);
    printf("PASS start 90 degree arc friction scheme %d, 198 runs\n", ROUTE_SCHEME_SELECT);
    return 0;
}
#else
void test_triangle_exit_recovery(void)
{
    simulate(ODOMETRY_HEADING_SCALE, 2.5, 0, TRIANGLE_EXIT_LEFT, 0);
    simulate(ODOMETRY_HEADING_SCALE, 2.5, 0, TRIANGLE_EXIT_RIGHT, 0);
}

void test_triangle_simulation(void)
{
    for (int model = 0; model < 2; ++model)
        for (int width = 0; width < 3; ++width)
            for (int offset = -1; offset <= 1; ++offset) {
                simulate(model ? 1 : ODOMETRY_HEADING_SCALE, 2 + .5*width, offset, GRID_FULL, 0);
                simulate(model ? 1 : ODOMETRY_HEADING_SCALE, 2 + .5*width, offset, GRID_SLIP, 0);
            }
#if ROUTE_SCHEME_SELECT == 8
    simulate(ODOMETRY_HEADING_SCALE, 2, 0, GRID_468_SPLIT, 0);
    printf("PASS B468 split left arm at G(3,1), steps 6..24\n");
#endif
    printf("PASS grid scheme %d, 36 runs, steps 6..24\n", ROUTE_SCHEME_SELECT);
#if ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 4
    simulate(ODOMETRY_HEADING_SCALE, 2, -MIRROR, GRID_SECOND_CROSS, 0);
    simulate(ODOMETRY_HEADING_SCALE, 2, -MIRROR, GRID_SECOND_LATE, 0);
    printf("PASS grid second cross scheme %d, steps 6..24\n", ROUTE_SCHEME_SELECT);
#endif
    for (int gap = 0; gap < 2; ++gap)
        for (int model = 0; model < 2; ++model)
            for (int width = 0; width < 3; ++width)
                for (int offset = -1; offset <= 1; ++offset)
                    simulate(model ? 1 : ODOMETRY_HEADING_SCALE, 2 + .5*width, offset,
                             gap ? GRID_ENTRY_GAP : GRID_ENTRY, 0);
    simulate(.40, 2.5, 0, GRID_OVERLAP, 0);
    printf("PASS grid entry scheme %d, 37 runs, steps 6..8\n", ROUTE_SCHEME_SELECT);
    simulate(ODOMETRY_HEADING_SCALE, 2.5, 0, TRIANGLE_LEFT, 0);
    simulate(ODOMETRY_HEADING_SCALE, 2.5, 0, TRIANGLE_RIGHT, 0);
    test_triangle_exit_recovery();
    const double gains[] = {1, ODOMETRY_HEADING_SCALE, .50};
    for (unsigned i = 0; i < sizeof gains / sizeof gains[0]; ++i)
        for (int width = 0; width < 2; ++width)
            for (int offset = -1; offset <= 1; ++offset)
                simulate(gains[i], 2.0 + .5*width, offset, START_BOX, 0);
    printf("PASS start 90 degree arc scheme %d, 18 runs\n", ROUTE_SCHEME_SELECT);
    for (int model = 0; model < 2; ++model)
        for (int width = 0; width < 2; ++width)
            for (int offset = -1; offset <= 1; ++offset)
                for (int hide = 0; hide < 2; ++hide)
                    simulate(model ? 1 : ODOMETRY_HEADING_SCALE,
                             2.0 + .5*width, offset, hide ? TRIANGLE_HIDDEN : TRIANGLE_VISIBLE, 0);
    for (int model = 0; model < 2; ++model)
        for (int width = 0; width < 3; ++width)
            for (int offset = -1; offset <= 1; ++offset)
                for (int loss = 0; loss < 2; ++loss)
                    simulate(model ? 1 : ODOMETRY_HEADING_SCALE, 2 + .5*width, offset,
                             loss ? SIDE_DASH_LOSS : SIDE_DASH, 0);
    for (int width = 0; width < 3; ++width)
        for (int offset = -1; offset <= 1; ++offset)
            simulate(ODOMETRY_HEADING_SCALE, 2 + .5*width, offset, SIDE_DASH_LAG, 0);
    for (int width = 0; width < 3; ++width)
        for (int offset = -1; offset <= 1; ++offset)
            simulate(ODOMETRY_HEADING_SCALE, 2 + .5*width, offset, SIDE_DASH_EARLY, 0);
    for (int width = 0; width < 3; ++width)
        for (int offset = -1; offset <= 1; ++offset)
            simulate(ODOMETRY_HEADING_SCALE, 2 + .5*width, offset, SIDE_DASH_DRIFT, 0);
    printf("PASS side dashes scheme %d, 63 runs, steps 24..28\n", ROUTE_SCHEME_SELECT);
    printf("PASS triangle INS scheme %d, 28 runs, max %u ms, peak tangent/diagonal/exit %.2f/%.2f/%.2f cm\n",
           ROUTE_SCHEME_SELECT, peak_triangle_ms, peak_tangent, peak_diagonal, peak_exit);
}
#endif
