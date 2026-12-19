#include "route.h"
#include "motion_config.h"
#include "braking_planner.h"
#include "fast_math.h"
#include <math.h>
#include <string.h>

/* stm32-car-lite 通用路径规划器：
 * - 用路径动作和相邻几何选择识别方式，不依赖固定地图坐标。
 * - 保留段距和节点授权。关闭自动停车时，惯导动作不等待实测轮速达标。
 *   主模式局部 INS 滚动圆弧、紧凑切点枢轴、动态锚定 INS 圆弧环岛、全排横线保持与通用位姿段跟踪。 */

/* 起点斜边首端授权一次，出口沿另一条直边回正。 */
static bool start_corner(const RoutePlanner *p)
{
    return p->index == 0 && p->count > 1 && p->steps[0].action == CUSTOM_TURN &&
           p->steps[1].action == INS_EXIT &&
           p->steps[0].corner_arc_enabled && fabsf(p->steps[0].angle_deg) == 90;
}

static float __attribute__((noinline)) fast_hypot(float x, float y) { return sqrtf(x * x + y * y); }
static float __attribute__((noinline)) arc_half_tangent(float angle)
{
    float s, c;
    fast_sincosf(0.5f * fminf(angle, 2.6f), &s, &c);
    return s / c;
}

/* 授权和执行按同一入弧提前量判断，避免重复展开软浮点运算。 */
static float __attribute__((noinline)) arc_entry_tolerance(float angle, float radius, float speed)
{
    return fminf(0.5f * angle * radius,
                 fmaxf(CORNER_ARC_ENTER_TOL_CM, speed * CORNER_ARC_ENTRY_LEAD_S));
}

static unsigned popcount16(uint16_t mask)
{
    unsigned count = 0U;
    for (uint16_t m = mask; m != 0U; m &= (uint16_t)(m - 1U)) ++count;
    return count;
}

static void fail(RoutePlanner *p, RouteFailure reason)
{
    if (p->failure == ROUTE_FAILURE_NONE) p->failure = reason;
    p->state = ROUTE_FAILED;
}

float route_step_arc_radius_cm(const RouteStep *step)
{
    if (step && isfinite(step->arc_radius_cm) && step->arc_radius_cm > 0.0f)
        return step->arc_radius_cm;
    return CORNER_ARC_RADIUS_CM;
}

float route_arc_radius_cm(const RoutePlanner *p)
{
    if (!p || !p->steps || p->index >= p->count) return CORNER_ARC_RADIUS_CM;
    return route_step_arc_radius_cm(&p->steps[p->index]);
}

static bool step_is_ins_hexagon_arc(const RouteStep *s)
{
    return s && s->action == HEXAGON && s->junction_count == 0U &&
           s->segment_length_cm > 0.0f && s->arc_radius_cm > 0.0f;
}

/* 带直线入口的圆弧。在 X 前接管，X 只校正里程。 */
static bool step_is_line_arc(const RouteStep *s)
{
    return s->action == HEXAGON && s->junction_count > 0U &&
           s->segment_length_cm > 0.0f && s->arc_radius_cm > 0.0f;
}

static bool follows_line_arc(const RoutePlanner *p)
{
    return p->index > 0U && step_is_line_arc(&p->steps[p->index - 1U]);
}

bool route_is_triangle_arc(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || !p->steps) return false;
    const RouteStep *s = &p->steps[p->index];
    return step_is_line_arc(s) || (step_is_ins_hexagon_arc(s) && follows_line_arc(p));
}

static bool corner_arc_check(const RouteStep *s, const RouteStep *next, uint8_t *reason_out)
{
    uint8_t reason = CORNER_ARC_ENABLED_OK;
    bool ok = true;
    float R = route_step_arc_radius_cm(s);
    if (!s || !s->corner_arc_enabled) {
        reason = CORNER_ARC_DISABLED_CONFIG;
        ok = false;
    } else if (!(R > WHEEL_TRACK_CM * 0.5f)) {
        reason = CORNER_ARC_DISABLED_RADIUS;
        ok = false;
    } else {
        float turn_rad = 0.0f;
        if (s->action == LEFT || s->action == RIGHT) {
            turn_rad = JUNCTION_TURN_TARGET_RAD;
        } else if (s->action == CUSTOM_TURN &&
                   fabsf(s->angle_deg) >= 15.0f && fabsf(s->angle_deg) <= 180.0f) {
            turn_rad = fabsf(s->angle_deg) * 0.0174532925f;
        } else {
            reason = CORNER_ARC_DISABLED_ACTION;
            ok = false;
        }
        if (ok) {
            float leg = 2.0f * R * arc_half_tangent(turn_rad);
            /* INS_EXIT 给出最短回正距离，不代表到下个角点的边长。 */
            if (next && next->action != INS_EXIT && !step_is_ins_hexagon_arc(next) && next->segment_length_cm > 0.0f &&
                next->segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM <
                    leg + CORNER_ARC_MIN_LEG_MARGIN_CM) {
                reason = CORNER_ARC_DISABLED_NEXT_LEG;
                ok = false;
            }
        }
    }
    if (reason_out) *reason_out = reason;
    return ok;
}

static void update_arc_disabled_reason(RoutePlanner *p)
{
    if (!p || p->index >= p->count) return;
    if (p->arc_brake_fallback_pivot) {
        p->arc_disabled_reason = CORNER_ARC_DISABLED_BRAKE_OVERRUN;
        return;
    }
    size_t next_idx = p->lap_boundary ? 0U : p->index + 1U;
    const RouteStep *next = next_idx < p->count ? &p->steps[next_idx] : NULL;
    uint8_t reason = CORNER_ARC_ENABLED_OK;
    (void)corner_arc_check(&p->steps[p->index], next, &reason);
    p->arc_disabled_reason = reason;
}

float route_corner_arc_settle_rad_r(float target_rad, float axle_speed_cm_s, float radius_cm)
{
    float target = fabsf(target_rad);
    if (target <= 0.0f) return CORNER_ARC_SETTLE_RAD;
    float yaw_scale = (ODOMETRY_HEADING_SCALE > 0.1f) ? ODOMETRY_HEADING_SCALE : 1.0f;
    float R = (isfinite(radius_cm) && radius_cm > 0.1f)
                  ? radius_cm
                  : (CORNER_ARC_RADIUS_CM > 0.1f ? CORNER_ARC_RADIUS_CM : 11.5f);
    float omega_nom = fmaxf(0.0f, axle_speed_cm_s) / R;
    float dyn = (omega_nom * omega_nom) / (2.0f * CORNER_ARC_SETTLE_ACCEL_RAD_S2 * yaw_scale);
    return fminf(0.65f * target, fmaxf(CORNER_ARC_SETTLE_RAD, dyn));
}

float route_corner_arc_settle_rad(float target_rad, float axle_speed_cm_s)
{
    return route_corner_arc_settle_rad_r(target_rad, axle_speed_cm_s, CORNER_ARC_RADIUS_CM);
}

float route_turn_exit_heading_rad(const RoutePlanner *p)
{
    if (!p || p->index >= p->count) return 0.0f;
    return p->entry_heading + route_turn_target_rad(p);
}



bool route_narrow(const GrayObservation *o)
{
    return o->kind == GRAY_VALID && o->region_count == 1U &&
           o->white_count > 0U && o->white_count <= SENSOR_MAX_REGION_WIDTH;
}


#if ROUTE_FORK_ENABLED
bool route_action_is_fork(Action action)
{
    return action == FORK_LEFT || action == FORK_RIGHT;
}

int route_fork_bias_dir(const RoutePlanner *p, float d)
{
    if (!p || p->index >= p->count || p->passing_junction) return 0;
    Action a = p->steps[p->index].action;
    if (!route_action_is_fork(a)) return 0;
    if (p->state == ROUTE_EXECUTING || p->state == ROUTE_CLEARING)
        return a == FORK_LEFT ? -1 : 1;
    if ((p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE) &&
        route_target_ready(p, d, true))
        return a == FORK_LEFT ? -1 : 1;
    return 0;
}

#endif

int route_side_dash_keep_dir(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || p->passing_junction) return 0;
    /* 圆弧到角后，探头已经在看下一条直边。 */
    const RouteStep *s = &p->steps[route_planning_index(p)];
    if ((s->action != LEFT && s->action != RIGHT) || s->angle_deg == 0.0f) return 0;
    return s->angle_deg < 0.0f ? -1 : 1;
}

#if GRAY_CHANNEL_COUNT == 16U
/* 在局部副本中只改控制质心。路口形状、原始掩码和通道数完全保留。 */
bool route_keep_lane(GrayObservation *o, int keep_dir)
{
    if (o->region_count == 1U)
        return o->kind == GRAY_VALID && o->white_count >= 2U && o->white_count <= GRAY_CENTER_CLEAR_MAX_WIDTH;
    /* 实车 S9 在横线 0xFDFF 和直线 0x0580 上均缺失。仅在控制副本内
     * 连接两邻都亮的唯一中心缺口，再分离平行虚线。不能改路口掩码。 */
    unsigned m = o->line_mask;
    if (!m) return false;
    unsigned hole = (m << 1) & (m >> 1) & ~m & GRAY_CENTER_MASK;
    if (!(hole & (hole - 1U))) m |= hole;
    unsigned right = m & (m + (m & -m));
    if (right & (right + (right & -right))) return false; /* 仍有三块或更多 */
    unsigned w = (keep_dir < 0 || !right) ? (m ^ right) : right;
    int lo = __builtin_ctz(w), hi = 31 - __builtin_clz(w);
    if (hi - lo < 1 || hi - lo >= (int)GRAY_CENTER_CLEAR_MAX_WIDTH) return false;
    unsigned other = m ^ w;
    if (other && (o->kind != GRAY_VALID || o->selected_mask != (w & GRAY_MASK_ACTIVE))) {
        if (31 - __builtin_clz(other) - __builtin_ctz(other) >= (int)GRAY_CENTER_CLEAR_MAX_WIDTH)
            return false;
        int gap = keep_dir < 0 ? __builtin_ctz(other) - hi : lo - (31 - __builtin_clz(other));
        if (gap < 2 || gap > 7) return false;
    }
    o->position = gray_run_position(w);
    return true;
}
#endif

bool route_clear(const RoutePlanner *p, const GrayObservation *o)
{
    if (!route_narrow(o)) return false;
    Action a = route_current_action(p);
    if (route_action_is_fork(a)) {
        return o->white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH && !route_has_branch(o);
    }
    return a != STRAIGHT ||
           (fabsf(o->position) <= JUNCTION_CENTER_LIMIT &&
            o->white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH);
}

static bool bar_hold_phase(const RoutePlanner *p)
{
    return p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE ||
           p->state == ROUTE_BRAKING || (p->state == ROUTE_CLEARING && p->passing_junction) ||
           (p->state == ROUTE_EXECUTING && p->turn_approaching);
}

bool route_bar_hold_active(const RoutePlanner *p, float d)
{
    if (p->index >= p->count || p->bar_hold_state == ROUTE_BAR_HOLD_NONE ||
        p->bar_hold_index != p->index || p->bar_hold_complete)
        return false;
    return bar_hold_phase(p) && d >= p->bar_hold_origin_cm &&
           d - p->bar_hold_origin_cm < p->steps[p->index].turn_approach_cm;
}

static void unbind_bar_hold(RoutePlanner *p)
{
    if (p->bar_hold_state == ROUTE_BAR_HOLD_PENDING || p->bar_hold_state == ROUTE_BAR_HOLD_SIDE)
        p->bar_hold_state = ROUTE_BAR_HOLD_PASS;
}

static bool bar_marks_corner(const RoutePlanner *p)
{
    if (p->bar_hold_state != ROUTE_BAR_HOLD_PENDING || p->bar_hold_index != p->index) return false;
    const RouteStep *s = &p->steps[p->index];
    if (s->segment_length_cm <= 0.0f || s->turn_approach_cm <= 0.0f) return false;
    float pivot = p->bar_hold_origin_cm + s->turn_approach_cm;
    if (pivot + GRAY_FORWARD_OFFSET_CM < p->origin_cm + s->segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM)
        return false;
    return route_target_ready(p, pivot, false);
}

bool route_bar_hold_caps_speed(const RoutePlanner *p, float d)
{
    if (p->index >= p->count) return true;
    if (p->state == ROUTE_EXECUTING || p->state == ROUTE_BRAKING ||
        p->bar_hold_state == ROUTE_BAR_HOLD_TARGET)
        return true;
    if (bar_marks_corner(p)) return true;
    return p->bar_hold_state == ROUTE_BAR_HOLD_PENDING && route_target_ready(p, d, true);
}

static uint8_t branch_sides(uint16_t mask);

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void update_bar_hold(RoutePlanner *p, const GrayObservation *o, float d, float h, uint32_t now)
{
    const RouteStep *s = &p->steps[p->index];
    bool phase = bar_hold_phase(p);
    bool eligible = s->turn_approach_cm > 0.0f && !s->corner_arc_enabled &&
                    !p->return_axis_valid && !route_is_ins_straight_push(p) &&
                    (s->action == LEFT || s->action == RIGHT || s->action == CUSTOM_TURN);
    if (!eligible || !phase || p->bar_hold_index != p->index) {
        p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        p->bar_hold_clear_count = 0;
    }
    if (p->bar_hold_state != ROUTE_BAR_HOLD_NONE) {
        if (!p->bar_hold_complete) {
            if (LINE_LOSS_STOP_ACTIVE &&
                (uint32_t)(now - p->bar_hold_ms) >= JUNCTION_APPROACH_TIMEOUT_MS) {
                fail(p, ROUTE_FAILURE_EXIT_RECAPTURE);
                return;
            }
            if (d - p->bar_hold_origin_cm >= s->turn_approach_cm) p->bar_hold_complete = true;
        }
        if (p->bar_hold_complete) {
            bool center = p->state == ROUTE_FOLLOW && route_narrow(o) &&
                          o->white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                          fabsf(o->position) <= JUNCTION_CENTER_LIMIT &&
                          (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS;
            if (!center) p->bar_hold_clear_count = 0;
            else if (p->bar_hold_clear_count < LINE_CONFIRM_SAMPLES) ++p->bar_hold_clear_count;
            if (p->bar_hold_clear_count >= LINE_CONFIRM_SAMPLES &&
                p->bar_hold_state != ROUTE_BAR_HOLD_PENDING)
                p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        }
        if (p->bar_hold_state == ROUTE_BAR_HOLD_SIDE && !p->bar_hold_complete &&
            p->state == ROUTE_CANDIDATE && o->line_mask == GRAY_MASK_ACTIVE &&
            (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS)
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        else
            return;
    }
    if (!eligible || !phase || p->state == ROUTE_BRAKING || p->state == ROUTE_EXECUTING) return;
    bool full_bar = o->line_mask == GRAY_MASK_ACTIVE;
    bool pass_branch = !p->post_turn_slow && !route_target_ready(p, d, true) &&
                       o->white_count >= GRAY_PASS_BRANCH_MIN_WIDTH && route_has_branch(o) &&
                       branch_sides(o->line_mask) == 3U;
    /* 八字中心等小角度直穿交叉口（CUSTOM_TURN, |angle|<15°）：门禁已开后一见斜交叉双区或加宽分支即刻锁直航向，
     * 防止外侧斜线在全排横线到来前就把灰度外环拉偏。 */
    bool oblique_cross = s->action == CUSTOM_TURN && fabsf(s->angle_deg) < 15.0f &&
                         route_target_ready(p, d, true) &&
                         ((o->region_count == 2U && o->white_count >= GRAY_JUNCTION_MIN_BITS) ||
                          (o->region_count == 1U && o->white_count >= GRAY_JUNCTION_MIN_BITS &&
                           branch_sides(o->line_mask) != 0U));
    if (!full_bar && !pass_branch && !oblique_cross) return;
    p->bar_hold_index = p->index;
    p->bar_hold_origin_cm = d;
    p->bar_hold_heading_rad = h;
    p->bar_hold_ms = now;
    p->bar_hold_clear_count = 0;
    p->bar_hold_complete = false;
    p->bar_hold_state = p->state == ROUTE_CLEARING ? ROUTE_BAR_HOLD_PASS
                        : full_bar                 ? ROUTE_BAR_HOLD_PENDING
                                                   : ROUTE_BAR_HOLD_SIDE;
}

static uint8_t branch_sides(uint16_t mask)
{
    unsigned left = popcount16((uint16_t)(mask & GRAY_LEFT_OUTER_MASK));
    unsigned right = popcount16((uint16_t)(mask & GRAY_RIGHT_OUTER_MASK));
    return (uint8_t)((left >= GRAY_BRANCH_MIN_OUTER_BITS ? 1U : 0U) |
                     (right >= GRAY_BRANCH_MIN_OUTER_BITS ? 2U : 0U));
}

#if GRAY_CHANNEL_COUNT == 16U
static bool has_wide_gap16(uint16_t mask)
{
    /* 桥接单路掉点后若仍存在 >=2 段分离白区，说明中间有 >=2 路蓝底间隙（如直道旁平行虚线），
     * 并非实线 T/十字路口因单路反光导致的裂口。 */
    uint16_t bridged = (uint16_t)(mask | ((mask << 1U) & (mask >> 1U)));
    uint16_t starts = (uint16_t)(bridged & (uint16_t)(~(bridged << 1U)));
    return popcount16(starts) >= 2U;
}

static bool triangle_split_lane(const GrayObservation *o)
{
    return o->region_count == 2U && o->white_count == 3U &&
           (o->line_mask & GRAY_CENTER_MASK) && !has_wide_gap16(o->line_mask);
}
#endif

static JunctionEvidence junction_shape(const GrayObservation *o, uint8_t *sides)
{
    *sides = 0;
    if (o->region_count == 2U && o->white_count >= GRAY_JUNCTION_MIN_BITS &&
        (o->line_mask & GRAY_CENTER_MASK) != 0U) {
        *sides = (uint8_t)(((o->line_mask & GRAY_LEFT_OUTER_MASK) ? 1U : 0U) |
                           ((o->line_mask & GRAY_RIGHT_OUTER_MASK) ? 2U : 0U));
        if (!*sides) *sides = 3U;
        return JUNCTION_EVIDENCE_SEPARATED;
    }
    if (o->region_count != 1U) return JUNCTION_EVIDENCE_NONE;
    *sides = branch_sides(o->line_mask);
    if (o->white_count >= GRAY_JUNCTION_WIDE_MIN_BITS &&
        (o->line_mask & GRAY_CENTER_INNER_MASK) == GRAY_CENTER_INNER_MASK && !*sides)
        *sides = 3U;
    if (*sides && (o->line_mask & GRAY_CENTER_MASK) && o->white_count >= GRAY_JUNCTION_MIN_BITS)
        return JUNCTION_EVIDENCE_CENTER_BRANCH;
    *sides = 0;
    return JUNCTION_EVIDENCE_NONE;
}

bool route_has_branch(const GrayObservation *o)
{
    uint8_t sides;
    return junction_shape(o, &sides) != JUNCTION_EVIDENCE_NONE && sides != 0;
}


/* 入口、预减速和出弯共用轮速钳位，避免重复展开软浮点限幅。 */
static float __attribute__((noinline)) step_entry_limit(const RouteStep *step)
{
    return fminf(step->turn_speed, WHEEL_TARGET_MAX_CM_S);
}

static void reset_evidence(RoutePlanner *p, uint32_t now)
{
    p->survey_state = 0;
    p->grid_angle = p->grid_position = 0;
    p->next_segment_origin_valid = false;
    p->candidate_count = p->exit_count = p->approach_center_count = 0;
    p->have_approach_center = p->have_approach_center_heading = p->exit_candidate_pending = false;
    p->turn_capturing = p->corner_arc_complete = false;
    p->arc_active = p->arc_anchor_valid = false;
    p->arc_roll_cm = p->arc_progress_rad = p->arc_radius_err_cm = p->arc_diff_slew_cm_s = 0.0f;
    p->arc_desired_heading_rad = p->arc_base_heading_rad = p->arc_last_heading = p->entry_heading;
    p->arc_corner_cm = p->arc_start_cm = p->entry_cm;
    p->arc_outer_cm_s = p->steps && p->index < p->count
                            ? step_entry_limit(&p->steps[p->index])
                            : CORNER_ARC_SPEED_CM_S;
    p->arc_diff_cm_s = p->arc_lateral_cm = p->arc_along_cm = p->arc_across_cm = 0.0f;
    p->arc_heading_err_rad = p->arc_yaw_rate_rad_s = p->arc_exit_lead_rad = 0.0f;
    p->arc_entry_lead_rad = 0.0f;
    p->arc_entry_x_cm = p->arc_entry_y_cm = 0.0f;
    p->arc_entry_override = false;
    p->arc_settle_rad = CORNER_ARC_SETTLE_RAD;
    p->line_exit_confirmed = p->turn_ended_on_line = p->capture_line_seen = false;
    p->ins_gap_samples = 0;
    p->candidate_separated = false;
    p->candidate_kind = JUNCTION_EVIDENCE_NONE;
    p->candidate_sides = 0;
    p->candidate_reject = JUNCTION_REJECT_NONE;
    p->previous_line_valid = false;
    p->smooth_edge_sides = 0;
    p->last_sample_ms = now;
    p->hexagon = (HexagonNavigation){0};
}

/* 仅在初始化和启动路径时优先节省 F103 Flash，保持控制周期的优化等级。 */
#if defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
void route_init(RoutePlanner *p, const RouteStep *steps, size_t count,
                RouteStopCallback callback, void *context)
{
    memset(p, 0, sizeof(*p));
    p->steps = steps;
    p->count = count;
    p->repeat_count = ROUTE_REPEAT_COUNT;
    p->start_x_cm = ROUTE_START_X_CM;
    p->start_y_cm = ROUTE_START_Y_CM;
    p->start_heading_rad = ROUTE_START_HEADING_RAD;
    p->repeat_action = ROUTE_REPEAT_ACTION;
    p->stop_callback = callback;
    p->callback_context = context;
    p->valid = steps != NULL && count > 0U && count <= ROUTE_MAX_STEPS;
    float max_cruise = fminf(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S);
    for (size_t i = 0; p->valid && i < count; ++i) {
        const RouteStep *s = &steps[i];
        float arc_r = route_step_arc_radius_cm(s);
        /* 速度和转角均有有限上下界，区间比较本身即拒绝 NaN 和无穷。 */
        p->valid = (s->junction_count > 0U || s->segment_length_cm > 0.0f) &&
                   (unsigned)s->action <= (unsigned)INS_EXIT &&
                   (!step_is_line_arc(s) ||
                    (i > 0U && steps[i-1U].action == STRAIGHT && steps[i-1U].turn_approach_cm > 0.0f &&
                     s->turn_approach_cm > 0.0f)) &&
                   (s->action != INS_EXIT ||
                    (i > 0U && (steps[i - 1U].action == HEXAGON || (i == 1 && start_corner(p))) &&
                     !s->corner_arc_enabled &&
                     s->segment_length_cm > 0 && s->segment_length_cm < POSE_BOUNDED_LOSS_CM)) &&
                   s->cruise_speed > 0 && (float)s->cruise_speed <= max_cruise &&
                   s->turn_speed > 0.0f && s->turn_speed <= s->cruise_speed &&
                   isfinite(s->turn_approach_cm) && s->turn_approach_cm >= 0.0f &&
                   isfinite(s->arc_radius_cm) && s->arc_radius_cm >= 0.0f &&
                   isfinite(s->segment_length_cm) && s->segment_length_cm >= 0.0f &&
                   (s->segment_length_cm == 0.0f ||
                    (BRAKING_CALIBRATION_CONFIRMED && isfinite(BRAKING_SAFE_DECEL_CM_S2) &&
                     BRAKING_SAFE_DECEL_CM_S2 > 0.0f)) &&
                   (s->action != CUSTOM_TURN ||
                    (s->angle_deg != 0.0f && fabsf(s->angle_deg) <= 360.0f)) &&
                   (s->action != HEXAGON ||
                    (fabsf(s->angle_deg) >= 60.0f &&
                     fabsf(s->angle_deg) <= HEXAGON_MAX_ANGLE_DEG && !s->corner_arc_enabled &&
                     (s->arc_radius_cm == 0.0f || s->arc_radius_cm > WHEEL_TRACK_CM * 0.5f))) &&
                   ((s->action != FORK_LEFT && s->action != FORK_RIGHT) ||
                    (ROUTE_FORK_ENABLED && !s->corner_arc_enabled)) &&
                   (s->corner_arc_enabled != ROUTE_ARC_FROM_EXIT ||
                    (i > 0U && steps[i - 1U].corner_arc_enabled &&
                     (s->action == LEFT || s->action == RIGHT) && fabsf(s->angle_deg) == 1.0f &&
                     s->segment_length_cm > ROUTE_GATE_LOOKAHEAD_CM)) &&
                   (s->action != STOP || i == count - 1U) &&
                   (!s->corner_arc_enabled ||
                    (isfinite(arc_r) && arc_r > WHEEL_TRACK_CM * 0.5f));
    }
    if (p->valid &&
        (steps[count - 1U].action != STOP || (count == 1U && p->repeat_count == 0U)))
        p->valid = false;
    p->state = p->valid ? ROUTE_FOLLOW : ROUTE_FAILED;
    p->failure = p->valid ? ROUTE_FAILURE_NONE : ROUTE_FAILURE_INVALID;
    if (p->valid) update_arc_disabled_reason(p);
}

void route_start(RoutePlanner *p, float d, uint32_t now)
{
    p->turn_approaching = false;
    p->arc_confirm_valid = p->arc_anchor_valid = false;
    p->arc_brake_fallback_pivot = false;
    p->arc_confirm_cm = p->arc_confirm_heading_rad = p->arc_confirm_raw_heading_rad = 0.0f;
    p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
    p->bar_hold_clear_count = 0;
    p->post_turn_slow = false;
    p->post_turn_samples = 0;
    p->dash_ins_armed = false;
    /* 末尾为本次运行的惯导、直线测量与采样记录。START 不沿用上次原点。 */
    memset((unsigned char *)p + offsetof(RoutePlanner, ins_gap_samples), 0,
           sizeof(*p) - offsetof(RoutePlanner, ins_gap_samples));
    p->arc_just_exited = p->arc_active = false;
    p->arc_exit_speed_cm_s = 0.0f;
    p->index = 0;
    p->completed_laps = 0;
    p->junctions_seen = 0;
    p->origin_cm = p->final_segment_origin_cm = d;
    p->segment_ms = now;
    p->passing_junction = p->lap_boundary = false;
    p->sprint_loss_confirmed = false;
    p->search_pending = p->stop_pending = p->callback_dispatched = false;
    p->final_segment_active = p->valid;
    p->navigation_warning = ROUTE_FAILURE_NONE;
    p->navigation_recoveries = 0;
    p->failure = ROUTE_FAILURE_NONE;
    p->last_confirmed_kind = JUNCTION_EVIDENCE_NONE;
    p->candidate_restarts = p->smooth_edge_rejections = 0;
    bool single_stop_loop = p->count == 1U && p->steps && p->steps[0].action == STOP && p->repeat_count == 0U;
    p->state = p->valid && !single_stop_loop && isfinite(d) ? ROUTE_FOLLOW : ROUTE_FAILED;
    if (p->state == ROUTE_FAILED) p->failure = ROUTE_FAILURE_INVALID;
    reset_evidence(p, now);
    update_arc_disabled_reason(p);
}

#if defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
#pragma GCC pop_options
#endif

void route_set_speed(RoutePlanner *p, float left, float right)
{
    p->measured_left_cm_s = left;
    p->measured_right_cm_s = right;
}

static bool another_lap(const RoutePlanner *p)
{
    return p->repeat_count == 0U || p->completed_laps + 1U < p->repeat_count;
}

Action route_current_action(const RoutePlanner *p)
{
    if (p->index >= p->count) return STOP;
    if (p->passing_junction) return STRAIGHT;
    const RouteStep *s = &p->steps[p->index];
    if (s->action == INS_EXIT) return STRAIGHT;
    if (s->action == CUSTOM_TURN || s->action == HEXAGON) return s->angle_deg < 0.0f ? LEFT : RIGHT;
    return s->action == STOP && (p->lap_boundary || another_lap(p)) ? p->repeat_action : s->action;
}

bool route_is_ins_straight_push(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || p->passing_junction) return false;
    const RouteStep *s = &p->steps[p->index];
    return s->action == CUSTOM_TURN && !s->corner_arc_enabled &&
           s->segment_length_cm > 0.0f && s->turn_approach_cm >= 20.0f;
}

float route_step_hexagon_radius_cm(const RouteStep *s)
{
    if (s && isfinite(s->arc_radius_cm) && s->arc_radius_cm > 0.0f) return s->arc_radius_cm;
    return HEXAGON_ARC_RADIUS_CM;
}

/* 60° 弧的法向位移为 R/2。切点、圆心、轮速前馈和到角检查共用同一半径。 */
float route_hexagon_radius_cm(const RoutePlanner *p)
{
    /* route_init 已拒绝负值、非有限值和过小的非零半径。 */
    float r = p->steps[p->index].arc_radius_cm;
    if (r == 0) return HEXAGON_ARC_RADIUS_CM;
    if (ESC_ENABLED && p->return_axis_valid && p->ins_trigger_by_distance && r == EIGHT_RETURN_RADIUS_CM)
        r -= 2.0f * p->return_cut_cm;
    return r;
}

bool route_is_ins_hexagon_arc(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || p->passing_junction) return false;
    return step_is_ins_hexagon_arc(&p->steps[p->index]);
}

bool route_ins_active(const RoutePlanner *p, RouteState phase)
{
    if (!p || !p->steps || p->index >= p->count) return false;
    const RouteStep *s = &p->steps[p->index];
    if (s->action == STOP || route_action_is_fork(s->action)) return false;
    return phase == ROUTE_BRAKING || phase == ROUTE_EXECUTING || phase == ROUTE_CLEARING ||
           p->return_axis_valid || p->dash_ins_armed || p->arc_just_exited ||
           (p->bar_hold_state != ROUTE_BAR_HOLD_NONE && p->bar_hold_index == p->index) ||
           s->action == HEXAGON || s->action == INS_EXIT ||
           (s->action == STRAIGHT && s->turn_approach_cm >= 20.0f) ||
           route_is_ins_straight_push(p);
}

bool route_is_stop_sprint(const RoutePlanner *p)
{
    if (!p || p->index >= p->count) return false;
    const RouteStep *s = &p->steps[p->index];
    return s->action == STOP && !another_lap(p) && !p->lap_boundary && s->turn_approach_cm > 0.0f;
}

bool route_uses_corner_arc(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || p->passing_junction || p->arc_brake_fallback_pivot)
        return false;
    size_t next_idx = p->lap_boundary ? 0U : p->index + 1U;
    const RouteStep *next = next_idx < p->count ? &p->steps[next_idx] : NULL;
    return corner_arc_check(&p->steps[p->index], next, NULL);
}

float route_turn_target_rad(const RoutePlanner *p)
{
    if (p->index >= p->count) return 0.0f;
    if (p->passing_junction) return 0.0f;
    const RouteStep *s = &p->steps[p->index];
    if (s->action == CUSTOM_TURN || s->action == HEXAGON)
        return s->angle_deg * 0.0174532925f;
    Action a = route_current_action(p);
    return a == LEFT ? -JUNCTION_TURN_TARGET_RAD : a == RIGHT ? JUNCTION_TURN_TARGET_RAD : 0.0f;
}

float route_turn_threshold_rad(const RoutePlanner *p, float threshold)
{
    float target = fabsf(route_turn_target_rad(p));
    if (target <= 0.0f) return threshold;
    float scaled = threshold * (target / JUNCTION_TURN_TARGET_RAD);
    if (threshold > JUNCTION_TURN_TARGET_RAD) {
        /* 小角度 CUSTOM_TURN 保留至少与反向容限对称的超调裕量，避免清口微调触发 TURN_LIMIT。 */
        float min_limit = target + JUNCTION_WRONG_WAY_RAD;
        if (scaled < min_limit) return min_limit;
    }
    return scaled;
}

uint32_t route_action_timeout_ms(const RoutePlanner *p)
{
    Action a = route_current_action(p);
    if (a == STRAIGHT || route_action_is_fork(a)) return JUNCTION_STRAIGHT_TIMEOUT_MS;
    float target = fabsf(route_turn_target_rad(p));
    if (target <= JUNCTION_TURN_TARGET_RAD) return JUNCTION_ACTION_TIMEOUT_MS;
    return (uint32_t)((float)JUNCTION_ACTION_TIMEOUT_MS * (target / JUNCTION_TURN_TARGET_RAD) + 0.5f);
}

bool route_resume(RoutePlanner *p, RouteState phase, float d, float h, uint32_t now)
{
    (void)p; (void)phase; (void)d; (void)h; (void)now;
    return false;
}

float route_entry_speed_limit(const RoutePlanner *p)
{
    return p->index < p->count ? step_entry_limit(&p->steps[p->index]) : 0.0f;
}

static bool entry_speed_ready(const RoutePlanner *p)
{
    /* 已授权的转弯直接按表速执行。普通 STOP 行仍检查实测轮速。 */
    if (!AUTO_STOP_ENABLED && p->index < p->count && p->steps[p->index].action != STOP) return true;
    float limit = route_entry_speed_limit(p);
    if (p->index < p->count) {
        const RouteStep *s = &p->steps[p->index];
        bool no_brake_arc = route_uses_corner_arc(p) &&
                            fabsf(route_step_arc_radius_cm(s) - CORNER_ARC_GRID_RADIUS_CM) > 0.05f;
        bool no_brake_hex = route_is_ins_hexagon_arc(p);
        /* 非九宫格弯前不降速圆弧与 INS 环岛圆弧（turn_speed == cruise_speed）允许微小速度 PID 超调，
         * 避免直道波动或连续 INS 圆弧衔接时误触发 ROUTE_BRAKING 急刹；九宫格与减速弯严格零容差。 */
        if ((no_brake_arc || no_brake_hex) && s->turn_speed >= (float)s->cruise_speed - 0.5f) {
            limit += fmaxf(CORNER_ARC_NO_BRAKE_ENTRY_TOL_CM_S,
                           CORNER_ARC_NO_BRAKE_ENTRY_TOL_RATIO * limit);
        }
    }
    return fabsf(p->measured_left_cm_s) <= limit && fabsf(p->measured_right_cm_s) <= limit;
}

static float row_pivot_approach_cm(const RoutePlanner *p)
{
    float approach = p->steps[p->index].turn_approach_cm;
    return approach > 0.0f ? approach : TURN_PIVOT_APPROACH_CM;
}

static void begin_action(RoutePlanner *p, float d, float h, uint32_t now)
{
    bool was_braking = (p->state == ROUTE_BRAKING);
    p->arc_brake_fallback_pivot = false;
    bool configured = p->steps[p->index].turn_approach_cm > 0.0f;
    float approach_origin = configured && was_braking ? p->entry_cm : d;
    float approach_heading = configured && was_braking ? p->entry_heading : h;
    if (configured && p->bar_hold_state == ROUTE_BAR_HOLD_TARGET && p->bar_hold_index == p->index) {
        approach_origin = p->bar_hold_origin_cm;
        approach_heading = p->bar_hold_heading_rad;
    }
    p->state = ROUTE_EXECUTING;
    p->phase_ms = now;
    p->entry_cm = d;
    p->entry_heading = approach_heading;
    /* 末弧延续上一弧的设计航向。保留制动前后的实际航向供安全检查。 */
    if ((route_is_ins_hexagon_arc(p) && follows_line_arc(p)) ||
        ((route_is_ins_hexagon_arc(p) || route_is_ins_straight_push(p)) && p->index &&
          p->pose_mode && fabsf(h-p->line_exit_heading_rad)<0.42f))
        p->entry_heading = p->line_exit_heading_rad;
    if (step_is_line_arc(&p->steps[p->index])) {
        /* 跨 U 后若长时间只擦到最外一路，直线可能不够长，无法测出切向。
         * 避免把刚回到中心时的回摆当成整组三角形圆弧的基准方向。 */
        float recovery_yaw = fabsf(h - p->line_exit_heading_rad);
        if (p->survey_state == 2 && fabsf(h - p->survey_h) < 0.24f)
            p->entry_heading = p->survey_h;
        else if (p->pose_mode && p->index && p->steps[p->index - 1U].action == STRAIGHT &&
                 recovery_yaw > 0.18f && recovery_yaw < 0.42f)
            p->entry_heading = p->line_exit_heading_rad;
    }
    p->action_start_heading = p->entry_heading;
    p->turn_approach_origin_cm = approach_origin;
    /* 八字出口纯惯导，制动滑行计入最后的接近距离。 */
    p->turn_approach_cm = route_is_ins_straight_push(p) ? 0.5f : row_pivot_approach_cm(p);
    bool uses_arc = route_uses_corner_arc(p);
    if (uses_arc) p->turn_approach_cm = 0.0f;
    Action eff_action = route_current_action(p);
    p->turn_approaching = !p->passing_junction && !uses_arc &&
                          p->steps[p->index].action != HEXAGON &&
                          eff_action != STRAIGHT && eff_action != STOP &&
                          !route_action_is_fork(eff_action);
    bool have_confirm = p->arc_confirm_valid;
    float confirm_cm = p->arc_confirm_cm;
    float confirm_h = p->arc_confirm_heading_rad;
    float confirm_raw_h = p->arc_confirm_raw_heading_rad;
    float confirm_x = p->arc_confirm_x_cm, confirm_y = p->arc_confirm_y_cm;
    p->arc_confirm_valid = false;
    if (uses_arc && have_confirm) {
        p->entry_heading = confirm_h;
        p->action_start_heading = confirm_h;
    } else if (!uses_arc && have_confirm &&
               !(configured && p->bar_hold_state == ROUTE_BAR_HOLD_TARGET && p->bar_hold_index == p->index)) {
        p->entry_heading = confirm_h;
        p->action_start_heading = was_braking ? h : confirm_raw_h;
    }
    reset_evidence(p, now);
    p->ins_gap_samples = 0;
    float anchor_x = have_confirm && isfinite(confirm_x) ? confirm_x : p->pose_axle_x_cm;
    float anchor_y = have_confirm && isfinite(confirm_y) ? confirm_y : p->pose_axle_y_cm;
    bool have_anchor_xy = p->pose_valid && isfinite(anchor_x) && isfinite(anchor_y);
    if (eff_action == STRAIGHT && !p->passing_junction && have_anchor_xy) {
        p->arc_anchor_x_cm = anchor_x;
        p->arc_anchor_y_cm = anchor_y;
        p->arc_anchor_valid = true;
    }
    if (uses_arc) {
        float arc_r = route_arc_radius_cm(p);
        float hbase = p->entry_heading;
        float corner_lead_cm = fmaxf(arc_r,
                                     GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM);
        if (start_corner(p)) corner_lead_cm = START_CORNER_LEAD_CM;
#if GRAY_CHANNEL_COUNT == 16U
        /* 仅对已分至两侧外区的 Y 口补偿迟确认。保留真实确认里程。 */
        if (p->last_confirmed_kind == JUNCTION_EVIDENCE_SEPARATED &&
            branch_sides(p->previous_line_mask) == 3U && route_is_grid_entry(p))
            corner_lead_cm -= GRID_ENTRY_SPLIT_LAG_CM;
#endif
        float base_confirm_cm = have_confirm ? confirm_cm : d;
        float target_abs = fabsf(route_turn_target_rad(p));
        float tan_len = arc_r * arc_half_tangent(target_abs);
        float v_turn = step_entry_limit(&p->steps[p->index]);
        float enter_tol = arc_entry_tolerance(target_abs, arc_r, v_turn);
        float e_confirm_cm = base_confirm_cm + corner_lead_cm - tan_len;
        float k_confirm_cm = base_confirm_cm + corner_lead_cm;
        float overrun_cm = d - e_confirm_cm;
        if (AUTO_STOP_ENABLED && was_braking && have_confirm && overrun_cm > 0.0f) {
            if (d > k_confirm_cm + enter_tol) {
                fail(p, ROUTE_FAILURE_ENTRY_SPEED);
                return;
            }
            if (overrun_cm > enter_tol) {
                /* 入口制动滑行越过入弧切点容差但仍在角点前：降级紧凑切点枢轴，避免带着车后圆心入弧 */
                p->arc_brake_fallback_pivot = true;
                p->turn_approach_cm = row_pivot_approach_cm(p);
                p->turn_approach_origin_cm = confirm_cm;
                p->turn_approaching = !p->passing_junction &&
                                      p->steps[p->index].action != HEXAGON &&
                                      eff_action != STRAIGHT && eff_action != STOP &&
                                      !route_action_is_fork(eff_action) &&
                                      (d - confirm_cm < p->turn_approach_cm);
                uses_arc = false;
            } else if (p->pose_valid && isfinite(p->pose_axle_x_cm) && isfinite(p->pose_axle_y_cm)) {
                p->arc_entry_override = true;
                p->arc_entry_x_cm = p->pose_axle_x_cm;
                p->arc_entry_y_cm = p->pose_axle_y_cm;
            }
        }
        if (uses_arc) {
            p->arc_base_heading_rad = p->arc_desired_heading_rad = hbase;
            p->arc_last_heading = h;
            p->arc_corner_cm = k_confirm_cm;
            p->arc_start_cm = d;
            if (have_anchor_xy) {
                float wh0 = hbase + p->start_heading_rad;
                float ux, uy;
                fast_sincosf(wh0, &uy, &ux);
                p->arc_anchor_x_cm = anchor_x + corner_lead_cm * ux;
                p->arc_anchor_y_cm = anchor_y + corner_lead_cm * uy;
                p->arc_anchor_valid = true;
            }
        }
    }
    update_arc_disabled_reason(p);
    if (!p->passing_junction) {
        p->post_turn_slow = false;
        p->post_turn_samples = 0;
    }
    p->last_arc_ms = now;
    p->arc_just_exited = false;
    p->arc_exit_speed_cm_s = 0.0f;
    if (p->steps[p->index].action == HEXAGON && !p->passing_junction) {
        /* reset_evidence 已清空导航状态，首次采样再建立圆心和入弧里程。 */
        HexagonNavigation *x = &p->hexagon;
        x->state = HEXAGON_ENTERING;
        x->phase_ms = x->action_ms = x->line_ms = now;
        x->phase_cm = x->line_cm = x->branch_cm = d;
        x->hold_heading = x->target_heading = p->entry_heading;
        x->speed_cm_s = p->steps[p->index].turn_speed;
    }
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void accept_target(RoutePlanner *p, float d, float h, uint32_t now)
{
    if (p->steps[p->index].action == STOP) {
        if (another_lap(p)) {
            ++p->completed_laps;
            p->return_axis_valid = false;
            p->lap_boundary = true;
            begin_action(p, d, h, now);
            return;
        }
        ++p->completed_laps;
        p->state = ROUTE_FINISHED;
        p->stop_pending = true;
        return;
    }
    begin_action(p, d, h, now);
}

static void anchor_next_segment(RoutePlanner *p, float d, uint32_t now)
{
    p->next_segment_origin_cm = d;
    p->next_segment_ms = now;
    if (!p->passing_junction && route_uses_corner_arc(p) && !start_corner(p)) {
        float R = route_arc_radius_cm(p);
        float arc_out = (p->pose_valid && p->arc_anchor_valid) ? p->arc_along_cm : (R * arc_half_tangent(fabsf(route_turn_target_rad(p))));
        float extra_out = fminf(R + 4.0f, fmaxf(0.0f, arc_out - WHEEL_TRACK_CM * 0.5f));
        p->next_segment_origin_cm -= extra_out;
    }
    p->next_segment_origin_valid = true;
    p->search_pending = false;
}

static void enter_clear(RoutePlanner *p, float d, uint32_t now)
{
    Action a = route_current_action(p);
    bool is_turn = a != STRAIGHT && !route_action_is_fork(a);
    p->state = ROUTE_CLEARING;
    if (!p->passing_junction && is_turn) {
        p->post_turn_slow = p->pose_mode;
        p->post_turn_samples = 0;
    } else if (!p->passing_junction) {
        p->post_turn_slow = false;
        p->post_turn_samples = 0;
    }
    p->phase_ms = now;
    p->clear_cm = d;
    p->exit_count = 0;
    p->exit_candidate_pending = false;
    p->turn_capturing = false;
    p->turn_ended_on_line = true;
    if (!p->passing_junction && is_turn) anchor_next_segment(p, d, now);
    if (!is_turn) {
        p->capture_line_ms = now;
        p->capture_line_cm = d;
    }
}

bool route_centered(const GrayObservation *o)
{
    return route_narrow(o) && o->white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
           !route_has_branch(o) && fabsf(o->position) <= POST_TURN_CENTER_LIMIT;
}

static bool post_turn_sample_ok(const GrayObservation *o, float h, float ref_heading)
{
    return fabsf(fast_wrap_rad(ref_heading - h)) <= POST_TURN_ALIGNED_HEADING_RAD &&
           route_centered(o);
}

static bool complete_clear(RoutePlanner *p, float d, float h, uint32_t now)
{
    (void)h;
    bool passed = p->passing_junction;
    if (passed) {
        p->passing_junction = false;
    } else {
        p->index = p->lap_boundary ? 0U : p->index + 1U;
        p->lap_boundary = false;
        if (p->index >= p->count) {
            fail(p, ROUTE_FAILURE_INVALID);
            return false;
        }
#if GRAY_CHANNEL_COUNT == 16U
        /* 仅在前一弯真正离口且已重建本段原点时启用，直接跳步不能授权。 */
        p->dash_ins_armed = p->pose_mode && p->next_segment_origin_valid &&
                            p->steps[p->index].corner_arc_enabled == ROUTE_ARC_FROM_EXIT;
#endif
        if (step_is_line_arc(&p->steps[p->index])) {
            p->triangle_exit_valid = false;
            p->triangle_lane_mask = 0;
            p->triangle_x_corrected = false;
        }
        p->junctions_seen = 0;
        if (p->post_turn_samples >= LINE_CONFIRM_SAMPLES) {
            p->post_turn_slow = false;
            p->arc_just_exited = false;
        }
        p->origin_cm = p->next_segment_origin_valid ? p->next_segment_origin_cm : p->clear_cm;
        p->segment_ms = p->next_segment_origin_valid ? p->next_segment_ms : p->phase_ms;
        p->final_segment_origin_cm = p->origin_cm;
        p->search_pending = p->steps[p->index].segment_length_cm > 0.0f &&
                            d - p->origin_cm >= p->steps[p->index].segment_length_cm;
        if (p->search_pending) {
            p->search_ms = now;
            p->search_origin_cm = d;
        }
    }
    p->final_segment_active = true;
    p->state = ROUTE_FOLLOW;
    p->arc_brake_fallback_pivot = false;
    /* 出弯轴的角点仍供 FOLLOW 失线横偏控制使用。只保留尚未对准的
     * 有效圆弧锚点，下一动作仍由 begin_action 清除并重新建立。 */
    bool keep_exit_anchor = !passed && p->pose_valid && p->arc_just_exited &&
                            p->arc_anchor_valid;
    reset_evidence(p, now);
    p->arc_anchor_valid = keep_exit_anchor;
    update_arc_disabled_reason(p);
    return true;
}

float route_eight_return_inward(const RoutePlanner *p)
{
    if (p->state != ROUTE_CLEARING || !p->return_axis_valid ||
        !p->ins_trigger_by_distance) return 0.0f;
    return p->steps[p->index].angle_deg > 0 ? 1.0f : -1.0f;
}

/* 末弧切入、弧内和离弧共用同一条入口法向。 */
static float __attribute__((noinline)) return_projection_cm(const RoutePlanner *p)
{
    return p->return_dx * p->pose_axle_x_cm + p->return_dy * p->pose_axle_y_cm - p->return_d;
}

/* 按切点和半径各一份补偿修正横偏估计。额外的响应提前量不计入横偏。 */
static float __attribute__((noinline)) return_cross_cm(const RoutePlanner *p)
{
    return return_projection_cm(p) - EIGHT_RETURN_AXIS_CM + 2.0f * p->return_cut_cm;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void hexagon_update(RoutePlanner *p, const GrayObservation *o, float d, float h,
                           uint32_t now, bool adjacent)
{
    HexagonNavigation *x = &p->hexagon;
    int dir = route_turn_target_rad(p) >= 0.0f ? 1 : -1;
    float target_rad = fabsf(route_turn_target_rad(p));
    float h0 = p->entry_heading;
    float hbase = h0;
    float axle_x = p->pose_axle_x_cm, axle_y = p->pose_axle_y_cm;
    x->speed_cm_s = step_entry_limit(&p->steps[p->index]);
    const RouteStep *step = &p->steps[p->index];
    bool first_arc = step_is_line_arc(step);
#if GRAY_CHANNEL_COUNT != 16U
    (void)adjacent;
    (void)o;
#endif
    if (first_arc && x->state == HEXAGON_ENTERING) {
        float bin = d - p->origin_cm - 64.0f;
        if (bin >= 0 && bin < sizeof p->node_mask_by_cm / sizeof p->node_mask_by_cm[0])
            p->node_mask_by_cm[(unsigned)bin] |= o->line_mask;
        /* X 只校正切入位置，不改变航向、不重新授权。没有分支也按原里程继续。 */
        if (!p->triangle_x_corrected && fabsf(d - p->triangle_x_cm) <= 7.0f) {
            uint16_t added = o->line_mask & ~p->triangle_lane_mask;
            uint8_t sides = (popcount16(added & GRAY_LEFT_OUTER_MASK) >= 2U ? 1U : 0U) |
                            (popcount16(added & GRAY_RIGHT_OUTER_MASK) >= 2U ? 2U : 0U);
            bool branch = sides && o->line_mask != GRAY_MASK_ACTIVE && o->region_count <= 3U &&
                          o->white_count >= GRAY_JUNCTION_MIN_BITS &&
                          popcount16(o->line_mask & p->triangle_lane_mask) >= 2U;
            if (!adjacent || !branch) {
                x->branch_samples = 0;
            } else {
                if (!x->branch_samples || !(p->candidate_sides & sides)) {
                    x->branch_cm = d;
                    x->branch_samples = 0;
                    p->candidate_sides = sides;
                }
                p->candidate_sides &= sides;
                if (x->branch_samples < JUNCTION_EDGE_CONFIRM_SAMPLES) ++x->branch_samples;
                if (x->branch_samples >= JUNCTION_EDGE_CONFIRM_SAMPLES &&
                    d - x->branch_cm >= JUNCTION_EDGE_CONFIRM_CM) {
                    /* 失效通道可能漏掉前半条横臂，晚确认只微调预计点。 */
                    p->triangle_x_cm = GRAY_MASK_DISABLED ? fminf(d, p->triangle_x_cm + TRIANGLE_X_LATE_CM) : d;
                    p->triangle_x_corrected = true;
                }
            }
        }
    }
    /* 紧凑连续弧不沿用大环岛的 400 cm 盲行余量。失去转角反馈时禁止在弧中重新搜口。 */
    float ref_cm = first_arc ? p->triangle_x_cm : p->turn_approach_origin_cm;
    const float R = route_hexagon_radius_cm(p);
    if (AUTO_STOP_ENABLED && (route_is_triangle_arc(p) || p->return_axis_valid) &&
        (d - ref_cm >= step->turn_approach_cm +
             R * target_rad + POSE_BOUNDED_LOSS_CM ||
         (uint32_t)(now - x->action_ms) >= JUNCTION_ACTION_TIMEOUT_MS)) {
        fail(p, ROUTE_FAILURE_WINDOW);
        return;
    }
    if (AUTO_STOP_ENABLED && ((uint32_t)(now - x->action_ms) >= HEXAGON_ACTION_TIMEOUT_MS ||
        fabsf(d - p->entry_cm) >= HEXAGON_ACTION_MAX_CM)) {
        fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
    }
    float net = (h - h0) * (float)dir;
    if (AUTO_STOP_ENABLED && net < -JUNCTION_WRONG_WAY_RAD) { fail(p, ROUTE_FAILURE_WRONG_WAY); return; }
    if (AUTO_STOP_ENABLED && net > target_rad + HEXAGON_OVERANGLE_RAD) { fail(p, ROUTE_FAILURE_TURN_LIMIT); return; }

    if (x->state == HEXAGON_ENTERING) {
        bool ins_arc = step_is_ins_hexagon_arc(step);
        float approach_cm = step->turn_approach_cm > 0.0f
                                ? step->turn_approach_cm
                                : (ins_arc ? 0.0f : HEXAGON_ARC_APPROACH_CM);
        float v0_d = p->origin_cm + step->segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM;
        /* 直线入口的制动滑行也计入里程。 */
        bool reached = first_arc ? d - p->triangle_x_cm >= approach_cm :
            (d - p->entry_cm >= approach_cm || (!ins_arc && step->segment_length_cm > 0.0f && d >= v0_d));
        if (!reached) {
            x->turning = false;
            x->use_line = false;
            x->target_heading = hbase;
#if GRAY_CHANNEL_COUNT == 16U
            /* X 附近屏蔽斜边，直线段只修正本帧，不旋转两弧基准。 */
            if (first_arc && fabsf(d - p->triangle_x_cm) > 10.0f &&
                route_narrow(o) && o->white_count >= 2 && o->white_count <= 5) {
                x->use_line = true;
                x->target_heading += 0.08f * o->position;
                if (d < p->triangle_x_cm) p->triangle_lane_mask = o->line_mask;
            }
#endif
            return;
        }
        float wh0 = hbase + p->start_heading_rad;
        float sy = 0.0f, cx = 1.0f;
        fast_sincosf(wh0, &sy, &cx);
        float nx = -(float)dir * sy, ny = (float)dir * cx;
        if (first_arc && p->pose_valid) {
            p->triangle_exit_x_cm = axle_x - TRIANGLE_EXIT_OFFSET_CM * nx;
            p->triangle_exit_y_cm = axle_y - TRIANGLE_EXIT_OFFSET_CM * ny;
            p->triangle_exit_valid = true;
        }
        if (p->pose_valid) {
            x->center_x_cm = axle_x + R * nx;
            x->center_y_cm = axle_y + R * ny;
            x->last_alpha_rad = atan2f(-ny, -nx);
        }
        x->phase_ms = now;
        x->phase_cm = d;
        x->arc_progress_rad = 0.0f;
        x->radius_err_cm = 0.0f;
        x->turning = true;
        x->use_line = false;
        x->target_heading = hbase;
        x->state = HEXAGON_FOLLOWING;
        return;
    }
    if (x->state == HEXAGON_FOLLOWING) {
        float s_arc = fmaxf(0.0f, d - x->phase_cm);
        float phi = s_arc / R;
        float radial_trim = 0.0f;
        if (p->pose_valid) {
            float rx = axle_x - x->center_x_cm, ry = axle_y - x->center_y_cm;
            float r = fast_hypot(rx, ry);
            x->radius_err_cm = r - R;
            if (r > 5.0f) {
                float alpha = atan2f(ry, rx);
                x->arc_progress_rad += fast_wrap_rad(alpha - x->last_alpha_rad) * (float)dir;
                x->last_alpha_rad = alpha;
                phi = fmaxf(0.0f, x->arc_progress_rad);
            } else {
                x->arc_progress_rad = phi;
            }
            float max_trim = (target_rad - phi < 0.35f) ? 0.10f : HEXAGON_ARC_RADIAL_MAX_RAD;
            radial_trim = fmaxf(-max_trim, fminf(max_trim, HEXAGON_ARC_RADIAL_KP * x->radius_err_cm));
            if (target_rad - phi < 0.25f) radial_trim *= fmaxf(0.0f, (target_rad - phi) / 0.25f);
        } else {
            x->arc_progress_rad = phi;
            x->radius_err_cm = 0.0f;
        }
        x->target_heading = hbase + (float)dir * (fminf(target_rad, phi) + radial_trim);
        x->turning = true;
        float yaw_progress = (h - hbase) * (float)dir;
        if (p->return_axis_valid && p->ins_trigger_by_distance && p->pose_valid) {
            /* 记录短接线附近从外侧扫到内侧的横带，或其后连续的外侧窄线。
             * 只供离弧后选参考轴，弧内不改目标或授权。 */
            if (ESC_ENABLED && p->return_cut_cm >= EIGHT_TIGHT_SEARCH_CM) {
                unsigned outer = dir > 0 ? GRAY_LEFT_OUTER_MASK : GRAY_RIGHT_OUTER_MASK;
                unsigned inner = dir > 0 ? GRAY_RIGHT_OUTER_MASK : GRAY_LEFT_OUTER_MASK;
                bool early = s_arc < 10.0f;
                bool band = adjacent && route_narrow(o) && (!early || o->white_count >= 2);
                if (band && (early ? !(o->line_mask & inner) : !(o->line_mask & ~outer))) {
                    if (x->branch_samples < LINE_CONFIRM_SAMPLES) ++x->branch_samples;
                    if (x->branch_samples >= LINE_CONFIRM_SAMPLES) {
                        if (early) p->return_stripe_seen = true;
                        else p->return_inner_path = true;
                    }
                } else {
                    x->branch_samples = 0;
                    if (early && band && !(o->line_mask & ~inner))
                        p->return_inner_path = p->return_stripe_seen;
                }
            }
            /* 末弧余角 θ 时沿回程法向还会走 R(1-cos θ)。预判切点外冲，
             * 在到角前收紧曲率，避免先越过长直线再反向补偿。 */
            float rem = target_rad - yaw_progress;
            if (rem < 0.6f) {
                p->return_cross_cm = return_cross_cm(p);
                float over = p->return_cross_cm + 0.5f * R * rem * rem;
                x->target_heading += dir * 0.04f * fminf(INS_EXIT_HALF_TRACK_CM, fmaxf(0, over));
            }
        }
        if (yaw_progress >= target_rad - HEXAGON_ARC_EXIT_TOL_RAD &&
            s_arc >= HEXAGON_ARC_MIN_PROGRESS_RATIO * R * target_rad &&
            (!p->pose_valid || x->arc_progress_rad >= target_rad - 0.35f)) {
            x->turning = false;
            x->state = HEXAGON_DONE;
            /* 连续同向弧共用轮地响应。由前一弧到角时的外扩量补偿末弧切点。 */
            if (p->return_axis_valid && fabsf(step->angle_deg) == 90.0f) {
                p->return_lead_cm = fminf(7.0f, fmaxf(0, x->radius_err_cm * EIGHT_RETURN_LEAD_GAIN));
#if ESC_ENABLED
                /* 仅当下环外扩且已经接近末弧切点时介入，防止正常过弯切到短接线。 */
                float remaining = EIGHT_RETURN_PROJECTION_CM - p->return_lead_cm - return_projection_cm(p);
                float extra = 6.0f * (p->return_lead_cm - EIGHT_TIGHT_LEAD_CM);
                p->return_cut_cm = fmaxf(0, fminf(EIGHT_TIGHT_MAX_CM,
                    fminf(extra, EIGHT_TIGHT_LINK_PROJ_CM - remaining)));
#endif
            }
            p->line_exit_confirmed = true;
            p->line_exit_heading_rad = hbase + (float)dir * target_rad;
            p->arc_just_exited = true;
            p->arc_exit_speed_cm_s = step_entry_limit(&p->steps[p->index]);
            enter_clear(p, d, now);
        }
    }
}

size_t route_planning_index(const RoutePlanner *p)
{
    if (p->state == ROUTE_CLEARING && !p->passing_junction && p->next_segment_origin_valid) {
        size_t next = p->lap_boundary ? 0U : p->index + 1U;
        if (next < p->count) return next;
    }
    return p->index;
}

float route_planning_origin(const RoutePlanner *p)
{
    return route_planning_index(p) == p->index ? p->origin_cm : p->next_segment_origin_cm;
}

float route_planning_entry_speed_limit(const RoutePlanner *p)
{
    size_t idx = route_planning_index(p);
    return idx < p->count ? step_entry_limit(&p->steps[idx]) : 0.0f;
}

static void refresh_distance(RoutePlanner *p, float d, uint32_t now)
{
    p->final_segment_active = true;
    p->final_segment_origin_cm = p->origin_cm;
    if (p->state == ROUTE_FOLLOW && !p->search_pending &&
        p->steps[p->index].segment_length_cm > 0.0f &&
        d - p->origin_cm >= p->steps[p->index].segment_length_cm) {
        p->search_pending = true;
        p->search_ms = now;
        p->search_origin_cm = d;
    }
}

float route_cruise_speed(const RoutePlanner *p)
{
    if (!p || p->index >= p->count) return 0.0f;
    return (float)p->steps[p->index].cruise_speed;
}

/* 来向只取自已完成的入口或格内圆弧。 */
static bool grid_entry_at(const RoutePlanner *p, size_t i)
{
    if (!i) return false;
    const RouteStep *s = &p->steps[i];
    return p->steps[i - 1U].action == INS_EXIT && s->corner_arc_enabled &&
           s->action == CUSTOM_TURN && fabsf(s->angle_deg) == 45.0f;
}

bool route_is_grid_entry(const RoutePlanner *p)
{
    return p && p->index < p->count && grid_entry_at(p, p->index);
}

#if GRAY_CHANNEL_COUNT == 16U
/* 只从入口或格内弯接续。返回下一行要求的灰度分支方向，含末端 45° 出口。 */
static uint8_t grid_branch(const RoutePlanner *p, size_t i)
{
    if (!i || i >= p->count) return 0;
    const RouteStep *s = &p->steps[i];
    if (!s->corner_arc_enabled || s->segment_length_cm <= 0.0f) return 0;
    if (p->steps[i - 1U].arc_radius_cm != CORNER_ARC_GRID_RADIUS_CM &&
        !grid_entry_at(p, i - 1U)) return 0;
    if (s->action == CUSTOM_TURN && fabsf(s->angle_deg) == 45.0f)
        return s->angle_deg < 0 ? 1U : 2U;
    if (s->arc_radius_cm != CORNER_ARC_GRID_RADIUS_CM) return 0;
    return s->action == LEFT ? 1U : s->action == RIGHT ? 2U : 0;
}

#if ROUTE_SCHEME_SELECT == 8
/* B468 的 G(3,1) 左横臂可能断成两区。左半排至少六路且触及左端和中心，
 * 不把远侧亮点计入宽度。离口交接与常规候选使用同一判据。 */
static bool grid_468_split_left(size_t i, const GrayObservation *o)
{
    return i == 19U && o->region_count == 2U && (o->line_mask & 1U) &&
           (o->line_mask & GRAY_CENTER_MASK) &&
           popcount16(o->line_mask & GRAY_LEFT_HALF_MASK) >= GRAY_HISTORY_WIDE_MIN_BITS;
}
#endif

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static bool grid_handoff(const RoutePlanner *p, const GrayObservation *o, float d)
{
    if (o->white_count < GRAY_HISTORY_WIDE_MIN_BITS) return false;
    size_t next = p->index + 1U;
    uint8_t sides = branch_sides(o->line_mask);
    if (!(sides & grid_branch(p, next))) return false;
    if (o->region_count != 1U &&
#if ROUTE_SCHEME_SELECT == 8
        !grid_468_split_left(next, o) &&
#endif
        (o->white_count < 8U || !(o->line_mask & GRAY_CENTER_MASK) || sides != 3U)) return false;
    return d + ROUTE_GATE_LOOKAHEAD_CM - p->next_segment_origin_cm >= p->steps[next].segment_length_cm;
}
#endif

bool route_target_ready(const RoutePlanner *p, float d, bool next)
{
    if (p->index >= p->count) return false;
    const RouteStep *s = &p->steps[p->index];
    if (route_is_ins_straight_push(p) && d - p->origin_cm < INS_RETURN_MIN_GATE_CM)
        return false;
    if (s->segment_length_cm > 0.0f)
        return d + ROUTE_GATE_LOOKAHEAD_CM - p->origin_cm >= s->segment_length_cm;
    return p->junctions_seen + (next ? 1U : 0U) >= s->junction_count;
}

bool route_recover_navigation(RoutePlanner *p, float d, float h, uint32_t now)
{
    if (!p || p->state != ROUTE_FAILED || p->index >= p->count ||
        p->return_axis_valid || route_is_ins_straight_push(p) || /* 回程短横线不能用作故障恢复线。 */
        !isfinite(d) || !isfinite(h) ||
        p->failure == ROUTE_FAILURE_INVALID || p->failure == ROUTE_FAILURE_WINDOW ||
        p->failure == ROUTE_FAILURE_WRONG_WAY ||
        p->failure == ROUTE_FAILURE_TURN_LIMIT || p->failure == ROUTE_FAILURE_EXIT_LOST ||
        p->failure == ROUTE_FAILURE_CLEAR_LINE_LOST || p->failure == ROUTE_FAILURE_EXIT_RECAPTURE)
        return false;
    p->navigation_warning = p->failure;
    if (p->navigation_recoveries < UINT32_MAX) ++p->navigation_recoveries;
    p->failure = ROUTE_FAILURE_NONE;
    reset_evidence(p, now);
    p->state = ROUTE_RECOVERING;
    p->phase_ms = now;
    p->clear_cm = d;
    p->entry_heading = h;
    p->capture_line_ms = now;
    p->capture_line_cm = d;
    return true;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void corner_arc_update(RoutePlanner *p, float d, float h, float px, float py, float dt)
{
    float dir = route_turn_target_rad(p) < 0.0f ? -1.0f : 1.0f;
    float target = fabsf(route_turn_target_rad(p));
    const float R = route_arc_radius_cm(p), track = WHEEL_TRACK_CM;
    float v = step_entry_limit(&p->steps[p->index]);
    float h0 = p->arc_base_heading_rad;
    float wh0 = h0 + p->start_heading_rad;
    static bool arc_sc_valid = false;
    static float c_target = 0.0f, c_wh0 = 0.0f, c_dir = 0.0f, c_R = 0.0f;
    static float tan_len = 0.0f, ux = 1.0f, uy = 0.0f, ox = 1.0f, oy = 0.0f;
    if (!arc_sc_valid || target != c_target || wh0 != c_wh0 || dir != c_dir || R != c_R) {
        tan_len = R * arc_half_tangent(target);
        fast_sincosf(wh0, &uy, &ux);
        float out_w = wh0 + dir * target;
        fast_sincosf(out_w, &oy, &ox);
        c_target = target;
        c_wh0 = wh0;
        c_dir = dir;
        c_R = R;
        arc_sc_valid = true;
    }
    float nx = dir > 0.0f ? -uy : uy, ny = dir > 0.0f ? ux : -ux;
    bool use_2d = p->pose_valid && p->arc_anchor_valid;
    float Kx = 0.0f, Ky = 0.0f, Cx = 0.0f, Cy = 0.0f, Ex = 0.0f, Ey = 0.0f, proj;
    if (use_2d) {
        Kx = p->arc_anchor_x_cm; Ky = p->arc_anchor_y_cm;
        if (p->arc_entry_override) {
            Ex = p->arc_entry_x_cm; Ey = p->arc_entry_y_cm;
        } else {
            Ex = Kx - tan_len * ux;  Ey = Ky - tan_len * uy;
        }
        Cx = Ex + R * nx;        Cy = Ey + R * ny;
        proj = (Kx - px) * ux + (Ky - py) * uy;
        p->arc_lateral_cm = (px - Ex) * nx + (py - Ey) * ny;
    } else {
        proj = p->arc_corner_cm - d;
        p->arc_lateral_cm = 0.0f;
    }
    p->arc_roll_cm = proj - tan_len;
    float enter_tol = arc_entry_tolerance(target, R, v);
    /* 关扇时预留内轮降速时间，进入格内切点前提前给差速。 */
    if (!ESC_ENABLED && R == CORNER_ARC_GRID_RADIUS_CM) enter_tol *= 1.25f;
    if (!p->arc_active && p->arc_roll_cm <= enter_tol &&
        (!use_2d || fabsf(p->arc_lateral_cm) <= CORNER_ARC_EXIT_TOL_CM * 4.0f)) {
        p->arc_active = true;
        p->arc_start_cm = d;
        p->arc_last_heading = h;
        p->arc_yaw_rate_rad_s = 0.0f;
        p->arc_progress_rad = 0.0f;
        p->arc_entry_lead_rad = fminf(0.5f * target, fmaxf(0.0f, p->arc_roll_cm) / R);
    }
    float s_arc = p->arc_active ? fmaxf(0.0f, d - p->arc_start_cm) : 0.0f;
    if (use_2d) {
        float rx = px - Cx, ry = py - Cy;
        float alpha = atan2f(ry, rx);
        static bool arc_in_valid = false;
        static float c_ex_cx = 0.0f, c_ey_cy = 0.0f, alpha_in = 0.0f;
        float ex_cx = Ex - Cx, ey_cy = Ey - Cy;
        if (!arc_in_valid || ex_cx != c_ex_cx || ey_cy != c_ey_cy) {
            alpha_in = atan2f(ey_cy, ex_cx);
            c_ex_cx = ex_cx;
            c_ey_cy = ey_cy;
            arc_in_valid = true;
        }
        p->arc_radius_err_cm = fast_hypot(rx, ry) - R;
        float dphi = fast_wrap_rad(alpha - alpha_in) * dir;
        if (dphi < -0.5f && p->arc_progress_rad > 0.5f * target) dphi += 6.2831853f;
        float phi_geom = dphi < 0.0f ? 0.0f : (dphi > target ? target : dphi);
        float phi_s = p->arc_active ? fminf(target, s_arc / R) : 0.0f;
        float raw_prog;
        if (!p->arc_active) {
            raw_prog = 0.0f;
        } else if (dphi < 0.0f) {
            float pre_cap = p->arc_entry_lead_rad > 0.0f ? p->arc_entry_lead_rad : target;
            raw_prog = fminf(pre_cap, phi_s);
        } else {
            raw_prog = fminf(target, phi_geom + p->arc_entry_lead_rad);
        }
        p->arc_progress_rad = p->arc_active ? fmaxf(p->arc_progress_rad, raw_prog) : 0.0f;
        p->arc_along_cm = (px - Kx) * ox + (py - Ky) * oy;
        p->arc_across_cm = (px - Kx) * (-oy) + (py - Ky) * ox;
    } else {
        p->arc_radius_err_cm = 0.0f;
        p->arc_progress_rad = p->arc_active ? fminf(target, s_arc / R) : 0.0f;
        p->arc_along_cm = tan_len;
        p->arc_across_cm = 0.0f;
    }
    float arc_turn = (h - h0) * dir;
    float settle_rad = route_corner_arc_settle_rad_r(target, v, R);
    p->arc_settle_rad = settle_rad;
    float rem_rad = fmaxf(0.0f, target - fmaxf(p->arc_progress_rad, arc_turn));
    float radial_trim = 0.0f;
    if (use_2d && p->arc_active) {
        float out_err = -dir * p->arc_across_cm;
        float rad_cmd = CORNER_ARC_RADIAL_KP * p->arc_radius_err_cm;
        if (p->arc_progress_rad >= 0.45f * target && out_err > 0.0f)
            rad_cmd = fmaxf(rad_cmd, 0.16f * out_err);
        radial_trim = fmaxf(-CORNER_ARC_RADIAL_MAX_RAD, fminf(CORNER_ARC_RADIAL_MAX_RAD, rad_cmd));
        if (rem_rad < settle_rad && p->arc_radius_err_cm <= 1.5f && out_err <= 1.0f)
            radial_trim *= rem_rad / settle_rad;
    }
    p->arc_desired_heading_rad = p->arc_active ? (h0 + dir * (p->arc_progress_rad + radial_trim)) : h0;
    p->arc_outer_cm_s = p->arc_active ? v * (1.0f + track / (2.0f * R)) : v;
    float diff_target = p->arc_active ? (v * track) / (2.0f * R) : 0.0f;
    float step = CORNER_ARC_DIFF_SLEW_CM_S2 * dt;
    p->arc_diff_slew_cm_s = diff_target > p->arc_diff_slew_cm_s
                                ? fminf(diff_target, p->arc_diff_slew_cm_s + step)
                                : fmaxf(diff_target, p->arc_diff_slew_cm_s - step);
    p->arc_diff_cm_s = p->arc_diff_slew_cm_s;
    p->arc_heading_err_rad = fast_wrap_rad(h - (h0 + dir * target));
    if (dt > 0.0f) {
        float raw = fast_wrap_rad(h - p->arc_last_heading) / dt;
        p->arc_yaw_rate_rad_s += (dt / (JUNCTION_YAW_FILTER_TAU_S + dt)) * (raw - p->arc_yaw_rate_rad_s);
    }
    p->arc_last_heading = h;
    float actual_turn = (h - p->entry_heading) * dir;
    if (p->arc_active &&
        s_arc >= CORNER_ARC_MIN_PROGRESS_RATIO * R * target &&
        arc_turn >= (route_is_grid_entry(p) ? target : target - CORNER_ARC_EXIT_TOL_RAD) &&
        actual_turn >= target - POST_TURN_ALIGNED_HEADING_RAD - CORNER_ARC_EXIT_TOL_RAD)
        p->corner_arc_complete = true;
}

#if GRAY_CHANNEL_COUNT == 16U
/* 直道上两次观察到的白线点，用局部里程和 IMU 计算实线切向。 */
static void survey_axis(RoutePlanner *p, const GrayObservation *o, float d, float h)
{
    float progress = d - p->origin_cm;
    if (p->survey_state >= 2 || !p->pose_mode || progress < 8.0f ||
        (p->survey_state && d - p->survey_d < 30.0f) ||
        o->kind != GRAY_VALID || o->region_count != 1U ||
        o->white_count < 2U || o->white_count > GRAY_CENTER_CLEAR_MAX_WIDTH) return;
    float s, c;
    fast_sincosf(h + p->start_heading_rad, &s, &c);
    float side = o->position * (GRAY_SENSOR_HALF_SPAN_CM / 7.0f);
    float x = p->pose_axle_x_cm + GRAY_FORWARD_OFFSET_CM*c - side*s;
    float y = p->pose_axle_y_cm + GRAY_FORWARD_OFFSET_CM*s + side*c;
    if (!p->survey_state) {
        p->survey_x = x;
        p->survey_y = y;
        p->survey_d = d;
        p->survey_state = 1;
    } else {
        x -= p->survey_x;
        y -= p->survey_y;
        float along = x*c+y*s;
        if (along < 20.0f) return;
        float trim = (y*c-x*s)/along;
        if (fabsf(trim) > 0.24f) return;
        p->survey_h = h + trim;
        p->survey_state = 2;
    }
}
#endif

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static bool recent_approach(const RoutePlanner *p, float d, uint32_t now, float limit)
{
    return (uint32_t)(now - p->approach_center_ms) < JUNCTION_CENTER_MEMORY_MS &&
           d >= p->approach_center_cm && d - p->approach_center_cm <= limit;
}

#if GRAY_CHANNEL_COUNT == 16U
/* 首弯只认连续伸向转弯侧的实心横臂。早到窗口先核对来线，
 * 一旦进候选，每帧重验形状，避免确认中途来线记忆恰好到期。 */
static inline bool dash_first_arm(const GrayObservation *o, uint16_t outer,
                                  bool early, bool recent_center, bool continuing)
{
    return (!early || recent_center || continuing) &&
           o->region_count == 1U && o->white_count >= 7U &&
           o->line_mask != GRAY_MASK_ACTIVE && (o->line_mask & outer) == outer;
}
#endif

void route_update_pose(RoutePlanner *p, GrayObservation o, float d, float h, uint32_t now,
                       float axle_x_cm, float axle_y_cm)
{
    if (p->state == ROUTE_FINISHED || p->state == ROUTE_FAILED || p->state == ROUTE_DISABLED) return;
    if (!p->valid || p->index >= p->count || !isfinite(d) || !isfinite(h) ||
        !isfinite(p->measured_left_cm_s) || !isfinite(p->measured_right_cm_s)) {
        fail(p, ROUTE_FAILURE_INVALID);
        return;
    }
    p->pose_valid = POSE_NAV_ENABLED && isfinite(axle_x_cm) && isfinite(axle_y_cm) &&
                    p->count > 0U && p->count <= ROUTE_MAX_STEPS;
    p->pose_mode = p->pose_valid;
    p->pose_axle_x_cm = axle_x_cm;
    p->pose_axle_y_cm = axle_y_cm;
    const RouteStep *s = &p->steps[p->index];
    update_bar_hold(p, &o, d, h, now);
    if (p->state == ROUTE_FAILED) return;

    bool adjacent = (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS;
    p->last_sample_ms = now;

    bool ins_link = (step_is_ins_hexagon_arc(s) && (follows_line_arc(p) || p->return_axis_valid)) ||
                    (p->return_axis_valid && route_is_ins_straight_push(p));
    if (AUTO_STOP_ENABLED && ins_link && (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE || p->state == ROUTE_BRAKING) &&
        ((uint32_t)(now - p->segment_ms) >= POSE_BOUNDED_LOSS_MS ||
         d - p->origin_cm >= s->segment_length_cm + INS_NODE_OVERRUN_CM)) {
        fail(p, ROUTE_FAILURE_WINDOW);
        return;
    }
    if (p->state == ROUTE_RECOVERING) {
        if (LINE_LOSS_STOP_ACTIVE &&
            ((uint32_t)(now - p->capture_line_ms) >= NAVIGATION_RECOVERY_MS ||
             fabsf(d - p->capture_line_cm) >= NAVIGATION_RECOVERY_CM)) {
            fail(p, ROUTE_FAILURE_EXIT_LOST);
            return;
        }
        bool narrow = route_narrow(&o);
        if (!narrow || !adjacent) { p->exit_count = 0; p->exit_candidate_pending = false; }
        if (narrow && !p->exit_candidate_pending) {
            p->exit_candidate_pending = true; p->exit_candidate_ms = now; p->exit_candidate_cm = d;
        }
        if (narrow && p->exit_count < LINE_CONFIRM_SAMPLES) ++p->exit_count;
        if (narrow && p->exit_count >= LINE_CONFIRM_SAMPLES) { p->capture_line_ms = now; p->capture_line_cm = d; }
        if (p->exit_count >= LINE_CONFIRM_SAMPLES &&
            (uint32_t)(now - p->exit_candidate_ms) >= JUNCTION_COUNT_CLEAR_MS &&
            d - p->exit_candidate_cm >= JUNCTION_COUNT_CLEAR_CM) {
            p->passing_junction = false;
            p->state = ROUTE_FOLLOW;
            reset_evidence(p, now);
        }
        return;
    }

    if (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE || p->state == ROUTE_CLEARING)
        refresh_distance(p, d, now);

    if (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE) {
#if GRAY_CHANNEL_COUNT == 16U
        if (start_corner(p) || step_is_line_arc(s) ||
            route_is_grid_entry(p) || (s->action == CUSTOM_TURN && fabsf(s->angle_deg)==150.0f))
            survey_axis(p, &o, d, h);
#endif
        if (s->action == INS_EXIT) {
            float distance = d - p->origin_cm;
            if (LINE_LOSS_STOP_ACTIVE &&
                (distance >= POSE_BOUNDED_LOSS_CM ||
                 (uint32_t)(now - p->segment_ms) >= POSE_BOUNDED_LOSS_MS)) {
                fail(p, ROUTE_FAILURE_EXIT_LOST);
                return;
            }
            /* 起点到角时前探头可能已经越过 U 口。仅确认车身回正，
             * 保留离弯标志给下一行独立检测缺口。 */
            if (p->index == 1U && p->steps[0].corner_arc_enabled) {
                if (!adjacent || distance < s->segment_length_cm ||
                    fabsf(h - p->line_exit_heading_rad) > POST_TURN_ALIGNED_HEADING_RAD)
                    p->exit_count = 0;
                else if (++p->exit_count >= LINE_CONFIRM_SAMPLES) {
                    p->clear_cm = d;
                    anchor_next_segment(p, d, now);
                    complete_clear(p, d, h, now);
                    p->post_turn_slow = true;
                }
                return;
            }
            bool lane_width = o.white_count >= 2U &&
                              o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH;
#if GRAY_IGNORE_S9 && GRAY_CHANNEL_COUNT == 16U
            /* S8+S9 或 S9+S10 的窄线会只剩受损通道旁边的一路。 */
            bool beside_s9 = o.line_mask == (1U << 8) || o.line_mask == (1U << 10);
            lane_width |= beside_s9;
            if (beside_s9 && !(p->triangle_lane_mask & o.line_mask)) p->exit_count = 0;
            p->triangle_lane_mask = o.line_mask;
#endif
            bool clear = distance >= s->segment_length_cm && adjacent &&
                         route_narrow(&o) && !route_has_branch(&o) && lane_width &&
                         fabsf(h - p->line_exit_heading_rad) <= ROUTE_WAYPOINT_EXIT_ANGLE_RAD;
            if (!clear) p->exit_count = 0;
            else if (++p->exit_count >= LINE_CONFIRM_SAMPLES) {
                p->entry_heading = p->line_exit_heading_rad;
                p->line_exit_confirmed = true;
                enter_clear(p, d, now);
                anchor_next_segment(p, d, now);
            }
            return;
        }
        bool straight_push = route_is_ins_straight_push(p);
        if (straight_push || route_is_ins_hexagon_arc(p)) {
            float progress = d - p->origin_cm;
            /* 末弧按入口法向投影触发，沿途灰度只记入黑匣子。 */
            if (straight_push || (p->return_axis_valid && fabsf(s->angle_deg) == 60.0f)) {
                if (progress >= 0 && progress < sizeof p->ins_mask_by_cm / sizeof p->ins_mask_by_cm[0])
                    p->ins_mask_by_cm[(unsigned)progress] |= o.line_mask;
                if (p->return_axis_valid)
                    p->return_pos = return_projection_cm(p);
                float limit = s->segment_length_cm;
#if !ESC_ENABLED
                /* 外扩时提前收尾。短接线不参与判定，投影不足时保留原外扩兜底。 */
                if (p->return_axis_valid) {
                    float gain = p->return_pos >= EIGHT_LINK_MIN_PROJ_CM ? EIGHT_LINK_LEAD_GAIN : EIGHT_LINK_BASE_GAIN;
                    limit = fmaxf(EIGHT_LINK_MIN_CM, limit - gain * p->return_lead_cm);
                }
#endif
                if (progress < limit && (!p->return_axis_valid || progress < EIGHT_RETURN_MIN_CM - p->return_cut_cm ||
                    p->return_pos < EIGHT_RETURN_PROJECTION_CM - p->return_lead_cm -
                                    EIGHT_TIGHT_ADVANCE_GAIN * p->return_cut_cm)) return;
                p->ins_trigger_progress_cm = progress;
                p->ins_trigger_mask = o.line_mask;
                p->ins_trigger_by_distance = true;
            } else if (progress < s->segment_length_cm) {
                p->candidate_count = 0;
                p->state = ROUTE_FOLLOW;
                return;
            }
            p->last_confirmed_kind = JUNCTION_EVIDENCE_INS;
            if (p->junctions_seen < UINT16_MAX) ++p->junctions_seen;
            p->passing_junction = false;
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
            p->search_pending = false;
            p->entry_cm = d;
            p->entry_heading = h;
            if (!entry_speed_ready(p)) {
                p->state = ROUTE_BRAKING;
                p->phase_ms = now;
                return;
            }
            accept_target(p, d, h, now);
            return;
        }
        if (step_is_line_arc(s)) {
            /* 跨 U 后先巡直线。门禁后连续窄带确认，切换到局部航向保持，不等分叉。 */
            float progress = d - p->origin_cm;
            if (AUTO_STOP_ENABLED && (progress > s->segment_length_cm || now - p->segment_ms >= POSE_BOUNDED_LOSS_MS)) {
                fail(p, ROUTE_FAILURE_WINDOW);
                return;
            }
            float confirm_cm = JUNCTION_CONFIRM_DISTANCE_CM;
            bool lane = route_narrow(&o) && o.white_count >= 2U &&
                        o.white_count <= (GRAY_CHANNEL_COUNT == 16U ? 5U : 3U) &&
                        fabsf(o.position) <= 3.5f;
#if GRAY_CHANNEL_COUNT == 16U
            /* 单路漏白形成紧邻中心的 3/4 窄带，只可用于直线接管。 */
            lane |= triangle_split_lane(&o);
#if GRAY_IGNORE_S9
            /* 屏蔽 S9 后，跨 S8/S9 的中心线可能仅剩 S8。单路独立计距。 */
            if (o.line_mask == (1U << 8)) {
                lane = route_narrow(&o);
                confirm_cm = 1.0f;
                if (p->triangle_lane_mask != o.line_mask) p->candidate_count = 0;
            }
#endif
#endif
            if (!route_target_ready(p, d, true) || !adjacent || !lane) {
                p->candidate_count = 0;
                return;
            }
            if (!(o.line_mask & p->triangle_lane_mask)) p->candidate_count = 0;
            p->triangle_lane_mask = o.line_mask;
            if (!p->candidate_count) p->approach_center_cm = d;
            if (p->candidate_count < LINE_CONFIRM_SAMPLES) ++p->candidate_count;
            if (p->candidate_count < LINE_CONFIRM_SAMPLES ||
                d - p->approach_center_cm < confirm_cm) return;
            /* U 入口到 X 共 60+88.4 cm，探头约提前 4 cm 扫到斜边。
             * 上一步的 entry_cm 保留了缺口入口里程，避免晚捕线推迟起弧。 */
            if (AUTO_STOP_ENABLED && (p->origin_cm - p->entry_cm < p->steps[p->index - 1U].turn_approach_cm ||
                d >= p->entry_cm + TRIANGLE_X_FROM_GAP_CM)) {
                fail(p, ROUTE_FAILURE_WINDOW);
                return;
            }
            p->triangle_x_cm = p->entry_cm + TRIANGLE_X_FROM_GAP_CM;
#if GRAY_CHANNEL_COUNT == 16U && !ESC_ENABLED
            /* 关扇制动滑行会使轮计短于实际位移。用 U 后捕线点约束 X 的
             * 最晚估计（60 cm 缺口加 2 cm 捕线余量），按差值的 1.5 倍提前，最多 5 cm。 */
            float shortfall = 62.0f - (p->origin_cm - p->entry_cm);
            if (shortfall > 0) p->triangle_x_cm -= fminf(1.5f * shortfall, 5.0f);
#endif
            p->triangle_x_corrected = false;
            p->entry_cm = d;
            p->entry_heading = h;
            p->phase_ms = now;
            if (!entry_speed_ready(p)) p->state = ROUTE_BRAKING;
            else accept_target(p, d, h, now);
            return;
        }
        int keep_dir = route_side_dash_keep_dir(p);
        bool narrow = route_narrow(&o);
#if GRAY_CHANNEL_COUNT == 16U
        bool first_lane = p->index && !p->steps[p->index - 1U].angle_deg &&
                          s->corner_arc_enabled == ROUTE_ARC_FROM_EXIT;
        if (keep_dir) {
            /* 并线中间漏一路（如 0x00F7）也能选出四路质心，但不是
             * 首弯前的独立实线。巡线仍可选边，导航只记单区来线。 */
            narrow = (!first_lane || o.region_count == 1U) && route_keep_lane(&o, keep_dir);
            if (narrow && fabsf(o.position) <= 3.5f && o.position * keep_dir >= -JUNCTION_CENTER_LIMIT)
                survey_axis(p, &o, d, h);
        }
        if (narrow) {
            p->capture_line_seen = true;
            if (s->corner_arc_enabled && o.white_count>=2 && (o.white_count<=4 || keep_dir) &&
                fabsf(o.position)<5.2f && p->state==ROUTE_FOLLOW) {
                p->grid_angle = h-p->line_exit_heading_rad;
                p->grid_position = o.position;
            }
        }
#else
        if (narrow || (keep_dir != 0 && o.kind != GRAY_NONE && o.line_mask != GRAY_MASK_ACTIVE))
            p->capture_line_seen = true;
#endif
        bool center = narrow && fabsf(o.position) <= JUNCTION_CENTER_LIMIT;
        if (p->post_turn_slow) {
            if (p->state == ROUTE_FOLLOW && p->bar_hold_state == ROUTE_BAR_HOLD_NONE) {
                float ref_h = p->line_exit_heading_rad;
                if (adjacent && route_centered(&o) &&
                    (d - p->origin_cm >= 30.0f ||
                     fabsf(fast_wrap_rad(ref_h - h)) <= POST_TURN_ALIGNED_HEADING_RAD)) {
                    if (++p->post_turn_samples >= LINE_CONFIRM_SAMPLES) {
                        p->post_turn_slow = false;
                        p->arc_just_exited = p->arc_anchor_valid = false;
                    }
                } else {
                    p->post_turn_samples = 0;
                }
            } else {
                p->post_turn_samples = 0;
            }
        }
        if (route_is_stop_sprint(p)) {
            /* 仅末圈冲刺段允许全丢线停车。总线故障由上层标为歧义。 */
            if (o.kind != GRAY_NONE || o.line_mask != 0U || !adjacent) {
                p->candidate_count = 0;
                p->state = ROUTE_FOLLOW;
                return;
            }
            if (p->state == ROUTE_FOLLOW) {
                p->state = ROUTE_CANDIDATE;
                p->entry_cm = d;
                p->candidate_count = 0;
            }
            if (p->candidate_count < LINE_CONFIRM_SAMPLES) ++p->candidate_count;
            if (p->candidate_count >= LINE_CONFIRM_SAMPLES && d - p->entry_cm >= s->turn_approach_cm) {
                p->sprint_loss_confirmed = true;
                if ((p->capture_line_seen || p->have_approach_center) &&
                    route_target_ready(p, p->entry_cm, true))
                    accept_target(p, d, h, now);
            }
            return;
        }
        if (adjacent && narrow && o.white_count <= JUNCTION_EDGE_MAX_WIDTH && !center &&
            p->previous_line_valid && (p->previous_line_mask & o.line_mask) &&
            fabsf(o.position - p->previous_line_position) <= JUNCTION_SMOOTH_POSITION_STEP &&
            fabsf(o.position) > fabsf(p->previous_line_position))
            p->smooth_edge_sides |= o.position < 0.0f ? 1U : 2U;
#if GRAY_CHANNEL_COUNT == 16U && ROUTE_SCHEME_SELECT == 8
        uint16_t previous_mask = p->previous_line_mask;
#endif
        p->previous_line_valid = adjacent && narrow && o.white_count <= JUNCTION_EDGE_MAX_WIDTH;
        p->previous_line_mask = o.line_mask;
        p->previous_line_position = o.position;
        if (center) {
            if (!adjacent) p->approach_center_count = 0;
            if (p->approach_center_count < LINE_CONFIRM_SAMPLES) ++p->approach_center_count;
            if (p->approach_center_count >= LINE_CONFIRM_SAMPLES) {
                p->have_approach_center = true;
                p->approach_center_ms = now;
                p->approach_center_cm = d;
                if (keep_dir || fabsf(o.position) <= POST_TURN_CENTER_LIMIT || !p->have_approach_center_heading)
                    p->approach_center_heading_rad = h;
                p->have_approach_center_heading = true;
                p->smooth_edge_sides = 0;
            }
        } else {
            p->approach_center_count = 0;
        }
        bool recent_heading = p->have_approach_center_heading &&
                              recent_approach(p, d, now, APPROACH_HEADING_MEMORY_CM);
        bool early_arm = false;
        bool recent_center = p->have_approach_center &&
                             recent_approach(p, d, now, JUNCTION_CENTER_MEMORY_CM);
        bool gate_ready = route_target_ready(p, d, true);
        /* 探头看到的是斜边首端的 45°，执行角仍取表内的 90°。 */
        bool start_bend = start_corner(p);
        float bend_angle = start_bend ? 45.0f : (s->action == CUSTOM_TURN ? fabsf(s->angle_deg) : 0.0f);
#if ROUTE_NO_EARLY_STRAIGHT_GATE
        /* 禁止在非路口即纯直线上提前打开转向门禁：
         * 16 路下单条直线/斜摆仅 1~5 路，真实直角/十字必 >=6 路或跨区/全白；
         * 纯直线上（未到段距且无明确路口宽度/多区特征）禁止开闸与放行候选。 */
        uint8_t straight_max_bits = (GRAY_CHANNEL_COUNT == 16U) ? 5U : 3U;
        bool pure_straight_obs = (o.region_count == 1U && o.white_count <= straight_max_bits &&
                                  o.line_mask != GRAY_MASK_ACTIVE);
        bool custom_non_bend = (s->action == CUSTOM_TURN) &&
                               (bend_angle >= 90.0f || bend_angle < 15.0f);
        if (gate_ready && s->segment_length_cm > 0.0f && pure_straight_obs &&
            (((s->action == LEFT || s->action == RIGHT) || custom_non_bend) ||
             (s->action == CUSTOM_TURN && fabsf(o.position) <= JUNCTION_CENTER_LIMIT &&
              d - p->origin_cm < s->segment_length_cm - GRAY_FORWARD_OFFSET_CM))) {
            gate_ready = false;
        }
#endif
        bool target_wide_history =
            gate_ready && o.white_count >= GRAY_HISTORY_WIDE_MIN_BITS &&
            ((o.region_count == 1U &&
              ((o.line_mask & GRAY_CENTER_MASK) != 0U || branch_sides(o.line_mask) != 0U)) ||
             (o.region_count == 2U && (o.line_mask & GRAY_CENTER_MASK) != 0U) ||
             (GRAY_CHANNEL_COUNT == 16U && o.region_count >= 2U && o.white_count >= 8U &&
              (o.line_mask & GRAY_CENTER_MASK) != 0U && branch_sides(o.line_mask) != 0U));
        bool history = (p->state == ROUTE_CANDIDATE && d >= p->entry_cm) || recent_center ||
                       o.line_mask == GRAY_MASK_ACTIVE || target_wide_history;
        if (((p->index > 0U && p->steps[p->index - 1U].action == HEXAGON) || s->action == HEXAGON) &&
            gate_ready && o.white_count >= GRAY_PASS_BRANCH_MIN_WIDTH) {
            history = true;
            p->smooth_edge_sides = 0;
        }
        uint8_t sides = 0;
        JunctionEvidence kind = junction_shape(&o, &sides);
#if ROUTE_NO_EARLY_STRAIGHT_GATE
        if ((s->action == LEFT || s->action == RIGHT || s->action == CUSTOM_TURN) &&
            s->segment_length_cm > 0.0f && pure_straight_obs) {
            kind = JUNCTION_EVIDENCE_NONE;
            sides = 0;
        }
#endif
#if GRAY_CHANNEL_COUNT == 16U
        if (gate_ready && o.region_count >= 2U && o.white_count >= 8U &&
            (o.line_mask & GRAY_CENTER_MASK) != 0U) {
            /* 16 路十字/T 口若个别通道因反光/褶皱临界跌落拆成 2~3 区（总白路仍 >=8 路、含中心 4 路）：
             * 双侧外区均亮（十字交叉）或单路裂口（!has_wide_gap16）保持强中心分支判定；
             * 单侧带 >=2 路蓝底间隙（直道旁平行虚线）不误提为路口。 */
            uint8_t outer = branch_sides(o.line_mask);
            if (outer != 0U && ((keep_dir == 0 && outer == 3U) || !has_wide_gap16(o.line_mask))) {
                kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
                sides = outer;
            }
        }
        /* KEEP 行在下方统一核验转向侧，允许真实 L 角与另一侧虚线同时出现。 */
        if (!keep_dir && (s->action == LEFT || s->action == RIGHT) &&
            kind == JUNCTION_EVIDENCE_SEPARATED && has_wide_gap16(o.line_mask)) {
            kind = JUNCTION_EVIDENCE_NONE;
            sides = 0;
        }
#endif
        bool fork_ready = route_action_is_fork(s->action) && gate_ready;
        bool bend_gate = s->action == CUSTOM_TURN && s->segment_length_cm > 0.0f &&
                         bend_angle >= 15.0f && bend_angle < 90.0f &&
                         gate_ready;
        /* 仅 >=60° 尖锐折角（如 72° 环岛 L5）放宽偏位至 2.0 并启用尖端脱线触发；
         * 45° 折弯（如起点第 0 步）保持 3.0 偏位门槛，且非圆弧 45° 须待探头到达弯点
         *（d - origin >= segment_length - GRAY_FORWARD_OFFSET_CM）后才允许 bend_deflected，
         * 避免直道提前 23 cm 门禁区内轻微偏线误触发转弯。 */
        float bend_pos_thresh = (bend_angle >= 60.0f) ? 2.0f : 3.0f;
        bool past_probe = d - p->origin_cm >= s->segment_length_cm - GRAY_FORWARD_OFFSET_CM;
        bool bend_deflected_dist_ok = past_probe || s->corner_arc_enabled || bend_angle >= 60.0f;
        bool bend_deflected = bend_gate && bend_deflected_dist_ok &&
                              o.kind == GRAY_VALID && o.region_count == 1U &&
                              o.white_count >= 1U &&
                              ((s->angle_deg > 0.0f && o.position >= bend_pos_thresh &&
                                (o.line_mask & GRAY_LEFT_OUTER_MASK) == 0U) ||
                               (s->angle_deg < 0.0f && o.position <= -bend_pos_thresh &&
                                (o.line_mask & GRAY_RIGHT_OUTER_MASK) == 0U));
        /* 斜锐折角（60°<=|angle|<90°，如环岛 L5 72°，无论枢轴还是滚动圆弧）无直行续线，
         * 高速越过尖角可能直接进入 GRAY_NONE；只要本段见过有效窄线且到达段距门禁后脱线即立即触发转向，
         * 既防落入 LINE_GAP_HOLD 冲出，又杜绝全程无线时的盲转。 */
        bool gap_line_seen = o.kind == GRAY_NONE && past_probe &&
                             (p->capture_line_seen || p->have_approach_center ||
                              (s->action == STRAIGHT && s->turn_approach_cm >= 20.0f && p->post_turn_slow) ||
                              (p->state == ROUTE_CANDIDATE && d >= p->entry_cm));
        bool bend_line_end = bend_gate && bend_angle >= 60.0f && bend_angle < 90.0f && gap_line_seen;
        bool straight_gap_entry = s->action == STRAIGHT && s->segment_length_cm > 0.0f &&
                                  gate_ready && gap_line_seen;
        bool keep_line_end = keep_dir != 0 && gate_ready && gap_line_seen;
#if GRAY_CHANNEL_COUNT == 16U
        /* 只剩虚线或很早以前见过一次白点，都不能作为直边尽头的依据。 */
        bool grid_entry = bend_gate && route_is_grid_entry(p);
        bool close_approach = (keep_dir || grid_entry) && recent_heading;
        keep_line_end = keep_line_end && close_approach;
        /* Y 尖端短暂漏采后，两臂已经分离。只在探头中心到位且近期有直线时
         * 接受左右外侧各 >=3 路的双区，仍走后续连续帧和位移确认。 */
        if (grid_entry && past_probe && close_approach && o.region_count == 2U &&
            branch_sides(o.line_mask) == 3U) {
            history = true;
            kind = JUNCTION_EVIDENCE_SEPARATED;
            sides = 3U;
        }
#endif
        if (straight_gap_entry || keep_line_end ||
            (((bend_deflected && (start_bend || !s->corner_arc_enabled || bend_angle >= 60.0f)) ||
              bend_line_end) &&
             past_probe))
            history = true;
        bool sharp_fork_ready = s->action == CUSTOM_TURN && bend_angle > 90.0f &&
                                bend_angle < 175.0f && gate_ready;
#if GRAY_CHANNEL_COUNT != 16U
        if (gate_ready && bend_angle==150.0f && p->capture_line_seen && o.region_count==2 &&
            d - p->origin_cm >= (s->segment_length_cm - 7.0f) && (o.line_mask & GRAY_LEFT_OUTER_MASK) &&
            (o.line_mask & GRAY_RIGHT_OUTER_MASK) && o.white_count >= 5U) history=true;
#endif
        if ((fork_ready || sharp_fork_ready) && kind == JUNCTION_EVIDENCE_NONE) {
            if (o.region_count == 2U && o.white_count >= 2U) {
                /* 对称 Y 型分叉或大锐角分叉折返（如 0x66 / 0x42）：门禁到达后接受无中心路双区域证据。 */
                kind = JUNCTION_EVIDENCE_SEPARATED;
                sides = 3U;
            } else if (fork_ready && o.region_count == 1U && o.white_count >= GRAY_FORK_WIDE_MIN_BITS) {
                /* 斜向分叉合流加宽带：在分叉门禁到达后即可作为候选触发。 */
                kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
                sides = (uint8_t)((o.line_mask & GRAY_LEFT_HALF_MASK) ? 1U : 0U) |
                        (uint8_t)((o.line_mask & GRAY_RIGHT_HALF_MASK) ? 2U : 0U);
                if (!sides) sides = 3U;
            }
        } else if ((bend_deflected || bend_line_end) && kind == JUNCTION_EVIDENCE_NONE) {
            /* 浅角纯折弯或锐角顶点脱线（15°~90° CUSTOM_TURN 无支线）：按目标方向作为折弯候选。 */
            kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
            sides = s->angle_deg > 0.0f ? 2U : 1U;
        } else if (straight_gap_entry && kind == JUNCTION_EVIDENCE_NONE) {
            /* 直行跨缺口（如 U 型阶梯 60 cm 空白区）：高速越过起点折角直接进入 GRAY_NONE 时立即触发直行保持。 */
            kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
            sides = 3U;
#if GRAY_CHANNEL_COUNT != 16U
        } else if (keep_line_end && kind == JUNCTION_EVIDENCE_NONE) {
            kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
            sides = (s->action == LEFT) ? 1U : 2U;
#endif
        } else if ((s->action == LEFT || s->action == RIGHT) && gate_ready &&
                   s->segment_length_cm <= 60.0f &&
                   kind == JUNCTION_EVIDENCE_NONE && o.region_count == 1U &&
                   o.white_count >= GRAY_JUNCTION_MIN_BITS &&
                   o.white_count > JUNCTION_EDGE_MAX_WIDTH) {
            /* 九宫格等短段 90° 枢轴后小车微偏心进路口时，外侧目标分支可能未触及中心 4 路；
             * 门禁已开且单区宽度明显超单线宽时，按目标同侧强分支放行，避免漏检。 */
            uint8_t outer = branch_sides(o.line_mask);
            if ((s->action == LEFT && (outer & 1U)) || (s->action == RIGHT && (outer & 2U))) {
                kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
                sides = outer;
            }
        }
#if GRAY_CHANNEL_COUNT == 16U
#if ROUTE_SCHEME_SELECT == 8
        if (p->index == 19U && p->pose_mode && grid_branch(p, p->index) == 1U) {
            /* 本格漏口不能借用 40 cm 后的 7 号格顶角。 */
            if (d - p->origin_cm > s->segment_length_cm + GRAY_SENSOR_HALF_SPAN_CM) {
                fail(p, ROUTE_FAILURE_WINDOW);
                return;
            }
            /* 偏心扫到完整左外六路后，下一帧中间掉一路仍可续证。
             * 单独五路不能起候选，继续检查相邻采样和位移。 */
            bool fading = p->state == ROUTE_CANDIDATE && previous_mask == GRAY_LEFT_OUTER_MASK &&
                          o.region_count == 2U && o.white_count == 5U &&
                          !(o.line_mask & ~GRAY_LEFT_OUTER_MASK);
            if (gate_ready && (grid_468_split_left(p->index, &o) || fading)) {
                kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
                sides = 1U;
            }
        }
#endif
        /* 直线单路掉点不构成 U0。S9 漏采时真分叉会分成三区，
         * 探头到位且已见来线时，用独立转向侧斜臂恢复分叉证据。 */
        /* 47 cm 起按原表减速。实车在 47.35 cm 读到 0xFD07，
         * U0 窗口前任何形状都不积累候选，包括单区宽带。 */
        if (bend_angle == 150.0f && d - p->origin_cm < EIGHT_FORK_MIN_CM)
            kind = JUNCTION_EVIDENCE_NONE;
        else if (bend_angle == 150.0f && o.region_count >= 2U) {
            if (o.white_count < GRAY_JUNCTION_MIN_BITS) kind = JUNCTION_EVIDENCE_NONE;
            if (gate_ready && past_probe && p->capture_line_seen && o.region_count <= 3U &&
                has_wide_gap16(o.line_mask) &&
                popcount16(o.line_mask & (s->angle_deg > 0 ? GRAY_RIGHT_OUTER_MASK : GRAY_LEFT_OUTER_MASK)) >= 2U) {
                history = true;
                kind = JUNCTION_EVIDENCE_SEPARATED;
                sides = 3U;
            }
        }
        if (keep_dir) {
            float remaining = s->segment_length_cm - (d - p->origin_cm);
            bool left = s->action == LEFT;
            uint16_t outer = left ? GRAY_LEFT_OUTER_MASK : GRAY_RIGHT_OUTER_MASK;
            uint16_t edge = left ? 0x0003U : 0xC000U;
            bool across = (keep_dir < 0) == left;
            /* 只允许有效的上一弯出口建立里程基准。三条边各有自己的起转上限。
             * 第一边的强横臂可提前校正滑移。第二、三边到上限前沿用下面的灰度门禁。 */
            float limit = first_lane ? DASH_INS_TRIGGER_CM :
                          (across ? DASH_INS_MIDDLE_CM : DASH_INS_LAST_CM);
            float past = d - p->origin_cm - limit;
#if BLACKBOX_LOG_ENABLED
            if (p->dash_ins_armed && d >= p->origin_cm && d - p->origin_cm < 128.0f) {
                unsigned slot = first_lane ? 0U : (across ? 1U : 2U);
                p->dash_mask_by_cm[slot][(unsigned)(d - p->origin_cm)] |= o.line_mask;
            }
#endif
            /* 末弯横臂可能在 117 cm 前已扫完。门禁后连续无线时，
             * 以离口里程和航向确认，不依赖已经过期的中心线记忆。 */
            bool due = past >= 0.0f || (!first_lane && !across && o.kind == GRAY_NONE &&
                                         d - p->origin_cm >= DASH_INS_LAST_MIN_CM);
            /* 末弯实车横臂有单路掉点。要求中心两路及转向侧外六路
             * 同亮，排除平行虚线、全排和单独失线。 */
            bool last_arm_early = !first_lane && !across && gate_ready &&
                                  d - p->origin_cm >= DASH_LAST_ARM_CM &&
                                  !past_probe &&
                                  (o.line_mask & (outer | GRAY_CENTER_INNER_MASK)) == (outer | GRAY_CENTER_INNER_MASK) &&
                                  o.white_count <= 10U;
            if (p->dash_ins_armed && (first_lane || due || last_arm_early)) {
                if (AUTO_STOP_ENABLED && past > DASH_INS_WINDOW_CM) {
                    fail(p, ROUTE_FAILURE_WINDOW);
                    return;
                }
                /* 里程兜底与横臂授权独立，二者共用姿态和总线判据。 */
                early_arm = last_arm_early || (first_lane && d - p->origin_cm < DASH_FIRST_NORMAL_CM);
                bool arm = gate_ready && dash_first_arm(&o, outer, early_arm, recent_center,
                                                        p->candidate_count != 0);
                history = (due || arm || last_arm_early) && p->pose_mode &&
                          fabsf(h - p->line_exit_heading_rad) <= DASH_EXIT_MAX_RAD &&
                          (o.kind != GRAY_AMBIGUOUS || o.line_mask != 0U);
                kind = history ? JUNCTION_EVIDENCE_INS : JUNCTION_EVIDENCE_NONE;
                sides = left ? 1U : 2U;
            } else {
                /* 普通 KEEP 或未建立惯导原点时仍要等探头到位。第一条边后面紧邻
                 * 终点直道。漏口时不允许沿原方向继续搜到下一条横线。 */
                if (first_lane && d - p->origin_cm > DASH_FIRST_UNARMED_MAX_CM) {
                    fail(p, ROUTE_FAILURE_WINDOW);
                    return;
                }
                unsigned arm_bits = popcount16(o.line_mask & outer);
                bool branch = kind != JUNCTION_EVIDENCE_NONE && (o.line_mask & edge) &&
                              arm_bits >= GRAY_BRANCH_MIN_OUTER_BITS;
                /* 首段最后一截虚线可同实线并成半排。等轮轴距段末不超过
                 * 一个弯道半径才采用这种横臂。真断线和全排仍按探头门禁。 */
                bool first_tip = first_lane && remaining <= route_step_arc_radius_cm(s);
                bool end_edge = o.line_mask == outer &&
                                (close_approach || (first_tip && p->have_approach_center &&
                                                    recent_approach(p, d, now, GRAY_FORWARD_OFFSET_CM)));
                /* 首弯朝虚线一侧转。真实横臂可能宽过半排，或反光漏掉一路。
                 * 要求至少 7 路、外六路至少 5 路、最多单路裂口。分离的平行
                 * 虚线不算横臂。末弯的同侧并线更长，仅在段末接受完整横臂。 */
                bool first_arm = first_tip && o.white_count >= GRAY_JUNCTION_WIDE_MIN_BITS &&
                                 arm_bits >= 5U && o.region_count <= 2U && !has_wide_gap16(o.line_mask);
                bool last_arm = !across && close_approach && remaining <= GRAY_SENSOR_HALF_SPAN_CM &&
                                o.region_count == 1U && (o.line_mask & outer) == outer &&
                                o.white_count >= 7U && o.white_count <= 10U;
                if (p->dash_ins_armed && !across && !first_lane && d - p->origin_cm < DASH_INS_LAST_MIN_CM)
                    past_probe = false;
                if (gate_ready && past_probe &&
                    (keep_line_end || o.line_mask == GRAY_MASK_ACTIVE || (across && branch) ||
                     ((across || first_lane) && end_edge) || first_arm || last_arm)) {
                    kind = JUNCTION_EVIDENCE_CENTER_BRANCH;
                    sides = left ? 1U : 2U;
                } else {
                    kind = JUNCTION_EVIDENCE_NONE;
                    sides = 0;
                }
            }
        } else if (gate_ready && (s->action == LEFT || s->action == RIGHT) &&
                   kind != JUNCTION_EVIDENCE_NONE &&
                   ((s->action == LEFT && (sides & 1U) == 0U) ||
                    (s->action == RIGHT && (sides & 2U) == 0U))) {
            /* 16 路门禁开启后，纯反侧单边证据（如 A 赛道右侧虚线 / B 赛道左侧虚线）不可能是目标 90° 转向角。 */
            kind = JUNCTION_EVIDENCE_NONE;
            sides = 0;
        }
#endif
        if (start_bend && (!past_probe || !gate_ready || !(sides & (s->angle_deg > 0 ? 2U : 1U))))
            kind = JUNCTION_EVIDENCE_NONE;
        bool smooth = !(fork_ready || bend_gate || straight_gap_entry || keep_line_end) &&
                      (kind == JUNCTION_EVIDENCE_EDGE ||
                       (kind == JUNCTION_EVIDENCE_CENTER_BRANCH && o.white_count <= JUNCTION_EDGE_MAX_WIDTH)) &&
                      (sides & p->smooth_edge_sides);
        bool shape = history && kind != JUNCTION_EVIDENCE_NONE && !smooth;
        if (!shape || !adjacent) {
            p->candidate_reject = !adjacent ? JUNCTION_REJECT_SAMPLE_GAP
                                  : smooth  ? JUNCTION_REJECT_SMOOTH_EDGE
                                  : !history ? JUNCTION_REJECT_HISTORY
                                             : JUNCTION_REJECT_SHAPE;
            unbind_bar_hold(p);
            if (smooth) ++p->smooth_edge_rejections;
            p->candidate_count = 0;
            p->candidate_separated = false;
            p->candidate_kind = JUNCTION_EVIDENCE_NONE;
            p->candidate_sides = 0;
            p->state = ROUTE_FOLLOW;
            return;
        }
        p->candidate_reject = JUNCTION_REJECT_NONE;
        if (p->state == ROUTE_CANDIDATE && !(p->candidate_sides & sides)) {
            unbind_bar_hold(p);
            ++p->candidate_restarts;
            p->candidate_reject = JUNCTION_REJECT_SIDE_CHANGE;
            p->candidate_count = 0;
            p->candidate_separated = false;
            p->state = ROUTE_FOLLOW;
            p->candidate_kind = JUNCTION_EVIDENCE_NONE;
            p->candidate_sides = 0;
            if (!recent_center) return;
        }
        bool same_sides = p->state == ROUTE_CANDIDATE && p->candidate_sides == sides;
        if (p->state == ROUTE_FOLLOW) {
            p->state = ROUTE_CANDIDATE;
            p->phase_ms = now;
            p->entry_cm = d;
            p->entry_heading = h;
            p->candidate_count = 0;
            p->candidate_kind = kind;
            p->candidate_sides = sides;
        } else {
            p->candidate_sides &= sides;
            if (kind != JUNCTION_EVIDENCE_CENTER_BRANCH) p->candidate_kind = kind;
        }
        if ((uint32_t)(now - p->phase_ms) >= JUNCTION_CONFIRM_TIMEOUT_MS &&
            (AUTO_STOP_ENABLED || !route_ins_active(p, p->state))) {
            fail(p, ROUTE_FAILURE_CONFIRM_TIMEOUT);
            return;
        }
        bool weak = p->candidate_kind != JUNCTION_EVIDENCE_CENTER_BRANCH && !p->candidate_separated;
        bool early = kind == JUNCTION_EVIDENCE_INS || fork_ready || bend_gate || straight_gap_entry || keep_line_end ||
                     (s->action == STRAIGHT && gate_ready &&
                      p->candidate_kind == JUNCTION_EVIDENCE_CENTER_BRANCH) ||
                     (same_sides && p->candidate_kind == JUNCTION_EVIDENCE_CENTER_BRANCH &&
                      route_target_ready(p, d, true) &&
                      ((s->action == LEFT && sides == 1U) || (s->action == RIGHT && sides == 2U) ||
                       (GRAY_CHANNEL_COUNT == 16U && (s->action == LEFT || s->action == RIGHT) &&
                        sides == 3U && o.white_count >= 10U)));
        /* 早到横臂使用完整的四帧确认，避免把短促的虚线并线当作弯口。 */
        if (early_arm) early = false;
        unsigned samples = early ? JUNCTION_EARLY_CONFIRM_SAMPLES
                                 : (weak ? JUNCTION_EDGE_CONFIRM_SAMPLES : JUNCTION_CONFIRM_SAMPLES);
        float distance = early ? JUNCTION_EARLY_CONFIRM_CM
                               : (weak ? JUNCTION_EDGE_CONFIRM_CM : JUNCTION_CONFIRM_DISTANCE_CM);
        if (p->candidate_count < samples) ++p->candidate_count;
        if (p->candidate_count < samples || d - p->entry_cm < distance) return;
        p->last_confirmed_kind = p->candidate_kind;
        if (p->junctions_seen < UINT16_MAX) ++p->junctions_seen;
        p->passing_junction = !route_target_ready(p, d, false) && !bar_marks_corner(p);
        if (p->passing_junction) unbind_bar_hold(p);
        else if (p->bar_hold_state == ROUTE_BAR_HOLD_PENDING && p->bar_hold_index == p->index)
            p->bar_hold_state = ROUTE_BAR_HOLD_TARGET;
        else if (p->bar_hold_state != ROUTE_BAR_HOLD_TARGET)
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        p->search_pending = false;
        if (p->passing_junction) {
            begin_action(p, d, h, now);
            enter_clear(p, d, now);
            return;
        }
        float raw_confirm_h = (!s->corner_arc_enabled && bend_angle > 90.0f) ? p->entry_heading : h;
        float confirm_h = raw_confirm_h;
#if GRAY_CHANNEL_COUNT == 16U
        /* 只在节点已确认后修正小幅航偏，原始角与轮速仍用于诊断及制动。 */
        if (close_approach && fabsf(raw_confirm_h - p->approach_center_heading_rad) <=
                             POST_TURN_ALIGNED_HEADING_RAD)
            confirm_h = p->approach_center_heading_rad;
#endif
        /* 非圆弧 15°~90° 折弯（如起点 45° 倒角）：探头扫入斜边至 |pos|>=3 触发 bend_deflected 前，
         * LINE_TRACKING 外环已提前向弯内预转 ~5°~7°；锚定入弯前直道居中航向（或紧邻上一步出弯目标航向），
         * 避免预转角与设定转角重复累加导致过转。 */
        if (!s->corner_arc_enabled && s->action == CUSTOM_TURN &&
            bend_angle >= 15.0f && bend_angle < 90.0f) {
            float turn_sign = s->angle_deg > 0.0f ? 1.0f : -1.0f;
            if (recent_heading) {
                float pre_deflect = (raw_confirm_h - p->approach_center_heading_rad) * turn_sign;
                if (pre_deflect > 0.0f && pre_deflect <= 0.22f)
                    confirm_h = p->approach_center_heading_rad;
            } else if (!p->have_approach_center_heading && p->post_turn_slow &&
                       d >= p->origin_cm && (d - p->origin_cm) <= 25.0f) {
                float pre_deflect = (raw_confirm_h - p->line_exit_heading_rad) * turn_sign;
                if (pre_deflect >= -0.08f && pre_deflect <= 0.25f)
                    confirm_h = p->line_exit_heading_rad;
            }
        }
        /* 首圈小幅反偏时保留发车轴，优先使用下方的实测直线切向。 */
        if (start_bend && !p->completed_laps && p->pose_mode &&
            confirm_h * s->angle_deg < 0 && fabsf(confirm_h) <= 0.12f)
            confirm_h = 0.0f;
        float brake_h = confirm_h;
#if GRAY_CHANNEL_COUNT == 16U
        bool surveyed = p->survey_state == 2 && fabsf(h - p->survey_h) < 0.2f;
        if (surveyed) {
            confirm_h = p->survey_h;
            /* 屏蔽 S9 时起点窄线质心可能偏移，避免跨 U 放大切向误差。 */
            if (GRAY_MASK_DISABLED && start_bend && fabsf(h - confirm_h) > POST_TURN_ALIGNED_HEADING_RAD)
                confirm_h += 0.5f * (h - confirm_h);
        }
        /* 相接圆弧用上一出口轴消除入角瞬间的偏摆。长直边另用两个
         * 相距至少 30 cm 的实线点校正累计漂移，绝不据此授权路口。 */
        float axis_tol = (p->grid_angle == 0 && p->grid_position == 0) ? GRID_AXIS_TOL_RAD : 0.40f;
        if (!(keep_dir && surveyed) && p->index && p->pose_mode && fabsf(h - p->line_exit_heading_rad) <= axis_tol &&
            (s->arc_radius_cm == CORNER_ARC_GRID_RADIUS_CM || keep_dir ||
             (s->corner_arc_enabled && p->steps[p->index - 1U].corner_arc_enabled))) {
            bool inner = s->arc_radius_cm == CORNER_ARC_GRID_RADIUS_CM ||
                         p->steps[p->index - 1U].arc_radius_cm == CORNER_ARC_GRID_RADIUS_CM;
            float k = inner ? 0.25f : (keep_dir ? 0.75f : 0.45f);
            float z = (inner || keep_dir) ? 0.015f : 0.025f;
            float trim = k * p->grid_angle + z * p->grid_position;
            if (fabsf(p->grid_angle) > 0.21f) trim = 0;
            confirm_h = p->line_exit_heading_rad + fmaxf(-0.065f, fminf(0.065f, trim));
        }
        if (p->pose_mode && bend_angle == 150.0f && p->index + 3U < p->count &&
            step_is_ins_hexagon_arc(&p->steps[p->index + 1U]) &&
            step_is_ins_hexagon_arc(&p->steps[p->index + 2U]) &&
            step_is_ins_hexagon_arc(&p->steps[p->index + 3U]) &&
            fabsf(p->steps[p->index + 3U].angle_deg) == 60.0f) {
            /* 入口前两次实线观测同时提供法向和零点。确认时车轴可能仍在回线。 */
            if (!surveyed && fabsf(p->line_exit_heading_rad - raw_confirm_h) < 0.35f)
                confirm_h = p->line_exit_heading_rad;
            float sx, cx;
            fast_sincosf(confirm_h + p->start_heading_rad, &sx, &cx);
            float sign = s->angle_deg > 0 ? 1.0f : -1.0f;
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
            p->ins_trigger_by_distance = false;
            p->return_cut_cm = 0;
            p->return_stripe_seen = p->return_inner_path = false;
            p->return_axis_valid = true;
            p->return_line_visible = p->return_sweeping = false;
            p->return_scan_mask = 0;
            p->return_dx = -sx * sign;
            p->return_dy = cx * sign;
            p->return_d = p->return_dx * (surveyed ? p->survey_x : axle_x_cm) +
                          p->return_dy * (surveyed ? p->survey_y : axle_y_cm);
        }
#endif
        p->arc_confirm_valid = true;
        p->arc_confirm_cm = d;
        p->arc_confirm_heading_rad = confirm_h;
        p->arc_confirm_raw_heading_rad = raw_confirm_h;
        p->arc_confirm_x_cm = axle_x_cm;
        p->arc_confirm_y_cm = axle_y_cm;
        Action eff = route_current_action(p);
        if (eff != STRAIGHT && !route_action_is_fork(eff) && !entry_speed_ready(p)) {
            p->state = ROUTE_BRAKING;
            p->phase_ms = now;
            p->entry_cm = d;
            p->entry_heading = p->return_axis_valid ? confirm_h : brake_h;
            return;
        }
        accept_target(p, d, confirm_h, now);
        return;
    }

    if (p->state == ROUTE_BRAKING) {
        if (!AUTO_STOP_ENABLED && route_ins_active(p, p->state)) {
            accept_target(p, d, h, now);
            return;
        }
        if ((uint32_t)(now - p->phase_ms) >= JUNCTION_ENTRY_BRAKE_TIMEOUT_MS ||
            fabsf(d - p->entry_cm) > JUNCTION_ENTRY_BRAKE_MAX_CM ||
            fabsf(h - p->entry_heading) > JUNCTION_WRONG_WAY_RAD) {
            fail(p, ROUTE_FAILURE_ENTRY_SPEED);
            return;
        }
        if (entry_speed_ready(p) && (p->pose_mode || route_is_ins_straight_push(p) || o.line_mask != 0U))
            accept_target(p, d, h, now);
        return;
    }

    if (s->action == HEXAGON && !p->passing_junction && p->state == ROUTE_EXECUTING) {
        hexagon_update(p, &o, d, h, now, adjacent);
        return;
    }

    if (p->state == ROUTE_EXECUTING && p->turn_approaching) {
        if (AUTO_STOP_ENABLED && (uint32_t)(now - p->phase_ms) >= JUNCTION_APPROACH_TIMEOUT_MS) {
            fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
            return;
        }
        if (d - p->turn_approach_origin_cm < p->turn_approach_cm) return;
        p->turn_approaching = false;
        p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        p->phase_ms = now;
        p->entry_cm = d;
        reset_evidence(p, now);
    }

    Action action = route_current_action(p);
    bool is_fork = route_action_is_fork(action);
    bool is_turn = action != STRAIGHT && !is_fork;
    float signed_target = route_turn_target_rad(p);
    float sign = signed_target < 0.0f ? -1.0f : 1.0f;
    float turn = (h - p->entry_heading) * sign;
    float target = fabsf(signed_target);
    bool arc_row = is_turn && !p->passing_junction && route_uses_corner_arc(p);

    if (AUTO_STOP_ENABLED && is_turn && (turn < -JUNCTION_WRONG_WAY_RAD ||
                    turn > route_turn_threshold_rad(p, JUNCTION_TURN_MAX_RAD))) {
        fail(p, turn < 0.0f ? ROUTE_FAILURE_WRONG_WAY : ROUTE_FAILURE_TURN_LIMIT);
        return;
    }

    bool executing = p->state == ROUTE_EXECUTING;
    if (executing) {
        if ((AUTO_STOP_ENABLED || !route_ins_active(p, p->state)) &&
            (uint32_t)(now - p->phase_ms) >= route_action_timeout_ms(p)) {
            fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
            return;
        }
        if (is_fork) {
            if (d - p->entry_cm >= FORK_PASS_MAX_CM) {
                fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
                return;
            }
            bool exit = (d - p->entry_cm >= FORK_PASS_MIN_CM) && route_clear(p, &o);
            if (!exit || !adjacent) p->exit_count = 0;
            if (exit && p->exit_count < LINE_CONFIRM_SAMPLES) ++p->exit_count;
            if (p->exit_count >= LINE_CONFIRM_SAMPLES) {
                p->line_exit_confirmed = true;
                p->line_exit_heading_rad = h;
                enter_clear(p, d, now);
                if (!p->passing_junction) anchor_next_segment(p, d, now);
            }
            return;
        }
        if (action == STRAIGHT) {
            if (!p->passing_junction && o.kind == GRAY_NONE) {
                if (p->ins_gap_samples < LINE_CONFIRM_SAMPLES) ++p->ins_gap_samples;
            }
            if (!p->passing_junction && s->turn_approach_cm > 0.0f &&
                d - p->entry_cm < s->turn_approach_cm) {
                p->exit_count = 0;
                return;
            }
            bool exit = (!p->passing_junction &&
                         (p->ins_gap_samples >= LINE_CONFIRM_SAMPLES || s->turn_approach_cm > 0.0f))
                            ? (route_narrow(&o) &&
                               o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                               !route_has_branch(&o))
                            : route_clear(p, &o);
#if GRAY_CHANNEL_COUNT == 16U
            /* 跨 U 后同一条裂口窄带也能确定捕线原点，不混计不同掩码。 */
            if (!p->passing_junction && p->ins_gap_samples >= LINE_CONFIRM_SAMPLES &&
                p->index + 1U < p->count && step_is_line_arc(&p->steps[p->index + 1U])) {
                uint16_t split = triangle_split_lane(&o) ? o.line_mask : 0U;
                if (split != p->triangle_lane_mask) p->exit_count = 0;
                p->triangle_lane_mask = split;
                exit |= split != 0U;
            }
#endif
            if (!exit || !adjacent) p->exit_count = 0;
            if (exit && p->exit_count < LINE_CONFIRM_SAMPLES) ++p->exit_count;
            if (p->exit_count >= LINE_CONFIRM_SAMPLES) {
                p->line_exit_confirmed = true;
                p->line_exit_heading_rad = h;
                enter_clear(p, d, now);
                if (!p->passing_junction) anchor_next_segment(p, d, now);
            }
            return;
        }
        if (arc_row) {
            float arc_dt = (float)(uint32_t)(now - p->last_arc_ms) / 1000.0f;
            if (arc_dt < 0.001f) arc_dt = 0.001f;
            if (arc_dt > 0.020f) arc_dt = 0.020f;
            corner_arc_update(p, d, h, axle_x_cm, axle_y_cm, arc_dt);
            p->last_arc_ms = now;
            if (!p->corner_arc_complete) return;
            p->line_exit_confirmed = true;
            p->line_exit_heading_rad = p->arc_base_heading_rad + signed_target;
            p->arc_just_exited = true;
            p->arc_exit_speed_cm_s = step_entry_limit(s);
            enter_clear(p, d, now);
        } else {
            /* 非圆弧紧凑切点枢轴：统一由陀螺仪到达目标角完成退出；
             * 大角度锐角（>90°）收紧退出容差至 0.008 rad，且出弯参考航向锁精确目标角（与圆弧/HEXAGON 一致），
             * 避免提前退出后在 CLEARING 反向回拉导致欠转。 */
            bool ordinary_right = s->action != CUSTOM_TURN ||
                                  fabsf(target - JUNCTION_TURN_TARGET_RAD) < 0.0001f;
            float exit_tol = ordinary_right ? CORNER_ARC_EXIT_TOL_RAD * 2.0f
                                            : (target > JUNCTION_TURN_TARGET_RAD + 0.05f ? 0.008f : 0.02f);
            if (turn >= target - exit_tol) {
                p->line_exit_confirmed = true;
                p->line_exit_heading_rad = p->entry_heading + signed_target;
                enter_clear(p, d, now);
            }
            return;
        }
    }

    /* ROUTE_CLEARING */
    float inward = route_eight_return_inward(p);
    bool return_capture = inward != 0.0f;
    float travel = d - p->clear_cm;
    float clear_limit = JUNCTION_CLEAR_MAX_CM;
    bool return_line_observed = false;
    if (return_capture) {
        if (!p->pose_valid) {
            fail(p, ROUTE_FAILURE_INVALID);
            return;
        }
        p->return_cross_cm = return_cross_cm(p);
        if (travel >= EIGHT_RETURN_STEER_MIN_CM) p->return_scan_mask |= o.line_mask;
        /* 短边末端可能擦到内侧。走过保持距离后内侧仍有线，撤销内切假设。
         * 无论是否内切，实际捕线从 1 cm 起始终优先。 */
        if (travel >= EIGHT_RETURN_LINE_HOLD_CM && (o.line_mask & (inward > 0 ? GRAY_RIGHT_OUTER_MASK : GRAY_LEFT_OUTER_MASK)))
            p->return_inner_path = false;
        /* 未形成连续窄线且探头全空时才向内找线，避免孤立边点阻断恢复。 */
        if (travel >= EIGHT_RETURN_SWEEP_START_CM && !p->exit_candidate_pending && o.kind == GRAY_NONE)
            p->return_sweeping = true;
        if (travel >= EIGHT_RETURN_STEER_MIN_CM && route_narrow(&o) &&
            o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH && !route_has_branch(&o)) {
            float heading_err = h - p->line_exit_heading_rad;
            /* 估计探头所见白线落在入口法向的哪个位置。此处小角近似。 */
            float sensor_offset = GRAY_FORWARD_OFFSET_CM * heading_err +
                                  (GRAY_SENSOR_HALF_SPAN_CM / 7.0f) * o.position;
            float line_cross = p->return_cross_cm - inward * sensor_offset;
            uint16_t inside_mask = inward > 0 ? GRAY_RIGHT_OUTER_MASK : GRAY_LEFT_OUTER_MASK;
            bool late_edge = travel >= EIGHT_RETURN_EDGE_MIN_CM &&
                !(o.line_mask & ~inside_mask) && fabsf(p->return_cross_cm) <= 7.0f;
            float inside_limit = late_edge ? EIGHT_RETURN_EDGE_INSIDE_CM : EIGHT_RETURN_LINE_INSIDE_CM;
            if (p->return_sweeping && travel >= EIGHT_RETURN_EDGE_MIN_CM)
                inside_limit = EIGHT_RETURN_SWEEP_INSIDE_CM;
            return_line_observed = fabsf(heading_err) <= EIGHT_RETURN_LOOK_ANGLE_RAD &&
                line_cross >= -inside_limit && line_cross <= EIGHT_RETURN_LINE_OUTSIDE_CM + p->return_cut_cm;
        }
        if (return_line_observed && adjacent && (o.line_mask & p->previous_line_mask)) {
            p->exit_candidate_pending = true;
            p->exit_candidate_ms = now;
            p->exit_candidate_cm = d;
        }
        p->previous_line_mask = return_line_observed ? o.line_mask : 0;
        if (return_line_observed) p->previous_line_position = o.position;
        p->return_line_visible = return_line_observed || (p->exit_candidate_pending &&
            d - p->exit_candidate_cm <= EIGHT_RETURN_LINE_HOLD_CM &&
            (uint32_t)(now - p->exit_candidate_ms) <= EIGHT_RETURN_LINE_HOLD_MS);
        clear_limit = !LINE_LOSS_STOP_ACTIVE || p->return_line_visible
            ? EIGHT_RETURN_VISIBLE_MAX_CM : EIGHT_RETURN_CAPTURE_MAX_CM;
        /* 按收弧量决定有线回正窗口，避免排除内切后在居中前突然缩短窗口。 */
        if ((p->return_sweeping || p->return_cut_cm >= EIGHT_TIGHT_SEARCH_CM) &&
            p->return_line_visible && p->exit_candidate_pending)
            clear_limit = EIGHT_RETURN_SWEEP_ALIGN_CM;
    }
    if ((return_capture || AUTO_STOP_ENABLED || !route_ins_active(p, p->state)) &&
        ((uint32_t)(now - p->phase_ms) >= JUNCTION_CLEAR_TIMEOUT_MS || travel > clear_limit)) {
        if (return_capture && !LINE_LOSS_STOP_ACTIVE) {
            /* 维持原回程里程和出口航向，交给长直线捕线及对准逻辑。 */
            p->return_axis_valid = false;
            complete_clear(p, d, h, now);
            return;
        }
        fail(p, return_capture ? ROUTE_FAILURE_EXIT_LOST : ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
    }
#if GRAY_CHANNEL_COUNT == 16U
    /* 已转完才把新格的强分支交给常规候选链。短格可见 T 口或十字，
     * 长格中间的直穿口尚未过门禁。未确认前不计数、不发起下一弯。 */
    if (p->pose_mode && p->arc_just_exited && adjacent && grid_handoff(p, &o, d)) {
        if (complete_clear(p, d, h, now))
            route_update_pose(p, o, d, h, now, axle_x_cm, axle_y_cm);
        return;
    }
#endif
    if (executing) return; /* 其他圆弧从到角的下一帧累计离口证据。 */
    if (p->pose_mode && p->passing_junction) {
        uint8_t sides = 0;
        bool branch = junction_shape(&o, &sides) != JUNCTION_EVIDENCE_NONE;
        bool center = route_narrow(&o) && !branch &&
                      o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                      fabsf(o.position) <= JUNCTION_CENTER_LIMIT;
        if (adjacent && center) {
            if (!p->exit_candidate_pending) {
                p->exit_candidate_pending = true; p->exit_candidate_ms = now; p->exit_candidate_cm = d;
                p->exit_count = 0;
            }
            if (p->exit_count < LINE_CONFIRM_SAMPLES) ++p->exit_count;
            if (p->exit_count >= LINE_CONFIRM_SAMPLES &&
                (uint32_t)(now - p->exit_candidate_ms) >= JUNCTION_ADJACENT_EXIT_MS &&
                d - p->exit_candidate_cm >= JUNCTION_ADJACENT_EXIT_CM) {
                p->have_approach_center = true;
                p->approach_center_ms = now;
                p->approach_center_cm = d;
            }
        } else {
            p->exit_count = 0;
            p->exit_candidate_pending = false;
            if (!adjacent || !branch) p->have_approach_center = false;
        }
        bool history = adjacent && p->have_approach_center &&
                       recent_approach(p, d, now, JUNCTION_CENTER_MEMORY_CM);
        if (!history) unbind_bar_hold(p);
        if (d - p->clear_cm < ROUTE_CLEAR_POSE_CM || ((!route_narrow(&o) || branch) && !history))
            return;
        uint32_t center_ms = p->approach_center_ms;
        float center_cm = p->approach_center_cm;
        if (p->bar_hold_state == ROUTE_BAR_HOLD_PASS && history && (branch || route_target_ready(p, d, false)))
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        if (!complete_clear(p, d, h, now) || !history) return;
        p->have_approach_center = true;
        p->approach_center_count = LINE_CONFIRM_SAMPLES;
        p->approach_center_ms = center_ms;
        p->approach_center_cm = center_cm;
        route_update_pose(p, o, d, h, now, axle_x_cm, axle_y_cm);
        return;
    }
    /* 两侧与开关扇共用回程捕线条件。仅当帧真实居中窄线才计数。 */
    if (p->return_axis_valid) {
        if (return_capture) {
            if (!adjacent || travel < EIGHT_ALIGN_CM || !return_line_observed ||
                fabsf(h - p->line_exit_heading_rad) > EIGHT_RETURN_CAPTURE_ANGLE_RAD ||
                fabsf(o.position) > POST_TURN_CENTER_LIMIT) {
                p->exit_count = 0;
                return;
            }
            if (++p->exit_count < LINE_CONFIRM_SAMPLES) return;
            p->return_axis_valid = false;
        }
    } else if (p->post_turn_slow && !p->passing_junction && is_turn && !route_is_ins_straight_push(p)) {
        float ref_h = (s->action == HEXAGON || arc_row) ? p->line_exit_heading_rad
                                                       : (p->entry_heading + route_turn_target_rad(p));
        if (adjacent && post_turn_sample_ok(&o, h, ref_h)) {
            if (p->post_turn_samples < LINE_CONFIRM_SAMPLES) ++p->post_turn_samples;
        } else {
            p->post_turn_samples = 0;
        }
    }
    if (p->pose_mode || route_is_ins_straight_push(p)) {
        if (d - p->clear_cm >= ROUTE_CLEAR_POSE_CM) complete_clear(p, d, h, now);
    } else {
        bool clear = route_clear(p, &o);
        if (!clear || !adjacent) { p->exit_count = 0; p->exit_candidate_pending = false; }
        if (clear && !p->exit_candidate_pending) {
            p->exit_candidate_pending = true; p->exit_candidate_ms = now; p->exit_candidate_cm = d;
        }
        if (clear && p->exit_count < LINE_CONFIRM_SAMPLES) ++p->exit_count;
        if (p->exit_count >= LINE_CONFIRM_SAMPLES &&
            (uint32_t)(now - p->exit_candidate_ms) >= JUNCTION_COUNT_CLEAR_MS &&
            d - p->exit_candidate_cm >= JUNCTION_COUNT_CLEAR_CM)
            complete_clear(p, d, h, now);
    }
}

void route_dispatch_stop_callback(RoutePlanner *p)
{
    if (!p->stop_pending || p->callback_dispatched) return;
    p->callback_dispatched = true;
    p->stop_pending = false;
    if (p->stop_callback) p->stop_callback(p->index, p->callback_context);
}
