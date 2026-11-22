#include "route.h"
#include "motion_config.h"
#include "braking_planner.h"
#include "fast_math.h"
#include <math.h>
#include <string.h>

/* stm32-car-lite 精简版路径规划器：
 * - 移除旧重车/24cm 探头遗留的显式短连接特例（short_link）、紧接角点特例（close_corner）、
 *   出口盲行搜索（turn_exit_search）、回拨（rewind）及 !pose_mode 历史捕获分支；
 * - 保留硬授权链路（正段距门禁 -> 灰度节点确认 -> 实测轮速门禁 -> 动作）、
 *   主模式局部 INS 滚动圆弧、紧凑切点枢轴、INS 圆弧环岛、全排横线保持与虚线行固定航向。 */

static float fast_hypot(float x, float y) { return sqrtf(x * x + y * y); }
static float fast_tanf(float x) { return sinf(x) / cosf(x); }

static void fail(RoutePlanner *p, RouteFailure reason)
{
    if (p->failure == ROUTE_FAILURE_NONE) p->failure = reason;
    p->state = ROUTE_FAILED;
}

static bool corner_arc_row(const RouteStep *s, const RouteStep *next)
{
    if (!s || !s->corner_arc_enabled) return false;
    if (!(CORNER_ARC_RADIUS_CM > WHEEL_TRACK_CM * 0.5f)) return false;
    if (next && next->segment_length_cm > 0.0f &&
        next->segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM <
            2.0f * CORNER_ARC_RADIUS_CM + CORNER_ARC_MIN_LEG_MARGIN_CM)
        return false;
    if (s->action == LEFT || s->action == RIGHT) return true;
    return s->action == CUSTOM_TURN && fabsf(s->angle_deg) >= 15.0f && fabsf(s->angle_deg) <= 180.0f;
}

__attribute__((weak)) const RouteStartPose *route_scenario_start_pose(void)
{
    static const RouteStartPose pose = {ROUTE_START_X_CM, ROUTE_START_Y_CM, ROUTE_START_HEADING_RAD};
    return &pose;
}

__attribute__((weak)) bool route_scenario_dashed_row(const RouteStep *step)
{
    (void)step;
    return false;
}

__attribute__((weak)) bool route_scenario_close_corner(const RouteStep *step)
{
    (void)step;
    return false;
}

bool route_dashed_hold(const RoutePlanner *p)
{
    if (!p || p->index >= p->count) return false;
    if (route_scenario_dashed_row(&p->steps[p->index])) return true;
    return p->index + 1U < p->count && route_scenario_dashed_row(&p->steps[p->index + 1U]);
}

bool route_entering_dashed_row(const RoutePlanner *p)
{
    if (!p || p->passing_junction || p->lap_boundary || p->index + 1U >= p->count) return false;
    return route_scenario_dashed_row(&p->steps[p->index + 1U]);
}

float route_turn_exit_heading_rad(const RoutePlanner *p)
{
    if (!p || p->index >= p->count) return 0.0f;
    float nominal = p->entry_heading + route_turn_target_rad(p);
    if (route_entering_dashed_row(p) && p->pose_valid) {
        size_t next_idx = p->index + 1U;
        if (p->steps[next_idx].segment_length_cm > 0.0f) {
            float dx = p->waypoint_x_cm[next_idx] - p->waypoint_x_cm[p->index];
            float dy = p->waypoint_y_cm[next_idx] - p->waypoint_y_cm[p->index];
            if (fast_hypot(dx, dy) > 1e-3f) {
                float seg_h = atan2f(dy, dx) - p->start_heading_rad;
                float delta = fast_wrap_rad(seg_h - nominal);
                if (fabsf(delta) <= 0.35f) return nominal + delta;
            }
        }
    }
    return nominal;
}

bool route_is_narrow_line(GrayObservation o)
{
    return o.kind == GRAY_VALID && o.region_count == 1U &&
           o.white_count > 0U && o.white_count <= SENSOR_MAX_REGION_WIDTH;
}

bool route_is_clear_line(const RoutePlanner *p, GrayObservation o)
{
    if (!route_is_narrow_line(o)) return false;
    return route_current_action(p) != STRAIGHT ||
           (fabsf(o.position) <= JUNCTION_CENTER_LIMIT &&
            o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH);
}

bool route_bar_hold_active(const RoutePlanner *p, float d)
{
    if (p->index >= p->count || p->bar_hold_state == ROUTE_BAR_HOLD_NONE ||
        p->bar_hold_index != p->index || p->bar_hold_complete)
        return false;
    bool phase = p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE ||
                 p->state == ROUTE_BRAKING || (p->state == ROUTE_CLEARING && p->passing_junction) ||
                 (p->state == ROUTE_EXECUTING && p->turn_approaching);
    return phase && d >= p->bar_hold_origin_cm &&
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
    const RouteStep *s = &p->steps[p->index];
    if (s->junction_count < ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS) return true;
    if (p->state == ROUTE_EXECUTING || p->state == ROUTE_BRAKING ||
        p->bar_hold_state == ROUTE_BAR_HOLD_TARGET)
        return true;
    if (bar_marks_corner(p)) return true;
    return p->bar_hold_state == ROUTE_BAR_HOLD_PENDING && route_target_ready(p, d, true);
}

static void update_bar_hold(RoutePlanner *p, GrayObservation o, float d, float h, uint32_t now)
{
    RouteStep s = p->steps[p->index];
    bool phase = p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE ||
                 (p->state == ROUTE_CLEARING && p->passing_junction) ||
                 (p->state == ROUTE_EXECUTING && p->turn_approaching) ||
                 p->state == ROUTE_BRAKING;
    bool eligible = s.turn_approach_cm > 0.0f && !s.corner_arc_enabled &&
                    (s.action == LEFT || s.action == RIGHT || s.action == CUSTOM_TURN);
    if (!eligible || !phase || p->bar_hold_index != p->index) {
        p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        p->bar_hold_clear_count = 0;
    }
    if (p->bar_hold_state != ROUTE_BAR_HOLD_NONE) {
        if (!p->bar_hold_complete) {
            if ((uint32_t)(now - p->bar_hold_ms) >= JUNCTION_APPROACH_TIMEOUT_MS) {
                fail(p, ROUTE_FAILURE_EXIT_RECAPTURE);
                return;
            }
            if (d - p->bar_hold_origin_cm >= s.turn_approach_cm) p->bar_hold_complete = true;
        }
        if (p->bar_hold_complete) {
            bool center = p->state == ROUTE_FOLLOW && route_is_narrow_line(o) &&
                          o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                          fabsf(o.position) <= JUNCTION_CENTER_LIMIT &&
                          (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS;
            if (!center) p->bar_hold_clear_count = 0;
            else if (p->bar_hold_clear_count < LINE_CONFIRM_SAMPLES) ++p->bar_hold_clear_count;
            if (p->bar_hold_clear_count >= LINE_CONFIRM_SAMPLES &&
                p->bar_hold_state != ROUTE_BAR_HOLD_PENDING)
                p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        }
        if (p->bar_hold_state == ROUTE_BAR_HOLD_SIDE && !p->bar_hold_complete &&
            p->state == ROUTE_CANDIDATE && o.line_mask == 0xFFU &&
            (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS)
            p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
        else
            return;
    }
    if (!eligible || !phase || p->state == ROUTE_BRAKING || p->state == ROUTE_EXECUTING) return;
    bool full_bar = o.line_mask == 0xFFU;
    bool pass_branch = !p->post_turn_slow && !route_target_ready(p, d, true) &&
                       o.white_count >= 4U && route_gray_shows_branch(o);
    if (!full_bar && !pass_branch) return;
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

static uint8_t branch_sides(GrayObservation o)
{
    unsigned left = o.line_mask & 0x07U;
    unsigned right = (o.line_mask >> 5U) & 0x07U;
    return (uint8_t)((left && (left & (left - 1U)) ? 1U : 0U) |
                     (right && (right & (right - 1U)) ? 2U : 0U));
}

static JunctionEvidence junction_shape(GrayObservation o, uint8_t *sides)
{
    *sides = 0;
    bool hollow = o.region_count == 2U && o.white_count >= 2U &&
                  (o.line_mask & 0x18U) == 0U && (o.line_mask & 0x07U) && (o.line_mask & 0xE0U);
    if ((o.region_count == 2U && o.white_count >= 3U) || hollow) {
        *sides = (uint8_t)(((o.line_mask & 0x07U) ? 1U : 0U) | ((o.line_mask & 0xE0U) ? 2U : 0U));
        if (!*sides) *sides = 3U;
        return JUNCTION_EVIDENCE_SEPARATED;
    }
    if (o.region_count != 1U) return JUNCTION_EVIDENCE_NONE;
    *sides = branch_sides(o);
    if (o.white_count >= 4U && (o.line_mask & 0x18U) == 0x18U && !*sides) *sides = 3U;
    if (*sides && (o.line_mask & 0x18U) && o.white_count >= 3U)
        return JUNCTION_EVIDENCE_CENTER_BRANCH;
    *sides = 0;
    return JUNCTION_EVIDENCE_NONE;
}

bool route_gray_shows_branch(GrayObservation o)
{
    uint8_t sides = 0;
    return junction_shape(o, &sides) != JUNCTION_EVIDENCE_NONE && sides != 0;
}

static void reset_evidence(RoutePlanner *p, uint32_t now)
{
    p->next_segment_origin_valid = false;
    p->candidate_count = p->exit_count = p->approach_center_count = 0;
    p->have_approach_center = p->exit_candidate_pending = false;
    p->turn_capturing = p->corner_arc_complete = false;
    p->arc_active = p->arc_anchor_valid = false;
    p->arc_roll_cm = p->arc_progress_rad = p->arc_radius_err_cm = p->arc_diff_slew_cm_s = 0.0f;
    p->arc_desired_heading_rad = p->arc_base_heading_rad = p->arc_last_heading = p->entry_heading;
    p->arc_corner_cm = p->arc_start_cm = p->entry_cm;
    p->arc_outer_cm_s = p->steps && p->index < p->count
                            ? fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S)
                            : CORNER_ARC_SPEED_CM_S;
    p->arc_diff_cm_s = p->arc_lateral_cm = p->arc_along_cm = p->arc_across_cm = 0.0f;
    p->arc_heading_err_rad = p->arc_yaw_rate_rad_s = p->arc_exit_lead_rad = 0.0f;
    p->arc_settle_rad = CORNER_ARC_SETTLE_RAD;
    p->line_exit_confirmed = p->turn_ended_on_line = p->capture_line_seen = false;
    p->turn_exit_search = p->component_recovery_active = p->component_recovery_used = false;
    p->next_junction_samples = 0;
    p->candidate_separated = false;
    p->candidate_kind = JUNCTION_EVIDENCE_NONE;
    p->candidate_sides = 0;
    p->candidate_reject = JUNCTION_REJECT_NONE;
    p->previous_line_valid = false;
    p->smooth_edge_sides = 0;
    p->last_sample_ms = now;
    p->hexagon = (HexagonNavigation){0};
}

void route_init(RoutePlanner *p, const RouteStep *steps, size_t count,
                RouteStopCallback callback, void *context)
{
    memset(p, 0, sizeof(*p));
    p->steps = steps;
    p->count = count;
    p->repeat_count = ROUTE_REPEAT_COUNT;
    const RouteStartPose *start = route_scenario_start_pose();
    p->start_x_cm = start ? start->x_cm : ROUTE_START_X_CM;
    p->start_y_cm = start ? start->y_cm : ROUTE_START_Y_CM;
    p->start_heading_rad = start ? start->heading_rad : ROUTE_START_HEADING_RAD;
    p->repeat_action = ROUTE_REPEAT_ACTION;
    p->stop_callback = callback;
    p->callback_context = context;
    p->valid = steps != NULL && count > 0U && count <= ROUTE_MAX_STEPS;
    for (size_t i = 0; p->valid && i < count; ++i) {
        RouteStep s = steps[i];
        p->valid = (s.junction_count > 0U || s.segment_length_cm > 0.0f) &&
                   (unsigned)s.action <= (unsigned)HEXAGON &&
                   s.cruise_speed > 0 && s.cruise_speed <= WHEEL_TARGET_MAX_CM_S &&
                   isfinite(s.turn_speed) && s.turn_speed > 0.0f && s.turn_speed <= s.cruise_speed &&
                   isfinite(s.turn_approach_cm) && s.turn_approach_cm >= 0.0f &&
                   isfinite(s.segment_length_cm) && s.segment_length_cm >= 0.0f &&
                   (s.segment_length_cm == 0.0f ||
                    (BRAKING_CALIBRATION_CONFIRMED && isfinite(BRAKING_SAFE_DECEL_CM_S2) &&
                     BRAKING_SAFE_DECEL_CM_S2 > 0.0f)) &&
                   (s.action != CUSTOM_TURN ||
                    (isfinite(s.angle_deg) && s.angle_deg != 0.0f && fabsf(s.angle_deg) <= 360.0f)) &&
                   (s.action != HEXAGON ||
                    (isfinite(s.angle_deg) && fabsf(s.angle_deg) >= 60.0f &&
                     fabsf(s.angle_deg) <= HEXAGON_MAX_ANGLE_DEG && !s.corner_arc_enabled)) &&
                   (s.action != STOP || i == count - 1U) &&
                   (!s.corner_arc_enabled ||
                    (isfinite(CORNER_ARC_RADIUS_CM) && CORNER_ARC_RADIUS_CM > WHEEL_TRACK_CM * 0.5f));
    }
    if (p->valid && steps[count - 1U].action != STOP) p->valid = false;
    p->state = p->valid ? ROUTE_FOLLOW : ROUTE_FAILED;
    p->failure = p->valid ? ROUTE_FAILURE_NONE : ROUTE_FAILURE_INVALID;
}

void route_start(RoutePlanner *p, float d, uint32_t now)
{
    p->turn_approaching = false;
    p->arc_confirm_valid = p->arc_anchor_valid = false;
    p->arc_confirm_cm = p->arc_confirm_heading_rad = 0.0f;
    p->bar_hold_state = ROUTE_BAR_HOLD_NONE;
    p->bar_hold_clear_count = 0;
    p->post_turn_slow = false;
    p->post_turn_samples = 0;
    p->arc_just_exited = p->arc_active = false;
    p->arc_exit_speed_cm_s = 0.0f;
    float wx = p->start_x_cm, wy = p->start_y_cm, wh = p->start_heading_rad;
    for (size_t i = 0; i < p->count && i < ROUTE_MAX_STEPS; ++i) {
        float len = p->steps[i].segment_length_cm > 0.0f
                        ? p->steps[i].segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM
                        : 0.0f;
        wx += len * cosf(wh);
        wy += len * sinf(wh);
        p->waypoint_x_cm[i] = wx;
        p->waypoint_y_cm[i] = wy;
        wh += (p->steps[i].angle_deg * 0.0174532925f);
    }
    p->index = 0;
    p->completed_laps = 0;
    p->junctions_seen = 0;
    p->origin_cm = p->final_segment_origin_cm = d;
    p->segment_ms = now;
    p->passing_junction = p->lap_boundary = false;
    p->search_pending = p->stop_pending = p->callback_dispatched = false;
    p->final_segment_active = p->valid;
    p->navigation_warning = ROUTE_FAILURE_NONE;
    p->navigation_recoveries = 0;
    p->failure = ROUTE_FAILURE_NONE;
    p->last_confirmed_kind = JUNCTION_EVIDENCE_NONE;
    p->candidate_restarts = p->smooth_edge_rejections = 0;
    p->state = p->valid && isfinite(d) ? ROUTE_FOLLOW : ROUTE_FAILED;
    if (p->state == ROUTE_FAILED) p->failure = ROUTE_FAILURE_INVALID;
    reset_evidence(p, now);
}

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
    RouteStep s = p->steps[p->index];
    if (s.action == CUSTOM_TURN || s.action == HEXAGON) return s.angle_deg < 0.0f ? LEFT : RIGHT;
    return s.action == STOP && (p->lap_boundary || another_lap(p)) ? p->repeat_action : s.action;
}

bool route_uses_corner_arc(const RoutePlanner *p)
{
    if (!p || p->index >= p->count || p->passing_junction) return false;
    size_t next_idx = p->lap_boundary ? 0U : p->index + 1U;
    const RouteStep *next = next_idx < p->count ? &p->steps[next_idx] : NULL;
    return corner_arc_row(&p->steps[p->index], next);
}

float route_turn_target_rad(const RoutePlanner *p)
{
    if (p->index >= p->count) return 0.0f;
    if (p->passing_junction) return 0.0f;
    RouteStep s = p->steps[p->index];
    if (s.action == CUSTOM_TURN || s.action == HEXAGON)
        return s.angle_deg * 0.0174532925f;
    Action a = route_current_action(p);
    return a == LEFT ? -JUNCTION_TURN_TARGET_RAD : a == RIGHT ? JUNCTION_TURN_TARGET_RAD : 0.0f;
}

float route_turn_threshold_rad(const RoutePlanner *p, float threshold)
{
    float target = fabsf(route_turn_target_rad(p));
    if (target <= 0.0f) return threshold;
    return threshold * (target / JUNCTION_TURN_TARGET_RAD);
}

uint32_t route_action_timeout_ms(const RoutePlanner *p)
{
    if (route_current_action(p) == STRAIGHT) return JUNCTION_STRAIGHT_TIMEOUT_MS;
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
    return p->index < p->count ? fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S) : 0.0f;
}

static bool entry_speed_ready(const RoutePlanner *p)
{
    float limit = route_entry_speed_limit(p);
    return fabsf(p->measured_left_cm_s) <= limit && fabsf(p->measured_right_cm_s) <= limit;
}

static float row_pivot_approach_cm(const RoutePlanner *p)
{
    float approach = p->steps[p->index].turn_approach_cm;
    return approach > 0.0f ? approach : TURN_PIVOT_APPROACH_CM;
}

static void begin_action(RoutePlanner *p, float d, float h, uint32_t now)
{
    bool configured = p->steps[p->index].turn_approach_cm > 0.0f;
    float approach_origin = configured && p->state == ROUTE_BRAKING ? p->entry_cm : d;
    float approach_heading = configured && p->state == ROUTE_BRAKING ? p->entry_heading : h;
    if (configured && p->bar_hold_state == ROUTE_BAR_HOLD_TARGET && p->bar_hold_index == p->index) {
        approach_origin = p->bar_hold_origin_cm;
        approach_heading = p->bar_hold_heading_rad;
    }
    p->state = ROUTE_EXECUTING;
    p->phase_ms = now;
    p->entry_cm = d;
    p->entry_heading = approach_heading;
    p->action_start_heading = p->entry_heading;
    p->turn_approach_origin_cm = approach_origin;
    p->turn_approach_cm = row_pivot_approach_cm(p);
    bool uses_arc = route_uses_corner_arc(p);
    if (uses_arc) p->turn_approach_cm = 0.0f;
    p->turn_approaching = !p->passing_junction && !uses_arc &&
                          p->steps[p->index].action != HEXAGON &&
                          route_current_action(p) != STRAIGHT && route_current_action(p) != STOP;
    bool have_confirm = p->arc_confirm_valid;
    float confirm_cm = p->arc_confirm_cm;
    float confirm_h = p->arc_confirm_heading_rad;
    float confirm_x = p->arc_confirm_x_cm, confirm_y = p->arc_confirm_y_cm;
    p->arc_confirm_valid = false;
    if (uses_arc && have_confirm) {
        p->entry_heading = confirm_h;
        p->action_start_heading = confirm_h;
    }
    reset_evidence(p, now);
    if (uses_arc) {
        float hbase = p->entry_heading;
        if (p->pose_cross_valid &&
            fabsf(fast_wrap_rad(p->pose_seg_heading_rad - p->entry_heading)) <= POST_TURN_ALIGNED_HEADING_RAD)
            hbase = p->entry_heading + fast_wrap_rad(p->pose_seg_heading_rad - p->entry_heading);
        float extra_lead = (p->steps[p->index].turn_approach_cm >= TRANSISTOR_PIVOT_APPROACH_MIN_CM)
                               ? fmaxf(0.0f, p->steps[p->index].turn_approach_cm - TRANSISTOR_PIVOT_APPROACH_MIN_CM)
                               : 0.0f;
        float corner_lead_cm = fmaxf(CORNER_ARC_RADIUS_CM,
                                     GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM) + extra_lead;
        float base_confirm_cm = have_confirm ? confirm_cm : d;
        p->arc_base_heading_rad = p->arc_desired_heading_rad = hbase;
        p->arc_last_heading = h;
        p->arc_corner_cm = base_confirm_cm + corner_lead_cm;
        p->arc_start_cm = d;
        if (p->pose_valid) {
            float ax = have_confirm && isfinite(confirm_x) ? confirm_x : p->pose_axle_x_cm;
            float ay = have_confirm && isfinite(confirm_y) ? confirm_y : p->pose_axle_y_cm;
            if (isfinite(ax) && isfinite(ay)) {
                float wh0 = hbase + p->start_heading_rad;
                float ux = cosf(wh0), uy = sinf(wh0);
                if (p->index < p->count) {
                    float wp_ahead = (p->waypoint_x_cm[p->index] - ax) * ux +
                                     (p->waypoint_y_cm[p->index] - ay) * uy;
                    if (wp_ahead >= CORNER_ARC_RADIUS_CM &&
                        fabsf(wp_ahead - corner_lead_cm) <= 5.0f &&
                        wp_ahead < corner_lead_cm) {
                        corner_lead_cm = wp_ahead;
                        p->arc_corner_cm = base_confirm_cm + corner_lead_cm;
                    }
                }
                p->arc_anchor_x_cm = ax + corner_lead_cm * ux;
                p->arc_anchor_y_cm = ay + corner_lead_cm * uy;
                p->arc_anchor_valid = true;
            }
        }
    }
    if (!p->passing_junction) {
        p->post_turn_slow = false;
        p->post_turn_samples = 0;
    }
    p->last_arc_ms = now;
    p->arc_just_exited = false;
    p->arc_exit_speed_cm_s = 0.0f;
    if (p->steps[p->index].action == HEXAGON && !p->passing_junction) {
        p->hexagon = (HexagonNavigation){
            .state = HEXAGON_ENTERING,
            .phase_ms = now, .action_ms = now, .line_ms = now,
            .phase_cm = d, .line_cm = d, .branch_cm = d,
            .hold_heading = h, .target_heading = h,
            .speed_cm_s = fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S)
        };
    }
}

static void accept_target(RoutePlanner *p, float d, float h, uint32_t now)
{
    if (p->steps[p->index].action == STOP) {
        if (another_lap(p)) {
            ++p->completed_laps;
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
    if (!p->passing_junction && route_uses_corner_arc(p)) {
        float R = CORNER_ARC_RADIUS_CM;
        float half_t = 0.5f * fminf(fabsf(route_turn_target_rad(p)), 2.6f);
        float arc_out = (p->pose_valid && p->arc_anchor_valid) ? p->arc_along_cm : (R * fast_tanf(half_t));
        float extra_out = fminf(R + 4.0f, fmaxf(0.0f, arc_out - WHEEL_TRACK_CM * 0.5f));
        p->next_segment_origin_cm -= extra_out;
    }
    p->next_segment_origin_valid = true;
    p->search_pending = false;
}

static void enter_clear(RoutePlanner *p, float d, uint32_t now)
{
    p->state = ROUTE_CLEARING;
    if (!p->passing_junction && route_current_action(p) != STRAIGHT) {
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
    if (!p->passing_junction && route_current_action(p) != STRAIGHT) anchor_next_segment(p, d, now);
    if (route_current_action(p) == STRAIGHT) {
        p->capture_line_ms = now;
        p->capture_line_cm = d;
    }
}

static void refresh_pose_segment(RoutePlanner *p, float h)
{
    if (p->pose_valid && p->index < p->count) {
        float wh = h + p->start_heading_rad;
        float sx = p->pose_axle_x_cm + GRAY_FORWARD_OFFSET_CM * cosf(wh);
        float sy = p->pose_axle_y_cm + GRAY_FORWARD_OFFSET_CM * sinf(wh);
        p->pose_gap_bar_cm = fast_hypot(sx - p->waypoint_x_cm[p->index], sy - p->waypoint_y_cm[p->index]);
        p->pose_bearing_rad = atan2f(p->waypoint_y_cm[p->index] - p->pose_axle_y_cm,
                                     p->waypoint_x_cm[p->index] - p->pose_axle_x_cm) - p->start_heading_rad;
        float px = p->index > 0U ? p->waypoint_x_cm[p->index - 1U] : p->start_x_cm;
        float py = p->index > 0U ? p->waypoint_y_cm[p->index - 1U] : p->start_y_cm;
        float dx = p->waypoint_x_cm[p->index] - px, dy = p->waypoint_y_cm[p->index] - py;
        float len = fast_hypot(dx, dy);
        if (len > 1e-3f) {
            float seg_w = atan2f(dy, dx);
            p->pose_cross_cm = (-(p->pose_axle_x_cm - px) * dy + (p->pose_axle_y_cm - py) * dx) / len;
            p->pose_cross_bar_cm = p->pose_cross_cm + GRAY_FORWARD_OFFSET_CM * sinf(wh - seg_w);
            p->pose_seg_heading_rad = seg_w - p->start_heading_rad;
            p->pose_cross_valid = true;
        } else {
            p->pose_cross_valid = false;
            p->pose_cross_cm = p->pose_cross_bar_cm = 0.0f;
            p->pose_bearing_rad = p->pose_seg_heading_rad = p->entry_heading;
        }
    } else {
        p->pose_gap_bar_cm = INFINITY;
        p->pose_cross_valid = false;
        p->pose_cross_cm = p->pose_cross_bar_cm = 0.0f;
    }
}

static bool post_turn_sample_ok(GrayObservation o, float h, float ref_heading, bool dashed_row)
{
    bool heading_ok = fabsf(fast_wrap_rad(ref_heading - h)) <= POST_TURN_ALIGNED_HEADING_RAD;
    bool line_ok = dashed_row ||
                   (route_is_narrow_line(o) && o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                    !route_gray_shows_branch(o) && fabsf(o.position) <= POST_TURN_CENTER_LIMIT);
    return heading_ok && line_ok;
}

static bool complete_clear(RoutePlanner *p, float d, float h, uint32_t now)
{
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
        p->junctions_seen = 0;
        refresh_pose_segment(p, h);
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
    reset_evidence(p, now);
    return true;
}

static void hexagon_update(RoutePlanner *p, GrayObservation o, float d, float h,
                           uint32_t now, bool adjacent)
{
    HexagonNavigation *x = &p->hexagon;
    int dir = route_turn_target_rad(p) >= 0.0f ? 1 : -1;
    float target_rad = fabsf(route_turn_target_rad(p));
    float h0 = p->entry_heading;
    float hbase = p->pose_cross_valid ? (h0 + fast_wrap_rad(p->pose_seg_heading_rad - h0)) : h0;
    float axle_x = p->pose_axle_x_cm, axle_y = p->pose_axle_y_cm;
    x->speed_cm_s = fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S);
    if ((uint32_t)(now - x->action_ms) >= HEXAGON_ACTION_TIMEOUT_MS ||
        fabsf(d - p->entry_cm) >= HEXAGON_ACTION_MAX_CM) {
        fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
    }
    float net = (h - h0) * (float)dir;
    if (net < -JUNCTION_WRONG_WAY_RAD) { fail(p, ROUTE_FAILURE_WRONG_WAY); return; }
    if (net > target_rad + HEXAGON_OVERANGLE_RAD) { fail(p, ROUTE_FAILURE_TURN_LIMIT); return; }
    if (o.line_mask != 0U && adjacent) { x->line_ms = now; x->line_cm = d; }
    if (x->state == HEXAGON_ENTERING) {
        const RouteStep *hs = &p->steps[p->index];
        float approach_cm = hs->turn_approach_cm > 0.0f ? hs->turn_approach_cm : HEXAGON_ARC_APPROACH_CM;
        float v0_d = p->origin_cm + hs->segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM;
        bool reached = (d - p->entry_cm) >= approach_cm || (hs->segment_length_cm > 0.0f && d >= v0_d);
        if (!reached) {
            x->turning = false;
            x->use_line = false;
            x->target_heading = hbase;
            if (fabsf(d - p->entry_cm) >= fmaxf(HEXAGON_ENTRY_APPROACH_MAX_CM, approach_cm + 5.0f))
                fail(p, ROUTE_FAILURE_ENTRY_SPEED);
            return;
        }
        const float R = HEXAGON_ARC_RADIUS_CM;
        float wh0 = hbase + p->start_heading_rad;
        float nx = -(float)dir * sinf(wh0), ny = (float)dir * cosf(wh0);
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
        const float R = HEXAGON_ARC_RADIUS_CM;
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
        if (yaw_progress >= target_rad - HEXAGON_ARC_EXIT_TOL_RAD &&
            s_arc >= HEXAGON_ARC_MIN_PROGRESS_RATIO * R * target_rad &&
            (!p->pose_valid || x->arc_progress_rad >= target_rad - 0.35f)) {
            x->turning = false;
            x->state = HEXAGON_DONE;
            p->line_exit_confirmed = true;
            p->line_exit_heading_rad = hbase + (float)dir * target_rad;
            p->arc_just_exited = true;
            p->arc_exit_speed_cm_s = fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S);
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
    return idx < p->count ? fminf(p->steps[idx].turn_speed, WHEEL_TARGET_MAX_CM_S) : 0.0f;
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
    if (p->index >= p->count) return 0.0f;
    RouteStep s = p->steps[p->index];
    if (route_scenario_dashed_row(&s)) return (float)s.cruise_speed;
    if (s.segment_length_cm > 0.0f && s.segment_length_cm <= ROUTE_LONG_SEGMENT_CM)
        return fminf((float)s.cruise_speed, ROUTE_SHORT_SPEED_CM_S);
    return (float)s.cruise_speed;
}

bool route_target_ready(const RoutePlanner *p, float d, bool next)
{
    if (p->index >= p->count) return false;
    RouteStep s = p->steps[p->index];
    if (s.segment_length_cm > 0.0f)
        return d + ROUTE_GATE_LOOKAHEAD_CM - p->origin_cm >= s.segment_length_cm;
    return p->junctions_seen + (next ? 1U : 0U) >= s.junction_count;
}

bool route_recover_navigation(RoutePlanner *p, float d, float h, uint32_t now)
{
    if (!p || p->state != ROUTE_FAILED || p->index >= p->count ||
        !isfinite(d) || !isfinite(h) ||
        p->failure == ROUTE_FAILURE_INVALID || p->failure == ROUTE_FAILURE_WRONG_WAY ||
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

static void corner_arc_update(RoutePlanner *p, float d, float h, float px, float py, float dt)
{
    float dir = route_turn_target_rad(p) < 0.0f ? -1.0f : 1.0f;
    float target = fabsf(route_turn_target_rad(p));
    const float R = CORNER_ARC_RADIUS_CM, track = WHEEL_TRACK_CM;
    float v = fminf(p->steps[p->index].turn_speed, WHEEL_TARGET_MAX_CM_S);
    float tan_len = R * fast_tanf(0.5f * fminf(target, 2.6f));
    float h0 = p->arc_base_heading_rad;
    float wh0 = h0 + p->start_heading_rad;
    float ux = cosf(wh0), uy = sinf(wh0);
    float nx = dir > 0.0f ? -uy : uy, ny = dir > 0.0f ? ux : -ux;
    bool use_2d = p->pose_valid && p->arc_anchor_valid;
    float Kx = 0.0f, Ky = 0.0f, Cx = 0.0f, Cy = 0.0f, Ex = 0.0f, Ey = 0.0f, proj;
    if (use_2d) {
        Kx = p->arc_anchor_x_cm; Ky = p->arc_anchor_y_cm;
        Ex = Kx - tan_len * ux;  Ey = Ky - tan_len * uy;
        Cx = Ex + R * nx;        Cy = Ey + R * ny;
        proj = (Kx - px) * ux + (Ky - py) * uy;
        p->arc_lateral_cm = (px - Ex) * nx + (py - Ey) * ny;
    } else {
        proj = p->arc_corner_cm - d;
        p->arc_lateral_cm = 0.0f;
    }
    p->arc_roll_cm = proj - tan_len;
    float enter_tol = fmaxf(CORNER_ARC_ENTER_TOL_CM, v * CORNER_ARC_ENTRY_LEAD_S);
    if (!p->arc_active && p->arc_roll_cm <= enter_tol &&
        (!use_2d || fabsf(p->arc_lateral_cm) <= CORNER_ARC_EXIT_TOL_CM * 4.0f)) {
        p->arc_active = true;
        p->arc_start_cm = d;
        p->arc_last_heading = h;
        p->arc_yaw_rate_rad_s = 0.0f;
    }
    float s_arc = p->arc_active ? fmaxf(0.0f, d - p->arc_start_cm) : 0.0f;
    if (use_2d) {
        float rx = px - Cx, ry = py - Cy;
        float alpha = atan2f(ry, rx);
        float alpha_in = atan2f(Ey - Cy, Ex - Cx);
        p->arc_radius_err_cm = fast_hypot(rx, ry) - R;
        float dphi = fast_wrap_rad(alpha - alpha_in) * dir;
        if (dphi < -0.5f && p->arc_progress_rad > 0.5f * target) dphi += 6.2831853f;
        float phi_geom = dphi < 0.0f ? 0.0f : (dphi > target ? target : dphi);
        float phi_s = p->arc_active ? fminf(target, s_arc / R) : 0.0f;
        p->arc_progress_rad = (dphi < 0.0f && p->arc_active) ? phi_s : phi_geom;
        float out_w = wh0 + dir * target;
        float ox = cosf(out_w), oy = sinf(out_w);
        p->arc_along_cm = (px - Kx) * ox + (py - Ky) * oy;
        p->arc_across_cm = (px - Kx) * (-oy) + (py - Ky) * ox;
    } else {
        p->arc_radius_err_cm = 0.0f;
        p->arc_progress_rad = p->arc_active ? fminf(target, s_arc / R) : 0.0f;
        p->arc_along_cm = tan_len;
        p->arc_across_cm = 0.0f;
    }
    float arc_turn = (h - h0) * dir;
    float omega_nom = v / R;
    float settle_rad = fminf(0.50f * target,
                             fmaxf(CORNER_ARC_SETTLE_RAD,
                                   (omega_nom * omega_nom) / (2.0f * CORNER_ARC_SETTLE_ACCEL_RAD_S2)));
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
        arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD &&
        actual_turn >= target - POST_TURN_ALIGNED_HEADING_RAD - CORNER_ARC_EXIT_TOL_RAD)
        p->corner_arc_complete = true;
}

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
    refresh_pose_segment(p, h);
    RouteStep s = p->steps[p->index];
    update_bar_hold(p, o, d, h, now);
    if (p->state == ROUTE_FAILED) return;

    bool adjacent = (uint32_t)(now - p->last_sample_ms) <= CONTROL_MAX_INTERVAL_MS;
    p->last_sample_ms = now;

    if (p->state == ROUTE_RECOVERING) {
        if ((uint32_t)(now - p->capture_line_ms) >= NAVIGATION_RECOVERY_MS ||
            fabsf(d - p->capture_line_cm) >= NAVIGATION_RECOVERY_CM) {
            fail(p, ROUTE_FAILURE_EXIT_LOST);
            return;
        }
        bool narrow = route_is_narrow_line(o);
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
        bool narrow = route_is_narrow_line(o);
        bool center = narrow && fabsf(o.position) <= JUNCTION_CENTER_LIMIT;
        if (p->post_turn_slow) {
            if (p->state == ROUTE_FOLLOW && p->bar_hold_state == ROUTE_BAR_HOLD_NONE) {
                float ref_h = p->pose_cross_valid ? p->pose_seg_heading_rad : p->line_exit_heading_rad;
                if (adjacent && post_turn_sample_ok(o, h, ref_h, route_scenario_dashed_row(&p->steps[p->index]))) {
                    if (++p->post_turn_samples >= LINE_CONFIRM_SAMPLES) {
                        p->post_turn_slow = false;
                        p->arc_just_exited = false;
                    }
                } else {
                    p->post_turn_samples = 0;
                }
            } else {
                p->post_turn_samples = 0;
            }
        }
        if (adjacent && narrow && o.white_count <= JUNCTION_EDGE_MAX_WIDTH && !center &&
            p->previous_line_valid && (p->previous_line_mask & o.line_mask) &&
            fabsf(o.position - p->previous_line_position) <= JUNCTION_SMOOTH_POSITION_STEP &&
            fabsf(o.position) > fabsf(p->previous_line_position))
            p->smooth_edge_sides |= o.position < 0.0f ? 1U : 2U;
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
                p->smooth_edge_sides = 0;
            }
        } else {
            p->approach_center_count = 0;
        }
        bool recent_center = p->have_approach_center &&
                             (uint32_t)(now - p->approach_center_ms) < JUNCTION_CENTER_MEMORY_MS &&
                             d >= p->approach_center_cm &&
                             d - p->approach_center_cm <= JUNCTION_CENTER_MEMORY_CM;
        bool history = (p->state == ROUTE_CANDIDATE && d >= p->entry_cm) || recent_center || o.line_mask == 0xFFU;
        if (((p->index > 0U && p->steps[p->index - 1U].action == HEXAGON) || s.action == HEXAGON) &&
            route_target_ready(p, d, true) && o.white_count >= 4U) {
            history = true;
            p->smooth_edge_sides = 0;
        }
        uint8_t sides = 0;
        JunctionEvidence kind = junction_shape(o, &sides);
        if (route_scenario_dashed_row(&p->steps[p->index])) {
            if (o.white_count < DASHED_NODE_MIN_WHITE) { kind = JUNCTION_EVIDENCE_NONE; sides = 0; }
            else if (kind != JUNCTION_EVIDENCE_NONE) history = true;
        }
        bool smooth = (kind == JUNCTION_EVIDENCE_EDGE ||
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
        if ((uint32_t)(now - p->phase_ms) >= JUNCTION_CONFIRM_TIMEOUT_MS) {
            fail(p, ROUTE_FAILURE_CONFIRM_TIMEOUT);
            return;
        }
        bool weak = p->candidate_kind != JUNCTION_EVIDENCE_CENTER_BRANCH && !p->candidate_separated;
        bool early = same_sides && p->candidate_kind == JUNCTION_EVIDENCE_CENTER_BRANCH &&
                     route_target_ready(p, d, true) &&
                     ((s.action == LEFT && sides == 1U) || (s.action == RIGHT && sides == 2U));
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
        p->arc_confirm_valid = true;
        p->arc_confirm_cm = d;
        p->arc_confirm_heading_rad = h;
        p->arc_confirm_x_cm = axle_x_cm;
        p->arc_confirm_y_cm = axle_y_cm;
        if (route_current_action(p) != STRAIGHT && !entry_speed_ready(p)) {
            p->state = ROUTE_BRAKING;
            p->phase_ms = now;
            p->entry_cm = d;
            p->entry_heading = h;
            return;
        }
        accept_target(p, d, h, now);
        return;
    }

    if (p->state == ROUTE_BRAKING) {
        if ((uint32_t)(now - p->phase_ms) >= JUNCTION_ENTRY_BRAKE_TIMEOUT_MS ||
            fabsf(d - p->entry_cm) > JUNCTION_ENTRY_BRAKE_MAX_CM ||
            fabsf(h - p->entry_heading) > JUNCTION_WRONG_WAY_RAD) {
            fail(p, ROUTE_FAILURE_ENTRY_SPEED);
            return;
        }
        if (entry_speed_ready(p) && (o.line_mask != 0U || p->pose_mode)) accept_target(p, d, h, now);
        return;
    }

    if (s.action == HEXAGON && !p->passing_junction && p->state == ROUTE_EXECUTING) {
        hexagon_update(p, o, d, h, now, adjacent);
        return;
    }

    if (p->state == ROUTE_EXECUTING && p->turn_approaching) {
        if ((uint32_t)(now - p->phase_ms) >= JUNCTION_APPROACH_TIMEOUT_MS) {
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
    float sign = route_turn_target_rad(p) < 0.0f ? -1.0f : 1.0f;
    float turn = (h - p->entry_heading) * sign;
    float target = fabsf(route_turn_target_rad(p));
    bool arc_row = action != STRAIGHT && !p->passing_junction && route_uses_corner_arc(p);

    if (action != STRAIGHT && (turn < -JUNCTION_WRONG_WAY_RAD ||
                               turn > route_turn_threshold_rad(p, JUNCTION_TURN_MAX_RAD))) {
        fail(p, turn < 0.0f ? ROUTE_FAILURE_WRONG_WAY : ROUTE_FAILURE_TURN_LIMIT);
        return;
    }

    if (p->state == ROUTE_EXECUTING) {
        if ((uint32_t)(now - p->phase_ms) >= route_action_timeout_ms(p)) {
            fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
            return;
        }
        if (action == STRAIGHT) {
            bool exit = route_is_clear_line(p, o);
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
            if (p->corner_arc_complete) {
                p->line_exit_confirmed = true;
                p->line_exit_heading_rad = p->arc_base_heading_rad + route_turn_target_rad(p);
                p->arc_just_exited = true;
                p->arc_exit_speed_cm_s = fminf(s.turn_speed, WHEEL_TARGET_MAX_CM_S);
                enter_clear(p, d, now);
            }
            return;
        }
        /* 非圆弧紧凑切点枢轴：统一由陀螺仪到达目标角完成退出（进入虚线行要求严格 0.02 rad 容差）。 */
        if (route_entering_dashed_row(p)) {
            float rem = sign * (route_turn_exit_heading_rad(p) - h);
            if (turn >= 0.5f * target && rem <= DASHED_ENTRY_EXIT_ANGLE_RAD) {
                p->line_exit_confirmed = true;
                p->line_exit_heading_rad = h;
                enter_clear(p, d, now);
            }
            return;
        }
        bool ordinary_right = s.action != CUSTOM_TURN ||
                              fabsf(target - JUNCTION_TURN_TARGET_RAD) < 0.0001f;
        float exit_tol = ordinary_right ? CORNER_ARC_EXIT_TOL_RAD * 2.0f : 0.02f;
        if (turn >= target - exit_tol) {
            p->line_exit_confirmed = true;
            p->line_exit_heading_rad = h;
            enter_clear(p, d, now);
        }
        return;
    }

    /* ROUTE_CLEARING */
    if ((uint32_t)(now - p->phase_ms) >= JUNCTION_CLEAR_TIMEOUT_MS || d - p->clear_cm > JUNCTION_CLEAR_MAX_CM) {
        fail(p, ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
    }
    if (p->pose_mode && p->passing_junction) {
        uint8_t sides = 0;
        bool branch = junction_shape(o, &sides) != JUNCTION_EVIDENCE_NONE;
        bool center = route_is_narrow_line(o) && !branch &&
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
                       (uint32_t)(now - p->approach_center_ms) < JUNCTION_CENTER_MEMORY_MS &&
                       d >= p->approach_center_cm &&
                       d - p->approach_center_cm <= JUNCTION_CENTER_MEMORY_CM;
        if (!history) unbind_bar_hold(p);
        if (d - p->clear_cm < ROUTE_CLEAR_POSE_CM || ((!route_is_narrow_line(o) || branch) && !history))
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
    if (p->post_turn_slow && !p->passing_junction && action != STRAIGHT) {
        size_t next_idx = p->lap_boundary ? 0U : p->index + 1U;
        float ref_h = (s.action == HEXAGON || arc_row) ? p->line_exit_heading_rad
                                                       : (p->entry_heading + route_turn_target_rad(p));
        if (p->pose_valid && next_idx < p->count && p->steps[next_idx].segment_length_cm > 0.0f) {
            float px = next_idx > 0U ? p->waypoint_x_cm[next_idx - 1U] : p->start_x_cm;
            float py = next_idx > 0U ? p->waypoint_y_cm[next_idx - 1U] : p->start_y_cm;
            float dx = p->waypoint_x_cm[next_idx] - px, dy = p->waypoint_y_cm[next_idx] - py;
            if (fast_hypot(dx, dy) > 1e-3f) ref_h = atan2f(dy, dx) - p->start_heading_rad;
        }
        bool next_dashed = next_idx < p->count && route_scenario_dashed_row(&p->steps[next_idx]);
        if (adjacent && post_turn_sample_ok(o, h, ref_h, next_dashed)) {
            if (p->post_turn_samples < LINE_CONFIRM_SAMPLES) ++p->post_turn_samples;
        } else {
            p->post_turn_samples = 0;
        }
    }
    if (p->pose_mode && d - p->clear_cm >= ROUTE_CLEAR_POSE_CM) {
        complete_clear(p, d, h, now);
        return;
    }
    if (!p->pose_mode) {
        bool clear = route_is_clear_line(p, o);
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
