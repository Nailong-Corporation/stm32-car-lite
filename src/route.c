#include "route.h"
#include "motion_config.h"
#include "braking_planner.h"
#include "fast_math.h"
#include <math.h>
#include <string.h>

/* Explicit short links only: geometry in the table is never inferred from a
 * normal segment's trigger distance. Bounds include the preceding pivot. */
#define SHORT_LINK_MIN_CM 20.0f
#define SHORT_LINK_MAX_CM 40.0f
#define SHORT_LINK_MAX_LATERAL_CM 14.0f /* faster pivots project more lateral drift */
#define SHORT_LINK_MAX_HEADING_RAD 0.30f
#define SHORT_LINK_TIMEOUT_MS 6000U
static bool right_angle_step(RouteStep s)
{
    return s.action==LEFT || s.action==RIGHT ||
        (s.action==CUSTOM_TURN && fabsf(fabsf(s.angle_deg)-90.0f)<0.001f);
}
static bool ordinary_right_angle(RouteStep s)
{
    return !s.corner_arc_enabled && right_angle_step(s);
}
/* 滚动转弯适用行：仅普通转向角（LEFT/RIGHT/15°~180° CUSTOM_TURN），且本段与下一段
 * 都不是显式短连接（短连接仍用枢轴）；出弯段已知正长度时至少需留出 2R+margin 直线。 */
static bool corner_arc_row(const RouteStep *s,const RouteStep *next)
{
    if(!s || !s->corner_arc_enabled) return false;
    if(!(CORNER_ARC_RADIUS_CM>WHEEL_TRACK_CM*0.5f)) return false;
    if(s->short_link_cm>0.0f) return false;
    if(next && next->short_link_cm>0.0f) return false;
    if(next && next->segment_length_cm>0.0f &&
       next->segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM <
       2.0f*CORNER_ARC_RADIUS_CM+CORNER_ARC_MIN_LEG_MARGIN_CM) return false;
    if(s->action==LEFT || s->action==RIGHT) return true;
    return s->action==CUSTOM_TURN && fabsf(s->angle_deg)>=15.0f && fabsf(s->angle_deg)<=180.0f;
}
static float fast_hypot(float x,float y) { return sqrtf(x*x+y*y); }
static float fast_tanf(float x) { return sinf(x)/cosf(x); }
static float wrap_rad(float a) { return atan2f(sinf(a),cosf(a)); }
static void fail(RoutePlanner *p, RouteFailure reason)
{
    if (p->failure == ROUTE_FAILURE_NONE) p->failure = reason;
    p->state = ROUTE_FAILED;
}
bool route_dashed_hold(const RoutePlanner *p)
{
    if(!p || p->index>=p->count) return false;
    if(route_scenario_dashed_row(&p->steps[p->index])) return true;
    return p->index+1<p->count && route_scenario_dashed_row(&p->steps[p->index+1]);
}
bool route_entering_dashed_row(const RoutePlanner *p)
{
    if(!p || p->passing_junction || p->lap_boundary || p->index+1U>=p->count) return false;
    return route_scenario_dashed_row(&p->steps[p->index+1U]);
}
float route_turn_exit_heading_rad(const RoutePlanner *p)
{
    if(!p || p->index>=p->count) return 0.0f;
    float nominal=p->entry_heading+route_turn_target_rad(p);
    if(route_entering_dashed_row(p) && p->pose_mode && p->pose_valid) {
        size_t next_idx=p->index+1U;
        if(p->steps[next_idx].segment_length_cm>0.0f) {
            float px=p->waypoint_x_cm[p->index];
            float py=p->waypoint_y_cm[p->index];
            float dx=p->waypoint_x_cm[next_idx]-px;
            float dy=p->waypoint_y_cm[next_idx]-py;
            if(hypotf(dx,dy)>1e-3f) {
                float seg_h=atan2f(dy,dx)-p->start_heading_rad;
                float delta=wrap_rad(seg_h-nominal);
                if(fabsf(delta)<=0.35f) return nominal+delta;
            }
        }
    }
    return nominal;
}
bool route_is_narrow_line(GrayObservation o)
{
    return o.kind == GRAY_VALID && o.region_count == 1 && o.white_count > 0 &&
           o.white_count <= SENSOR_MAX_REGION_WIDTH;
}
bool route_is_clear_line(const RoutePlanner *p,GrayObservation o)
{
    if(!route_is_narrow_line(o)) return false;
    return route_current_action(p)!=STRAIGHT ||
        (fabsf(o.position)<=JUNCTION_CENTER_LIMIT && o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH);
}
bool route_bar_hold_active(const RoutePlanner *p,float d)
{
    if(p->index>=p->count || p->bar_hold_state==ROUTE_BAR_HOLD_NONE ||
       p->bar_hold_index!=p->index || p->bar_hold_complete) return false;
    bool phase=p->state==ROUTE_FOLLOW || p->state==ROUTE_CANDIDATE ||
        p->state==ROUTE_BRAKING || (p->state==ROUTE_CLEARING && p->passing_junction) ||
        (p->state==ROUTE_EXECUTING && p->turn_approaching);
    return phase && d>=p->bar_hold_origin_cm &&
        d-p->bar_hold_origin_cm<p->steps[p->index].turn_approach_cm;
}
static void unbind_bar_hold(RoutePlanner *p)
{
    if(p->bar_hold_state==ROUTE_BAR_HOLD_PENDING || p->bar_hold_state==ROUTE_BAR_HOLD_SIDE)
        p->bar_hold_state=ROUTE_BAR_HOLD_PASS;
}
/* 横杠什么时候是“本行的角点”而不是路过的印刷元件：只有枢轴起点
 * （横杠首帧 + 本行直走距离）把 24 cm 前伸杆带到段末时才算。
 * 角点三极管的横杠在探头到达角点时被看到，车轴还在角点后约 24 cm，
 * 因此门禁（段末 − ROUTE_GATE_LOOKAHEAD_CM）常常比横杠首帧晚几厘米；
 * 若此时按“通过型节点”丢弃，横杠又只出现这一次，本行动作永远不会授权
 * （实车方案 1 第 3 行：横杠 152.4、门禁 157.15，之后盲行 30 cm 停车）。
 * 反过来，行中段的印刷电阻端壁（如方案 1 第 16 行的 R19）离段末更远，
 * 其枢轴起点带不到段末，仍按通过型计数，不会提前起转。 */
static bool bar_marks_corner(const RoutePlanner *p)
{
    if(p->bar_hold_state!=ROUTE_BAR_HOLD_PENDING || p->bar_hold_index!=p->index) return false;
    const RouteStep *s=&p->steps[p->index];
    if(s->segment_length_cm<=0.0f || s->turn_approach_cm<=0.0f) return false;
    /* R17 and its adjacent corner need separate node evidence. Changing the
     * hold distance must not promote the resistor before the distance gate. */
    if(route_scenario_close_corner(s)) return false;
    float pivot=p->bar_hold_origin_cm+s->turn_approach_cm;
    if(pivot+GRAY_FORWARD_OFFSET_CM<
       p->origin_cm+s->segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM) return false;
    return route_target_ready(p,pivot,false);
}
bool route_bar_hold_caps_speed(const RoutePlanner *p,float d)
{
    if(p->index>=p->count) return true;
    const RouteStep *s=&p->steps[p->index];
    if(s->junction_count<ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS) return true;
    if(p->state==ROUTE_EXECUTING || p->state==ROUTE_BRAKING ||
       p->bar_hold_state==ROUTE_BAR_HOLD_TARGET) return true;
    if(bar_marks_corner(p)) return true;
    return p->bar_hold_state==ROUTE_BAR_HOLD_PENDING && route_target_ready(p,d,true);
}
static void update_bar_hold(RoutePlanner *p,GrayObservation o,float d,float h,uint32_t now)
{
    RouteStep s=p->steps[p->index];
    bool phase=p->state==ROUTE_FOLLOW || p->state==ROUTE_CANDIDATE ||
        (p->state==ROUTE_CLEARING && p->passing_junction) ||
        (p->state==ROUTE_EXECUTING && p->turn_approaching) || p->state==ROUTE_BRAKING;
    bool eligible=s.turn_approach_cm>0 && !s.corner_arc_enabled && s.short_link_cm==0 &&
        (s.action==LEFT || s.action==RIGHT || s.action==CUSTOM_TURN);
    if(!eligible || !phase || p->bar_hold_index!=p->index) {
        p->bar_hold_state=ROUTE_BAR_HOLD_NONE;p->bar_hold_clear_count=0;
    }
    if(p->bar_hold_state!=ROUTE_BAR_HOLD_NONE) {
        if(!p->bar_hold_complete) {
            if((uint32_t)(now-p->bar_hold_ms)>=JUNCTION_APPROACH_TIMEOUT_MS) {
                fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return;
            }
            if(d-p->bar_hold_origin_cm>=s.turn_approach_cm) p->bar_hold_complete=true;
        }
        if(p->bar_hold_complete) {
            bool center=p->state==ROUTE_FOLLOW && route_is_narrow_line(o) &&
                o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
                fabsf(o.position)<=JUNCTION_CENTER_LIMIT &&
                (uint32_t)(now-p->last_sample_ms)<=CONTROL_MAX_INTERVAL_MS;
            if(!center) p->bar_hold_clear_count=0;
            else if(p->bar_hold_clear_count<LINE_CONFIRM_SAMPLES) ++p->bar_hold_clear_count;
            if(p->bar_hold_clear_count>=LINE_CONFIRM_SAMPLES &&
               p->bar_hold_state!=ROUTE_BAR_HOLD_PENDING)
                p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
        }
        /* A full transverse bar may follow the partial edge of the SAME live
         * candidate. Give it its own anchor; a cancelled or confirmed passage
         * has already become PASS and cannot lend an old symbol to a corner. */
        if(p->bar_hold_state==ROUTE_BAR_HOLD_SIDE && !p->bar_hold_complete &&
           p->state==ROUTE_CANDIDATE && o.line_mask==0xffU &&
           (uint32_t)(now-p->last_sample_ms)<=CONTROL_MAX_INTERVAL_MS)
            p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
        else return;
    }
    /* Steering freezes on the first filtered bar; node confirmation remains
     * independent. An early bar can never be reused after the distance gate. */
    if(!eligible || !phase || p->state==ROUTE_BRAKING || p->state==ROUTE_EXECUTING) return;
    bool full_bar=o.line_mask==0xffU;
    /* A side-on transistor first covers only part of the bar (field: 0x1f,
     * then 0x0f). Hold before its V arm becomes an ordinary narrow line.
     * This partial observation can only grant passage, never a corner anchor. */
    bool pass_branch=!p->post_turn_slow && !route_target_ready(p,d,true) &&
        o.white_count>=4 && route_gray_shows_branch(o);
    if(!full_bar && !pass_branch) return;
    p->bar_hold_index=p->index;p->bar_hold_origin_cm=d;p->bar_hold_heading_rad=h;
    p->bar_hold_ms=now;p->bar_hold_clear_count=0;p->bar_hold_complete=false;
    p->bar_hold_state=p->state==ROUTE_CLEARING?ROUTE_BAR_HOLD_PASS:
        full_bar?ROUTE_BAR_HOLD_PENDING:ROUTE_BAR_HOLD_SIDE;
}
static bool separated_center_branch(GrayObservation o)
{
    /* Two regions with a center-bearing group and a disjoint outer branch.
     * Three isolated/noisy regions (e.g.0x99), lone edges and loss do not qualify. */
    return o.region_count==2 && o.white_count>=3 && (o.line_mask&0x18U)!=0 &&
        (o.line_mask&0xc3U)!=0;
}
static uint8_t branch_sides(GrayObservation o)
{
    unsigned left=o.line_mask&0x07U,right=(o.line_mask>>5U)&0x07U;
    return (uint8_t)((left && (left&(left-1U)) ? 1U:0U) |
                     (right && (right&(right-1U)) ? 2U:0U));
}
static uint8_t separated_sides(GrayObservation o)
{
    if(!separated_center_branch(o)) return 0;
    /* Grow the center-bearing component; a neighboring channel belongs to
     * the main line, not an independent opposite-side branch. */
    uint8_t center=o.line_mask&0x18U;
    for(unsigned i=0;i<7;++i)
        center|=o.line_mask&(uint8_t)((center<<1U)|(center>>1U));
    if(!(center&(uint8_t)(center-1U))) return 0; /* center group needs two channels */
    uint8_t outer=o.line_mask&(uint8_t)~center;
    return (uint8_t)(((outer&0x03U)?1U:0U)|((outer&0xc0U)?2U:0U));
}
static JunctionEvidence junction_shape(GrayObservation o,uint8_t *sides)
{
    *sides=0;
    /* 印刷电阻也是计数节点；与真实支路共用连续帧、位移和离口去重。
     * 图形穿越保持航向的分类仍由巡线层独立使用，不否决这里的节点。 */
    bool hollow=o.region_count==2 && o.white_count>=2 &&
        (o.line_mask&0x18U)==0 && (o.line_mask&0x07U) && (o.line_mask&0xe0U);
    if((o.region_count==2 && o.white_count>=3) || hollow) {
        *sides=(uint8_t)(((o.line_mask&0x07U)?1U:0U)|((o.line_mask&0xe0U)?2U:0U));
        if(!*sides) *sides=3U;
        return JUNCTION_EVIDENCE_SEPARATED;
    }
    uint8_t separated=separated_sides(o);
    if(separated) {*sides=separated;return JUNCTION_EVIDENCE_SEPARATED;}
    /* 未满足图形证据的多区域不计数；单区域宽横边和侧分支均可计数。 */
    if(o.region_count!=1) return JUNCTION_EVIDENCE_NONE;
    *sides=branch_sides(o);
    /* 空心电阻横边通常只覆盖居中四路，不一定触及最外侧两路。 */
    if(o.white_count>=4 && (o.line_mask&0x18U)==0x18U && !*sides) *sides=3U;
    if(*sides && (o.line_mask&0x18U) && o.white_count>=3)
        return JUNCTION_EVIDENCE_CENTER_BRANCH;
    /* 2026-11-06: a narrow line with only an outer group (no central pair) is
     * a printed symbol's V arm / resistor cap, not a branch; the old weak EDGE
     * node is retired so symbols cannot authorize or miscount junctions. */
    *sides=0;
    return JUNCTION_EVIDENCE_NONE;
}
/* 巡线层的“这一帧是不是合并进来的支路”：与路由计数共用同一形状分型，避免两处
 * 规则漂移。单区域但带“中心两路 + 侧支”，或两区域/空心图形，都表示杆下不只是
 * 本行那一条线。2026-11-10 实车（方案 4 第 11 行）：环岛右侧顶点处环岛斜边与主线
 * 合并成 0x70(position=+3)，旧实现把它当窄线交给位置 PID，质心偏向支路一侧，
 * 车被带进环岛，之后位姿/路径对不上并丢线。 */
bool route_gray_shows_branch(GrayObservation o)
{
    uint8_t sides=0;
    return junction_shape(o,&sides)!=JUNCTION_EVIDENCE_NONE && sides!=0;
}
static void reset_evidence(RoutePlanner *p, uint32_t now)
{
    p->next_segment_origin_valid=false;
    p->candidate_count=p->exit_count=p->approach_center_count=0;
    p->have_approach_center=p->exit_candidate_pending=false;
    p->turn_capturing=p->corner_arc_complete=false;
    p->arc_active=false;p->arc_anchor_valid=false;
    p->arc_roll_cm=0.0f;p->arc_progress_rad=0.0f;
    p->arc_radius_err_cm=0.0f;p->arc_diff_slew_cm_s=0.0f;
    p->arc_desired_heading_rad=p->entry_heading;
    p->arc_base_heading_rad=p->entry_heading;
    p->arc_corner_cm=p->entry_cm;
    p->arc_start_cm=p->entry_cm;
    p->arc_outer_cm_s=p->steps && p->index<p->count
        ? fminf(p->steps[p->index].turn_speed,WHEEL_TARGET_MAX_CM_S)
        : CORNER_ARC_SPEED_CM_S;
    p->arc_diff_cm_s=0.0f;
    p->arc_lateral_cm=0.0f;p->arc_along_cm=0.0f;p->arc_across_cm=0.0f;
    p->arc_heading_err_rad=0.0f;p->arc_yaw_rate_rad_s=0.0f;
    p->arc_last_heading=p->entry_heading;p->arc_settle_rad=CORNER_ARC_SETTLE_RAD;
    p->arc_exit_lead_rad=0.0f;
    p->turn_rewind_active=p->turn_rewind_pending=false;
    p->line_exit_confirmed=p->turn_ended_on_line=p->capture_line_seen=false;
    p->capture_line_samples=0;p->turn_exit_search=false;
    p->exit_component_extension_used=false;
    p->next_junction_samples=0;p->candidate_separated=false;
    p->turn_branch_samples=0;p->turn_branch_sides=0;
    p->line_confirmed_exit_used=false;
    p->candidate_kind=JUNCTION_EVIDENCE_NONE;p->candidate_sides=0;
    p->next_junction_sides=0;
    p->candidate_reject=JUNCTION_REJECT_NONE;
    p->previous_line_valid=false;p->smooth_edge_sides=0;
    p->component_recovery_active=p->component_recovery_used=false;
    p->component_recovery_line_samples=0;
    p->last_sample_ms=now;
    p->hexagon=(HexagonNavigation){0};
}
/* Default scenario anchor: the production track's P(0,110) heading north.
 * A route table can override this with a strong definition (see route_table.c).
 * 2026-11-11: 方案 8（环岛单独测试）必须锚在环岛北侧入口，否则 HEXAGON 的
 * 固定环岛中心 (310,165) 与车相距约 380 cm：入环阶段只允许直行 35 cm，
 * 必然报 ENTRY_SPEED 后丢线停车，车根本进不了环岛。 */
__attribute__((weak)) const RouteStartPose *route_scenario_start_pose(void)
{
    static const RouteStartPose pose={ROUTE_START_X_CM,ROUTE_START_Y_CM,
        ROUTE_START_HEADING_RAD};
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
void route_init(RoutePlanner *p, const RouteStep *steps, size_t count,
                RouteStopCallback callback, void *context)
{
    memset(p,0,sizeof(*p));
    p->steps=steps; p->count=count; p->repeat_count=ROUTE_REPEAT_COUNT;
    const RouteStartPose *start=route_scenario_start_pose();
    p->start_x_cm=start?start->x_cm:ROUTE_START_X_CM;
    p->start_y_cm=start?start->y_cm:ROUTE_START_Y_CM;
    p->start_heading_rad=start?start->heading_rad:ROUTE_START_HEADING_RAD;
    p->repeat_action=ROUTE_REPEAT_ACTION; p->stop_callback=callback; p->callback_context=context;
    /* 行数上限必须显式失败：旧实现只在 pose_valid 里比较 ROUTE_MAX_STEPS，
     * 表超过上限时位姿导航（圆弧/弯前包络/环岛校验）会被静默关掉。 */
    p->valid=steps!=NULL && count>0 && count<=ROUTE_MAX_STEPS;
    for(size_t i=0;p->valid && i<count;++i) {
        RouteStep s=steps[i];
        p->valid=(s.junction_count>0 || s.segment_length_cm>0) && (unsigned)s.action<=(unsigned)HEXAGON &&
            s.cruise_speed>0 && s.cruise_speed<=WHEEL_TARGET_MAX_CM_S &&
            isfinite(s.turn_speed) && s.turn_speed>0 && s.turn_speed<=s.cruise_speed &&
            isfinite(s.turn_approach_cm) && s.turn_approach_cm>=0 &&
            isfinite(s.segment_length_cm) && s.segment_length_cm>=0 &&
            (s.segment_length_cm==0 || (BRAKING_CALIBRATION_CONFIRMED &&
             isfinite(BRAKING_SAFE_DECEL_CM_S2) && BRAKING_SAFE_DECEL_CM_S2>0)) &&
            (s.action!=CUSTOM_TURN || (isfinite(s.angle_deg) && s.angle_deg!=0 && fabsf(s.angle_deg)<=360)) &&
            (s.action!=HEXAGON || (isfinite(s.angle_deg) &&
             fabsf(s.angle_deg)>=60.0f && fabsf(s.angle_deg)<=HEXAGON_MAX_ANGLE_DEG &&
             !s.corner_arc_enabled)) &&
            (s.action!=STOP || i==count-1) &&
            (!s.corner_arc_enabled ||
             (isfinite(CORNER_ARC_RADIUS_CM) && CORNER_ARC_RADIUS_CM>WHEEL_TRACK_CM*.5f)) &&
            isfinite(s.short_link_cm) && (s.short_link_cm==0 ||
             (i>0 && s.short_link_cm>=SHORT_LINK_MIN_CM && s.short_link_cm<=SHORT_LINK_MAX_CM &&
              ordinary_right_angle(s) && right_angle_step(steps[i-1])));
    }
    if(p->valid && steps[count-1].action!=STOP) p->valid=false;
    p->state=p->valid?ROUTE_FOLLOW:ROUTE_FAILED;
    p->failure=p->valid?ROUTE_FAILURE_NONE:ROUTE_FAILURE_INVALID;
}
void route_start(RoutePlanner *p,float d,uint32_t now)
{
    p->close_corner_tracking=false;
    p->short_link_tracking=p->short_link_active=p->turn_approaching=false;
    p->arc_confirm_valid=p->arc_anchor_valid=false;
    p->arc_confirm_cm=p->arc_confirm_heading_rad=0.0f;
    p->bar_hold_state=ROUTE_BAR_HOLD_NONE;p->bar_hold_clear_count=0;
    p->post_turn_slow=false;p->post_turn_samples=0;
    p->arc_just_exited=false;p->arc_active=false;p->arc_exit_speed_cm_s=0.0f;
    /* Absolute corner waypoints: anchored start pose plus the cumulative table
     * chain (the table already subtracts the 5 cm margin, added back here). */
    {
        float wx=p->start_x_cm, wy=p->start_y_cm, wh=p->start_heading_rad;
        for(size_t i=0;i<p->count && i<ROUTE_MAX_STEPS;++i) {
            float len=p->steps[i].segment_length_cm>0.0f
                ? p->steps[i].segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM : 0.0f;
            wx+=len*cosf(wh); wy+=len*sinf(wh);
            p->waypoint_x_cm[i]=wx; p->waypoint_y_cm[i]=wy;
            wh+=(p->steps[i].angle_deg*(float)M_PI)/180.0f;
        }
    }
    p->index=0; p->completed_laps=0; p->junctions_seen=0;
    p->origin_cm=p->final_segment_origin_cm=d;
    p->segment_ms=now; p->passing_junction=p->lap_boundary=false;
    p->search_pending=p->stop_pending=p->callback_dispatched=false;
    p->final_segment_active=p->valid;
    p->navigation_warning=ROUTE_FAILURE_NONE;p->navigation_recoveries=0;
    p->failure=ROUTE_FAILURE_NONE;
    p->last_confirmed_kind=JUNCTION_EVIDENCE_NONE;
    p->candidate_restarts=p->smooth_edge_rejections=0;
    p->state=p->valid && isfinite(d)?ROUTE_FOLLOW:ROUTE_FAILED;
    if(p->state==ROUTE_FAILED) p->failure=ROUTE_FAILURE_INVALID;
    reset_evidence(p,now);
}
void route_set_speed(RoutePlanner *p,float left,float right)
{ p->measured_left_cm_s=left; p->measured_right_cm_s=right; }
/* 最终轮停车，其余轮从入口形状判断开始就使用闭合动作。 */
static bool another_lap(const RoutePlanner *p)
{
    return p->repeat_count == 0U || p->completed_laps < p->repeat_count - 1U;
}
Action route_current_action(const RoutePlanner *p)
{
    if (p->passing_junction) return STRAIGHT;
    Action action = p->steps[p->index].action;
    if (action == CUSTOM_TURN || action == HEXAGON) return p->steps[p->index].angle_deg < 0.0f ? LEFT : RIGHT;
    return action == STOP && (p->lap_boundary || another_lap(p)) ? p->repeat_action : action;
}

/* 普通左右转、闭合左右转及配置角 CUSTOM_TURN 共用切角。 */
bool route_uses_corner_arc(const RoutePlanner *p)
{
    return !p->passing_junction &&
        corner_arc_row(&p->steps[p->index], p->index+1<p->count ? &p->steps[p->index+1] : NULL) &&
        fabsf(route_turn_target_rad(p)) > 0.0f;
}


/* 编码器航向本身右转为正，不对 ±180°/360° 取模，以保留实际转动方向与圈数。 */
float route_turn_target_rad(const RoutePlanner *p)
{
    if (p->steps[p->index].action == CUSTOM_TURN || p->steps[p->index].action == HEXAGON)
        return p->steps[p->index].angle_deg * (JUNCTION_TURN_TARGET_RAD / 90.0f);
    Action action = route_current_action(p);
    return action == LEFT ? -JUNCTION_TURN_TARGET_RAD :
           action == RIGHT ? JUNCTION_TURN_TARGET_RAD : 0.0f;
}

float route_turn_threshold_rad(const RoutePlanner *p, float threshold)
{
    if(p->steps[p->index].action==HEXAGON)
        return fabsf(route_turn_target_rad(p))+HEXAGON_OVERANGLE_RAD;
    if (p->steps[p->index].action != CUSTOM_TURN) return threshold;
    float target = fabsf(route_turn_target_rad(p));
    /* 自定义角度正常退出须到达目标；慢扫/捕获/过转沿用直角参数的角度余量。
     * 小角度按比例压缩，避免门槛为负。 */
    if (threshold == JUNCTION_TURN_MIN_RAD) return target;
    if (threshold > JUNCTION_TURN_TARGET_RAD)
        return target + threshold - JUNCTION_TURN_TARGET_RAD;
    return fmaxf(target + threshold - JUNCTION_TURN_TARGET_RAD,
                 target * threshold / JUNCTION_TURN_TARGET_RAD);
}

uint32_t route_action_timeout_ms(const RoutePlanner *p)
{
    if(p->steps[p->index].action==HEXAGON && !p->passing_junction) return HEXAGON_ACTION_TIMEOUT_MS;
    if (route_current_action(p) == STRAIGHT) return JUNCTION_STRAIGHT_TIMEOUT_MS;
    float scale = fmaxf(1.0f, fabsf(route_turn_target_rad(p)) / JUNCTION_TURN_TARGET_RAD);
    float v=(float)JUNCTION_ACTION_TIMEOUT_MS*scale;
    uint32_t t=(uint32_t)v;
    return (float)t<v ? t+1U : t;
}


/* Old automatic retry could erase junction identity; only explicit START can reset it. */
bool route_resume(RoutePlanner *p,RouteState phase,float d,float h,uint32_t now)
{ (void)p;(void)phase;(void)d;(void)h;(void)now;return false; }
/* 表内正值是确认路口后的直走总距离；零值兼容未配置此列的旧表。 */
static float row_pivot_approach_cm(const RoutePlanner *p)
{
    float approach=p->steps[p->index].turn_approach_cm;
    return approach>0.0f?approach:TURN_PIVOT_APPROACH_CM;
}
/* 表内标记的 R17/Q18/Q22 特例：用本段原点定位转角，不依赖元件横线
 * 的出现位置。本段原点已保留前一弯的出口方向位移；本次转弯还须单独
 * 预留单轮枢轴的前移量。内轮停、外轮前进时，轮轴中心的理想半径为 track/2，
 * 90° 会沿入口方向再移动 track/2；若到角点才起转，出口就平行错开约 7 cm。
 * 因此起转目标在角点前半轮距。只改本行接近段，不改变距离门禁和表值。 */
static bool close_corner_row(const RouteStep *s)
{
    return route_scenario_close_corner(s);
}
/* 三极管角点（表内 45/245 cm 且第 9 列为三极管直走距离）再提前
 * TRANSISTOR_PIVOT_LEAD_CM 起转：实车枢轴中心仍会过三极管中心几厘米。
 * 95 cm 的 R17 行有自己的授权特例，不在这里改。 */
static bool transistor_lead_row(const RouteStep *s)
{
    if(!s) return false;
    if(s->segment_length_cm!=45.0f && s->segment_length_cm!=245.0f) return false;
    return s->turn_approach_cm>=TRANSISTOR_PIVOT_APPROACH_MIN_CM;
}
/* 单轮枢轴结束时对齐几何出口；迟到授权只把剩余接近距离钳到零。
 * 提前量只移动起转点，不改变段距门禁与角点记账（anchor 处加回）。 */
static float close_corner_approach_cm(const RoutePlanner *p,float d)
{
    const RouteStep *s=&p->steps[p->index];
    if(s->segment_length_cm<=0.0f) return 0.0f;
    float corner=p->origin_cm+s->segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
    float pivot=corner-WHEEL_TRACK_CM*.5f;
    if(transistor_lead_row(s)) {
        /* 长行（>=200 cm，顶边 245 cm 至 Q22）才用“确认点 + 16.85 cm”定位：
         * 累积里程误差随行长增长，245 cm 行的确认点会被估得偏早；短行
         * （Q16/Q18 45 cm，紧接上一角点）仍用几何“角点前半个轮距”，
         * 否则会把 Q16 提前约 6 cm 而过不去（2026-11-12 实车反馈）。 */
        if(s->segment_length_cm>=200.0f) {
            float node_pivot=d+TRANSISTOR_NODE_APPROACH_MAX_CM-TRANSISTOR_PIVOT_LEAD_CM;
            if(node_pivot<pivot) pivot=node_pivot;
        }
    }
    return fmaxf(0.0f,pivot-d);
}
static void begin_action(RoutePlanner *p,float d,float h,uint32_t now)
{
    bool configured=p->steps[p->index].turn_approach_cm>0.0f;
    float approach_origin=configured && p->state==ROUTE_BRAKING?p->entry_cm:d;
    float approach_heading=configured && p->state==ROUTE_BRAKING?p->entry_heading:h;
    if(configured && p->bar_hold_state==ROUTE_BAR_HOLD_TARGET &&
       p->bar_hold_index==p->index && !p->short_link_active) {
        approach_origin=p->bar_hold_origin_cm;approach_heading=p->bar_hold_heading_rad;
    }
    p->state=ROUTE_EXECUTING; p->phase_ms=now;
    p->entry_cm=d;
    if(!p->short_link_active) p->entry_heading=approach_heading;
    p->action_start_heading=p->entry_heading;
    p->turn_approach_origin_cm=approach_origin;
    p->turn_approach_cm=fmaxf(0.0f,
        row_pivot_approach_cm(p)-(!configured && p->pose_mode?p->pose_trigger_late_cm:0.0f));
    if(configured && !p->short_link_active && close_corner_row(&p->steps[p->index])) {
        p->turn_approach_origin_cm=approach_origin=d;
        p->turn_approach_cm=close_corner_approach_cm(p,d);
    }
    bool uses_arc=route_uses_corner_arc(p);
    if(uses_arc) p->turn_approach_cm=0.0f;
    /* Explicit distances also apply to non-90 degree custom turns. The
     * approach controller holds the confirmed entry heading across symbols. */
    p->turn_approaching=!p->passing_junction && !uses_arc &&
        p->steps[p->index].action!=HEXAGON &&
        route_current_action(p)!=STRAIGHT && route_current_action(p)!=STOP &&
        (configured || fabsf(fabsf(route_turn_target_rad(p))-JUNCTION_TURN_TARGET_RAD)<0.0001f);
    bool have_confirm=p->arc_confirm_valid;
    float confirm_cm=p->arc_confirm_cm;
    float confirm_h=p->arc_confirm_heading_rad;
    float confirm_x=p->arc_confirm_x_cm, confirm_y=p->arc_confirm_y_cm;
    p->arc_confirm_valid=false;
    if(uses_arc && have_confirm) {
        p->entry_heading=confirm_h;
        p->action_start_heading=confirm_h;
    }
    reset_evidence(p,now);
    if(uses_arc) {
        float hbase=p->entry_heading;
        /* 仅当入弯实测航向已接近计划轴（<= POST_TURN_ALIGNED_HEADING_RAD ≈ 2.86°）时才吸附，
         * 避免 2026-11-19 DAP 现场（入弯偏差 -10.8°）被吸附后入弧前反向打舵且少转 11.5° 提前退出。 */
        if(p->pose_cross_valid &&
           fabsf(wrap_rad(p->pose_seg_heading_rad-p->entry_heading))<=POST_TURN_ALIGNED_HEADING_RAD)
            hbase=p->entry_heading+wrap_rad(p->pose_seg_heading_rad-p->entry_heading);
        float extra_lead = (p->steps[p->index].turn_approach_cm >= TRANSISTOR_PIVOT_APPROACH_MIN_CM)
            ? fmaxf(0.0f, p->steps[p->index].turn_approach_cm - TRANSISTOR_PIVOT_APPROACH_MIN_CM)
            : 0.0f;
        /* 随 GRAY_FORWARD_OFFSET_CM 自动联动（不再强行抬高到 R+4 cm），适配 12.5 cm 短探头。 */
        float corner_lead_cm = fmaxf(CORNER_ARC_RADIUS_CM,
            GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM) + extra_lead;
        float base_confirm_cm=have_confirm?confirm_cm:d;
        p->arc_base_heading_rad=hbase;
        p->arc_desired_heading_rad=hbase;
        p->arc_last_heading=h;
        p->arc_corner_cm=base_confirm_cm+corner_lead_cm;
        p->arc_start_cm=d;
        if(p->pose_valid) {
            float ax=have_confirm && isfinite(confirm_x) ? confirm_x : p->pose_axle_x_cm;
            float ay=have_confirm && isfinite(confirm_y) ? confirm_y : p->pose_axle_y_cm;
            if(isfinite(ax) && isfinite(ay)) {
                float wh0=hbase+p->start_heading_rad;
                float ux=cosf(wh0), uy=sinf(wh0);
                /* 结合惯导 waypoint 校正角点前伸距：若 INS waypoint 与本地确认点一致（偏差 <= 5 cm），
                 * 不允许角点 K 超出 INS waypoint，消除确认滞后导致的整体外冲。 */
                if(p->index<p->count) {
                    float wp_ahead=(p->waypoint_x_cm[p->index]-ax)*ux+
                                   (p->waypoint_y_cm[p->index]-ay)*uy;
                    if(wp_ahead>=CORNER_ARC_RADIUS_CM &&
                       fabsf(wp_ahead-corner_lead_cm)<=5.0f &&
                       wp_ahead<corner_lead_cm) {
                        corner_lead_cm=wp_ahead;
                        p->arc_corner_cm=base_confirm_cm+corner_lead_cm;
                    }
                }
                p->arc_anchor_x_cm=ax+corner_lead_cm*ux;
                p->arc_anchor_y_cm=ay+corner_lead_cm*uy;
                p->arc_anchor_valid=true;
            }
        }
    }
    if(!p->passing_junction) {
        p->post_turn_slow=false;
        p->post_turn_samples=0;
    }
    p->last_arc_ms=now;p->arc_just_exited=false;p->arc_exit_speed_cm_s=0.0f;
    if(p->steps[p->index].action==HEXAGON && !p->passing_junction) {
        p->hexagon=(HexagonNavigation){.state=HEXAGON_ENTERING,
            .phase_ms=now,.action_ms=now,.line_ms=now,.phase_cm=d,.line_cm=d,.branch_cm=d,
            .hold_heading=h,.target_heading=h,.use_line=false,.turning=false,
            .speed_cm_s=fminf(p->steps[p->index].turn_speed,WHEEL_TARGET_MAX_CM_S)};
    }
}
static float entry_speed_limit_at(const RoutePlanner *p,size_t index,bool active_action)
{
    (void)active_action;
    return fminf(p->steps[index].turn_speed,WHEEL_TARGET_MAX_CM_S);
}
float route_entry_speed_limit(const RoutePlanner *p)
{ return entry_speed_limit_at(p,p->index,true); }
static bool entry_speed_ready(const RoutePlanner *p)
{
    float limit=route_entry_speed_limit(p);
    return fabsf(p->measured_left_cm_s)<=limit && fabsf(p->measured_right_cm_s)<=limit;
}
static void accept_target(RoutePlanner *p,float d,float h,uint32_t now)
{
    if(p->steps[p->index].action==STOP) {
        bool repeat=another_lap(p);
        if(p->completed_laps<UINT32_MAX) ++p->completed_laps;
        if(!repeat) { p->state=ROUTE_FINISHED;p->stop_pending=true;return; }
        p->lap_boundary=true;
    }
    begin_action(p,d,h,now);
}
static bool adjacent_close_or_hexagon(const RouteStep *next)
{
    return next && (close_corner_row(next) || next->action==HEXAGON);
}
static void anchor_next_segment(RoutePlanner *p,float d,uint32_t now)
{
    p->next_segment_origin_cm=d;p->next_segment_ms=now;
    /* Marked rows描述角点到角点的段距，不从离口确认点量起。只保留实测
     * 出口轴位移；本行的接近段与整段弧长都不算距离。普通行的原点保持
     * “离口确认点”语义（用户表按此标定；2026-11-12 改成角点后 R19 这类
     * 行内装饰件落进门禁窗口，出现提前左转，故回退）。 */
    if(p->close_corner_tracking && p->index+1<p->count &&
       adjacent_close_or_hexagon(&p->steps[p->index+1])) {
        p->next_segment_origin_cm-=p->short_link_forward_cm;
        /* 本行用了三极管提前量就把它加回原点：提前量只移动起转点，
         * 不改变“角点到角点”的段距记账，否则后续每行都会累计前移。 */
        if(transistor_lead_row(&p->steps[p->index]))
            p->next_segment_origin_cm+=TRANSISTOR_PIVOT_LEAD_CM;
        p->close_corner_tracking=false;
    } else if(!p->passing_junction && route_uses_corner_arc(p)) {
        /* 滚动圆弧出弯切点在角点后约 R·tan(|Δψ|/2)（90° 时 13 cm），
         * 比单轮枢轴（track/2 = 7 cm）多沿出弯段前进了 extra_out，
         * 回退下一段原点以对齐路径表的枢轴段距基准。 */
        float R=CORNER_ARC_RADIUS_CM;
        float half_t=0.5f*fminf(fabsf(route_turn_target_rad(p)),2.6f);
        float arc_out=(p->pose_valid && p->arc_anchor_valid)
            ? p->arc_along_cm : (R*fast_tanf(half_t));
        float extra_out=fminf(R+4.0f,fmaxf(0.0f,arc_out-WHEEL_TRACK_CM*0.5f));
        p->next_segment_origin_cm-=extra_out;
    }
    p->next_segment_origin_valid=true;p->search_pending=false;
}
static void start_pivot_tracking(RoutePlanner *p,float d,float h,uint32_t now)
{
    p->short_link_active=false;
    bool pivot_right_angle=right_angle_step(p->steps[p->index]) && !route_uses_corner_arc(p);
    p->short_link_tracking=!p->passing_junction && p->index+1<p->count &&
        p->steps[p->index+1].short_link_cm>0 && pivot_right_angle;
    p->close_corner_tracking=p->pose_mode && !p->passing_junction &&
        p->index+1<p->count && adjacent_close_or_hexagon(&p->steps[p->index+1]) &&
        (pivot_right_angle || close_corner_row(&p->steps[p->index]));
    if(!p->short_link_tracking && !p->close_corner_tracking) return;
    p->short_link_heading=p->entry_heading+route_turn_target_rad(p);
    p->short_link_forward_cm=p->short_link_lateral_cm=0;
    p->short_link_last_cm=d;p->short_link_last_heading=h;p->short_link_ms=now;
}
static void begin_turn_exit_search(RoutePlanner *p,float d,uint32_t now);
static void enter_clear(RoutePlanner *p,float d,uint32_t now)
{
    if(p->short_link_tracking && !p->passing_junction && p->line_exit_confirmed &&
       p->index+1<p->count && p->steps[p->index+1].short_link_cm>0) {
        /* Pose completion also sets line_exit_confirmed without grey evidence.
         * An explicit link normally requires real-exit search first, EXCEPT when
         * the 24 cm forward sensor bar is already physically at or past the far
         * end of a 30 cm dead-end short link (e.g. (345,220)->(375,220)) where
         * no tape exists beyond the corner. */
        bool sensor_past_link=p->pose_mode &&
            p->short_link_forward_cm+GRAY_FORWARD_OFFSET_CM>=
            p->steps[p->index+1].short_link_cm-1.0f;
        bool blind_short_link=p->exit_count<LINE_CONFIRM_SAMPLES && sensor_past_link;
        if(p->exit_count<LINE_CONFIRM_SAMPLES && !blind_short_link) {
            begin_turn_exit_search(p,d,now);return;
        }
        if(fabsf(wrap_rad(p->line_exit_heading_rad-p->short_link_heading))>SHORT_LINK_MAX_HEADING_RAD) {
            p->short_link_tracking=false;
        } else {
            /* The preceding pivot's lateral motion measures its effective
             * turn footprint, including coast. Reuse it only on this explicit
             * link instead of pretending every moving turn has radius track/2. */
            /* 用户 2026-11-12（R25）：进入“y40 西行过 R25”那一行（表内 145 cm）的
             * 短连接转弯再提前 SHORT_LINK_TURN_EARLY_CM，让出弯探头落在电阻之前。
             * 其它短连接（Q13 25/30、Q22 链）保持原“半个轮距”几何。 */
            float early=0.0f;
            if(p->index+1<p->count &&
               (p->steps[p->index+1].segment_length_cm==145.0f ||
                p->steps[p->index+1].segment_length_cm==142.0f))
                early=SHORT_LINK_TURN_EARLY_CM;
            p->short_link_pivot_lead_cm=fmaxf(WHEEL_TRACK_CM*.5f-early,
                                              fabsf(p->short_link_lateral_cm));
            if(blind_short_link) {
                p->short_link_pivot_lead_cm=fminf(p->short_link_pivot_lead_cm,
                                                  SHORT_LINK_MAX_LATERAL_CM);
            }
            float link_rem=p->steps[p->index+1].short_link_cm-
                p->short_link_pivot_lead_cm-p->short_link_forward_cm;
            if(p->short_link_pivot_lead_cm>SHORT_LINK_MAX_LATERAL_CM ||
               (!blind_short_link && link_rem<1.0f)) {
                p->short_link_tracking=false;fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return;
            }
            ++p->index;p->junctions_seen=0;
            p->origin_cm=p->final_segment_origin_cm=d;p->segment_ms=now;
            begin_action(p,d,p->short_link_heading,now);
            p->short_link_active=true;
            if(blind_short_link) p->short_link_lateral_cm=0.0f;
            float remaining=fmaxf(0.0f,link_rem);
            p->turn_approach_origin_cm=d-(row_pivot_approach_cm(p)-remaining);
            return;
        }
    }
    p->state=ROUTE_CLEARING;
    if(!p->passing_junction && route_current_action(p)!=STRAIGHT) {
        p->post_turn_slow=p->pose_mode;
        p->post_turn_samples=0;
    } else if(!p->passing_junction) {
        p->post_turn_slow=false;
        p->post_turn_samples=0;
    }
    p->phase_ms=now;p->clear_cm=d;
    p->exit_count=0;p->exit_candidate_pending=false;
    p->turn_capturing=false;p->turn_ended_on_line=true;
    if(!p->passing_junction && route_current_action(p)!=STRAIGHT)
        anchor_next_segment(p,d,now);
    if(route_current_action(p)==STRAIGHT) {
        p->capture_line_ms=now;p->capture_line_cm=d;
    }
}
/* The estimated corner may drift when a real node authorizes a later turn.
 * Full angle ends the pivot, but never grants a short link without a real exit. */
static void begin_turn_exit_search(RoutePlanner *p,float d,uint32_t now)
{
    p->turn_exit_search=true;
    p->exit_component_extension_used=false;
    p->capture_line_ms=now;p->capture_line_cm=d;
    p->capture_line_samples=p->exit_count=0;p->exit_candidate_pending=false;
    p->short_exit_edge_side=p->short_exit_edge_samples=0;
    p->turn_capturing=p->capture_line_seen=p->line_exit_confirmed=false;
    p->turn_ended_on_line=false;p->turn_rewind_active=p->turn_rewind_pending=false;
    p->component_recovery_active=false;
}
static bool exit_component_row(const RoutePlanner *p)
{
    if(p->index+1>=p->count) return false;
    float next_len=p->steps[p->index+1].segment_length_cm;
    return next_len==145.0f || next_len==142.0f ||
           (p->steps[p->index].short_link_cm>0.0f &&
            (next_len==135.0f || next_len==65.0f));
}
static void update_turn_exit_search(RoutePlanner *p,GrayObservation o,float d,float h,
                                    uint32_t now,bool adjacent)
{
    /* 宽线（空心电阻 R25/R23/极板等）是可穿越图形，不是出口丢失：图形压在杆下时
     * 把出口搜索的时/距**上限**加一段（只加一次，其它故障保护不变）。
     * 2026-11-12 教训：不能去改 capture_line_ms/cm 本身（那会让 now < 基准，
     * 无符号相减溢出成“已超时”，一看到电阻就立刻停车）。 */
    uint32_t limit_ms=JUNCTION_EXIT_SEARCH_TIMEOUT_MS;
    float limit_cm=JUNCTION_EXIT_SEARCH_MAX_CM;
#if EXIT_COMPONENT_EXTEND_ENABLED
    if(gray_is_component_pattern(o) && !p->exit_component_extension_used &&
       exit_component_row(p)) {
        p->exit_component_extension_used=true;
    }
    if(p->exit_component_extension_used) {
        limit_ms+=COMPONENT_CROSS_MS;
        limit_cm+=COMPONENT_CROSS_MAX_CM;
    }
#endif
    /* Deadlines precede even the third valid exit frame. Noise never renews them. */
    if((uint32_t)(now-p->capture_line_ms)>=limit_ms ||
       fabsf(d-p->capture_line_cm)>=limit_cm) {
        fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return;
    }
    if(p->short_link_tracking && p->index+1<p->count) {
        float lead=fmaxf(WHEEL_TRACK_CM*.5f,fabsf(p->short_link_lateral_cm));
        if(lead>SHORT_LINK_MAX_LATERAL_CM ||
           p->steps[p->index+1].short_link_cm-lead-p->short_link_forward_cm<1.0f) {
            fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return;
        }
    }
    /* On a short link, waiting for perfect centering can spend the remaining
     * pivot room even with a real narrow exit visible (Q13: position +3).
     * Qualify every frame by the outgoing heading; enter_clear still charges
     * all search travel to the link and preserves its spatial safety limits. */
    bool short_exit=p->short_link_tracking && p->index+1<p->count &&
        p->steps[p->index+1].short_link_cm>0.0f;
    float position_limit=short_exit?JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT:JUNCTION_CENTER_LIMIT;
    bool narrow_exit=adjacent && route_is_narrow_line(o) &&
        o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
        (!short_exit || fabsf(h-p->short_link_heading)<=SHORT_LINK_MAX_HEADING_RAD);
    bool centered=narrow_exit && fabsf(o.position)<=position_limit;
    if(!centered) p->exit_count=0;
    else if(p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
    p->capture_line_samples=p->exit_count;
    bool confirmed=p->exit_count>=LINE_CONFIRM_SAMPLES;
#if EXIT_COMPONENT_EXTEND_ENABLED
    /* 宽线/空心图形（电阻 R25、极板等）压在出口杆下时不是歧义也不是丢线，
     * 是可穿越图形：航向已与出口轴对齐就按“出口已过”交棒，由离口/巡线的
     * 元件穿越窗口继续走，而不是 12 cm 搜索耗尽后 EXIT_RECAPTURE 停车。 */
    bool component_exit=adjacent && gray_is_component_pattern(o) &&
        exit_component_row(p) &&
        fabsf(h-(p->entry_heading+route_turn_target_rad(p)))<=SHORT_LINK_MAX_HEADING_RAD;
    if(component_exit) {
        confirmed=true;
        p->capture_line_samples=p->exit_count=LINE_CONFIRM_SAMPLES;
    }
#endif
    if(short_exit) {
        /* Q13 leaves only a brief, same-side edge window before the 12 cm
         * deadline. Keep the fast +/-3 exit; farther edges need both time and
         * travel, with every sample qualified by the outgoing heading above. */
        if(narrow_exit && isfinite(o.position) && fabsf(o.position)>position_limit) {
            uint8_t side=o.position<0.0f?1U:2U;
            if(!p->exit_candidate_pending || p->short_exit_edge_side!=side) {
                p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
                p->short_exit_edge_side=side;p->short_exit_edge_samples=0;
            }
            if(p->short_exit_edge_samples<LINE_CONFIRM_SAMPLES) ++p->short_exit_edge_samples;
            if(p->short_exit_edge_samples>=LINE_CONFIRM_SAMPLES &&
               (uint32_t)(now-p->exit_candidate_ms)>=JUNCTION_SHORT_LINK_EXIT_EDGE_STABLE_MS &&
               d-p->exit_candidate_cm>=JUNCTION_SHORT_LINK_EXIT_EDGE_STABLE_CM) {
                confirmed=true;
                /* enter_clear also requires a real multi-frame exit proof. */
                p->capture_line_samples=p->exit_count=LINE_CONFIRM_SAMPLES;
            }
        } else {
            p->exit_candidate_pending=false;
            p->short_exit_edge_side=p->short_exit_edge_samples=0;
        }
    }
    if(!short_exit) {
        /* The ordinary exit can first appear near the end of the 12 cm search
         * (field: +5 -> +4 for 165 ms / 2.59 cm). Require a stable same-side
         * line aligned with the outgoing axis, then let clearance PID recenter. */
        bool edge=narrow_exit && isfinite(o.position) && !centered &&
            fabsf(h-(p->entry_heading+route_turn_target_rad(p)))<=JUNCTION_EXIT_SEARCH_EDGE_HEADING_RAD;
        if(edge && !confirmed) {
            uint8_t side=o.position<0?1U:2U;
            if(!p->exit_candidate_pending || p->short_exit_edge_side!=side) {
                p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
                p->short_exit_edge_side=side;p->short_exit_edge_samples=0;
            }
            if(p->short_exit_edge_samples<LINE_CONFIRM_SAMPLES) ++p->short_exit_edge_samples;
            if(p->short_exit_edge_samples>=LINE_CONFIRM_SAMPLES &&
               (uint32_t)(now-p->exit_candidate_ms)>=JUNCTION_EXIT_SEARCH_EDGE_STABLE_MS &&
               d-p->exit_candidate_cm>=JUNCTION_EXIT_SEARCH_EDGE_STABLE_CM) {
                confirmed=true;p->capture_line_samples=p->exit_count=LINE_CONFIRM_SAMPLES;
            }
        } else {
            p->exit_candidate_pending=false;
            p->short_exit_edge_side=p->short_exit_edge_samples=0;
        }
    }
    if(!confirmed) return;
    p->exit_candidate_pending=false;
    p->turn_exit_search=false;p->capture_line_seen=true;
    p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
    enter_clear(p,d,now);
}
static void refresh_pose_segment(RoutePlanner *p,float h)
{
    if(p->pose_valid && p->index<p->count) {
        /* h 是相对 START 的里程航向（START 对齐 0），世界航向 = 起点航向 + h。
         * 旧实现写死 `h - π/2`（= P 点朝北的起点），对方案 8 这种朝南起跑的
         * 场景会把探头位置算到车后 24 cm、把线段期望航向算反 180°。改成按
         * 实际 start_heading_rad 换算；生产 P 点朝北时 -π/2 与旧值完全相同。 */
        float wh=h+p->start_heading_rad;
        float sx=p->pose_axle_x_cm+GRAY_FORWARD_OFFSET_CM*cosf(wh);
        float sy=p->pose_axle_y_cm+GRAY_FORWARD_OFFSET_CM*sinf(wh);
        p->pose_gap_bar_cm=fast_hypot(sx-p->waypoint_x_cm[p->index],sy-p->waypoint_y_cm[p->index]);
        p->pose_bearing_rad=atan2f(p->waypoint_y_cm[p->index]-p->pose_axle_y_cm,
            p->waypoint_x_cm[p->index]-p->pose_axle_x_cm)-p->start_heading_rad;
        float px=p->index>0?p->waypoint_x_cm[p->index-1]:p->start_x_cm;
        float py=p->index>0?p->waypoint_y_cm[p->index-1]:p->start_y_cm;
        float dx=p->waypoint_x_cm[p->index]-px,dy=p->waypoint_y_cm[p->index]-py;
        float len=fast_hypot(dx,dy);
        if(len>1e-3f) {
            p->pose_cross_cm=(-(p->pose_axle_x_cm-px)*dy+(p->pose_axle_y_cm-py)*dx)/len;
            p->pose_cross_bar_cm=p->pose_cross_cm+
                GRAY_FORWARD_OFFSET_CM*sinf(wh-atan2f(dy,dx));
            /* 世界方向 -> 里程相对航向（0 = 起点车头方向）。 */
            p->pose_seg_heading_rad=atan2f(dy,dx)-p->start_heading_rad;
            p->pose_cross_valid=true;
        } else {
            /* Degenerate (zero-length) row: there is no segment line, so hold
             * the row's entry heading instead of bearing back to the corner. */
            p->pose_cross_valid=false;p->pose_cross_cm=0.0f;p->pose_cross_bar_cm=0.0f;
            p->pose_bearing_rad=p->entry_heading;p->pose_seg_heading_rad=p->entry_heading;
        }
    } else {
        p->pose_gap_bar_cm=INFINITY;p->pose_cross_valid=false;
        p->pose_cross_cm=0.0f;p->pose_cross_bar_cm=0.0f;
    }
}
static bool post_turn_sample_ok(const RoutePlanner *p,GrayObservation o,float h,
                                float ref_heading,bool dashed_row)
{
    (void)p;
    bool heading_ok=fabsf(wrap_rad(ref_heading-h))<=POST_TURN_ALIGNED_HEADING_RAD;
    bool line_ok=dashed_row ||
        (route_is_narrow_line(o) && o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
         !route_gray_shows_branch(o) && fabsf(o.position)<=POST_TURN_CENTER_LIMIT);
    return heading_ok && line_ok;
}
static bool complete_clear(RoutePlanner *p,float d,float h,uint32_t now)
{
    bool passed=p->passing_junction;
    if(passed) p->passing_junction=false;
    else {
        p->index=p->lap_boundary?0:p->index+1;p->lap_boundary=false;
        if(p->index>=p->count) {fail(p,ROUTE_FAILURE_INVALID);return false;}
        p->junctions_seen=0;
        refresh_pose_segment(p,h);
        if(p->post_turn_samples>=LINE_CONFIRM_SAMPLES) {
            p->post_turn_slow=false;
            p->arc_just_exited=false;
        }
    }
    /* Passing an intermediate junction must not reset total segment progress. */
    if(!passed) {
        p->origin_cm=p->next_segment_origin_valid?p->next_segment_origin_cm:p->clear_cm;
        p->segment_ms=p->next_segment_origin_valid?p->next_segment_ms:p->phase_ms;
        p->final_segment_origin_cm=p->origin_cm;
        p->search_pending=p->steps[p->index].segment_length_cm>0 &&
            d-p->origin_cm>=p->steps[p->index].segment_length_cm;
        if(p->search_pending) {p->search_ms=now;p->search_origin_cm=d;}
    }
    p->final_segment_active=true;
    p->state=ROUTE_FOLLOW;reset_evidence(p,now);
    return true;
}
/* “几何 − 5 cm”的表内距离是车轴里程。传感器前伸 24 cm，短段上出口确认时
 * 前探头可能已经越过下一个节点；因此相邻交接额外允许“探头位置达标”：
 * 探头里程 = 车轴里程 + GRAY_FORWARD_OFFSET_CM。它只用于相邻节点的交接
 * 资格，不改变主计数的里程基准和速度包络。 */
static bool next_segment_sensor_ready(const RoutePlanner *p,float d)
{
    if(p->passing_junction || !p->next_segment_origin_valid) return false;
    size_t next=p->index+1U;
    if(next>=p->count) return false;
    float length=p->steps[next].segment_length_cm;
    if(!(length>0.0f)) return false;
    return d+GRAY_FORWARD_OFFSET_CM-p->next_segment_origin_cm>=length;
}
static bool component_recovery(RoutePlanner *p,GrayObservation o,float d,float h,
                               uint32_t now,bool adjacent,bool eligible)
{
    bool graphic=o.white_count>=2 && (o.region_count>1 ||
        o.white_count>JUNCTION_STRAIGHT_EXIT_MAX_WIDTH);
    if(!p->component_recovery_active && !p->component_recovery_used && eligible && graphic && adjacent) {
        p->component_recovery_active=p->component_recovery_used=true;
        p->component_recovery_ms=now;p->component_recovery_cm=d;
        p->component_recovery_heading=route_current_action(p)==STRAIGHT?p->entry_heading:h;
        p->component_recovery_line_samples=0;
        p->exit_count=0;p->exit_candidate_pending=false;
        p->next_junction_samples=p->approach_center_count=0;
    }
    if(!p->component_recovery_active) return false;
    p->turn_capturing=false;
    /* Fixed, one-shot budget. Noise and reason changes cannot renew it; check
     * the limits before accepting a recovered line on the same frame. */
    if((uint32_t)(now-p->component_recovery_ms)>=COMPONENT_RECOVERY_TIMEOUT_MS ||
       fabsf(d-p->component_recovery_cm)>=COMPONENT_RECOVERY_MAX_CM) {
        if(p->steps[p->index].action==HEXAGON) {
            fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return true;
        }
        /* This one-shot graphic hold has ended. Ordinary maneuvers resume
         * their angle/clearance control under the unchanged phase deadline. */
        p->component_recovery_active=false;
        return false;
    }
    bool line=route_is_narrow_line(o) && o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
        fabsf(o.position)<=JUNCTION_CENTER_LIMIT;
    if(!line || !adjacent) p->component_recovery_line_samples=0;
    if(line && adjacent && p->component_recovery_line_samples<LINE_CONFIRM_SAMPLES)
        ++p->component_recovery_line_samples;
    if(p->component_recovery_line_samples<LINE_CONFIRM_SAMPLES) return true;
    p->component_recovery_active=false;
    p->capture_line_ms=now;p->capture_line_cm=d;
    p->capture_line_samples=LINE_CONFIRM_SAMPLES;
    /* Return to the original exit/clearance gates, without advancing/counting
     * or changing the turn angle baseline. */
    return false;
}
/* INS circular-arc hexagon traversal (2026-11-15).
 *
 * The roundabout is entered cleanly from V0(345,165) along x=345: after the
 * entry junction confirms, the axle drives straight by turn_approach_cm (or
 * HEXAGON_ARC_APPROACH_CM = 30.0 cm) onto the tangent point V0, then executes
 * a constant-speed circular arc of radius HEXAGON_ARC_RADIUS_CM (32.5 cm)
 * using INS (odometry + IMU heading with encoder fallback) while pausing the
 * gray PID so missing lines or printed R14 graphics never cause loss/ambiguity stops. */
static void hexagon_update(RoutePlanner *p,GrayObservation o,float d,float h,
                           uint32_t now,bool adjacent)
{
    HexagonNavigation *x=&p->hexagon;
    int dir=route_turn_target_rad(p)>=0.0f?1:-1;
    float target_rad=fabsf(route_turn_target_rad(p));
    float h0=p->entry_heading;
    /* 基准取本行计划航向（相对 entry_heading 解缠绕），避免前段枢轴残差
     * 让圆弧切线相对赛道正轴歪斜；净转角保护仍以实测入口航向 h0 为准。 */
    float hbase=h0;
    if(p->pose_cross_valid) hbase=h0+wrap_rad(p->pose_seg_heading_rad-h0);
    float axle_x=p->pose_axle_x_cm,axle_y=p->pose_axle_y_cm;
    {
        float ring_speed=fminf(p->steps[p->index].turn_speed,WHEEL_TARGET_MAX_CM_S);
        if(x->state==HEXAGON_EXITING)
            ring_speed=fminf(ring_speed,JUNCTION_EXIT_SPEED_CM_S);
        x->speed_cm_s=ring_speed;
    }
    if((uint32_t)(now-x->action_ms)>=HEXAGON_ACTION_TIMEOUT_MS ||
       fabsf(d-p->entry_cm)>=HEXAGON_ACTION_MAX_CM) {
        fail(p,ROUTE_FAILURE_ACTION_TIMEOUT);return;
    }
    {
        float net=(h-h0)*(float)dir;
        if(net<-JUNCTION_WRONG_WAY_RAD) {fail(p,ROUTE_FAILURE_WRONG_WAY);return;}
        if(net>target_rad+HEXAGON_OVERANGLE_RAD) {
            fail(p,ROUTE_FAILURE_TURN_LIMIT);return;
        }
    }
    /* Diagnostic timestamp only: gray lines/losses cannot steer or abort HEXAGON. */
    if(o.line_mask!=0 && adjacent) {x->line_ms=now;x->line_cm=d;}
    if(x->state==HEXAGON_ENTERING) {
        float approach_cm=p->steps[p->index].turn_approach_cm>0.0f
            ? p->steps[p->index].turn_approach_cm : HEXAGON_ARC_APPROACH_CM;
        bool legacy_pose_only=p->steps[p->index].segment_length_cm<=0.0f &&
            p->steps[p->index].turn_approach_cm<=0.0f && p->pose_valid;
        bool reached;
        if(legacy_pose_only) {
            float vx0=HEXAGON_CENTER_X_CM+HEXAGON_SIDE_CM;
            float vy0=HEXAGON_CENTER_Y_CM;
            reached=fast_hypot(axle_x-vx0,axle_y-vy0)<=1.0f;
        } else {
            const RouteStep *hs=&p->steps[p->index];
            float v0_d=p->origin_cm+hs->segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
            reached=(d-p->entry_cm)>=approach_cm ||
                (hs->segment_length_cm>0.0f && d>=v0_d);
        }
        if(!reached) {
            x->turning=false;
            x->use_line=false;
            x->target_heading=hbase;
            float max_approach=legacy_pose_only ? HEXAGON_ENTRY_APPROACH_MAX_CM
                : fmaxf(HEXAGON_ENTRY_APPROACH_MAX_CM,approach_cm+5.0f);
            if((uint32_t)(now-x->action_ms)>=HEXAGON_ACTION_TIMEOUT_MS ||
               fabsf(d-p->entry_cm)>=max_approach)
                fail(p,ROUTE_FAILURE_ENTRY_SPEED);
            return;
        }
        float R=HEXAGON_ARC_RADIUS_CM;
        float wh0=hbase+p->start_heading_rad;
        float nx=-(float)dir*sinf(wh0),ny=(float)dir*cosf(wh0);
        if(p->pose_valid) {
            x->center_x_cm=axle_x+R*nx;
            x->center_y_cm=axle_y+R*ny;
            x->vertex_x_cm=axle_x;x->vertex_y_cm=axle_y;
            x->leg_from_x_cm=axle_x;x->leg_from_y_cm=axle_y;
            x->anchor_dx_cm=axle_x-(HEXAGON_CENTER_X_CM+HEXAGON_SIDE_CM);
            x->anchor_dy_cm=axle_y-HEXAGON_CENTER_Y_CM;
            x->last_alpha_rad=atan2f(-ny,-nx);
        }
        x->phase_ms=now;x->phase_cm=d;x->leg_start_cm=d;
        x->arc_progress_rad=0.0f;x->radius_err_cm=0.0f;x->cross_cm=0.0f;
        x->turning=true;x->turn_index=0;x->use_line=false;
        x->target_heading=hbase;
        x->state=HEXAGON_FOLLOWING;
        return;
    }
    if(x->state==HEXAGON_FOLLOWING) {
        const float R=HEXAGON_ARC_RADIUS_CM;
        float s_arc=fmaxf(0.0f,d-x->phase_cm);
        float phi=s_arc/R;
        float radial_trim=0.0f;
        if(p->pose_valid) {
            float rx=axle_x-x->center_x_cm,ry=axle_y-x->center_y_cm;
            float r=fast_hypot(rx,ry);
            x->radius_err_cm=r-R;
            x->cross_cm=x->radius_err_cm;
            if(r>5.0f) {
                float alpha=atan2f(ry,rx);
                float da=wrap_rad(alpha-x->last_alpha_rad)*(float)dir;
                x->last_alpha_rad=alpha;
                x->arc_progress_rad+=da;
                phi=fmaxf(0.0f,x->arc_progress_rad);
            } else {
                x->arc_progress_rad=phi;
            }
            float max_trim=(target_rad-phi<0.35f)?0.10f:HEXAGON_ARC_RADIAL_MAX_RAD;
            radial_trim=fmaxf(-max_trim,fminf(max_trim,
                HEXAGON_ARC_RADIAL_KP*x->radius_err_cm));
            if(target_rad-phi<0.25f)
                radial_trim*=fmaxf(0.0f,(target_rad-phi)/0.25f);
        } else {
            x->arc_progress_rad=phi;
            x->radius_err_cm=0.0f;
            x->cross_cm=0.0f;
        }
        float clamped_phi=fminf(target_rad,phi);
        x->target_heading=hbase+(float)dir*(clamped_phi+radial_trim);
        x->turning=true;
        x->use_line=false;
        float yaw_progress=(h-hbase)*(float)dir;
        bool dist_ready=s_arc>=HEXAGON_ARC_MIN_PROGRESS_RATIO*R*target_rad;
        bool pose_ready=!p->pose_valid || x->arc_progress_rad>=target_rad-0.35f;
        if(yaw_progress>=target_rad-HEXAGON_ARC_EXIT_TOL_RAD &&
           dist_ready && pose_ready) {
            x->turning=false;x->use_line=false;
            if(p->pose_mode) {
                x->state=HEXAGON_DONE;
                p->line_exit_confirmed=true;
                p->line_exit_heading_rad=hbase+(float)dir*target_rad;
                p->arc_just_exited=true;
                p->arc_exit_speed_cm_s=fminf(p->steps[p->index].turn_speed,WHEEL_TARGET_MAX_CM_S);
                enter_clear(p,d,now);
            } else {
                x->state=HEXAGON_EXITING;
                x->phase_ms=now;x->phase_cm=d;
                x->center_samples=0;x->center_pending=false;
            }
        }
        return;
    }
    if(x->state==HEXAGON_EXITING) {
        /* Retained for legacy POSE_NAV_ENABLED=0 host fixtures only. */
        bool narrow=route_is_narrow_line(o);
        bool centered=narrow && fabsf(o.position)<=JUNCTION_CENTER_LIMIT;
        x->use_line=narrow;
        if((uint32_t)(now-x->phase_ms)>=HEXAGON_EXIT_TIMEOUT_MS ||
           fabsf(d-x->phase_cm)>=HEXAGON_EXIT_MAX_CM) {
            fail(p,ROUTE_FAILURE_EXIT_LOST);return;
        }
        if(!centered) {x->center_samples=0;x->center_pending=false;}
        else {
            if(!x->center_pending) {x->center_pending=true;x->center_ms=now;x->center_cm=d;}
            if(x->center_samples<LINE_CONFIRM_SAMPLES) ++x->center_samples;
        }
        if(x->center_samples>=LINE_CONFIRM_SAMPLES &&
           (uint32_t)(now-x->center_ms)>=HEXAGON_EXIT_CONFIRM_MS &&
           d-x->center_cm>=HEXAGON_EXIT_CONFIRM_CM) {
            x->state=HEXAGON_DONE;
            p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
            enter_clear(p,d,now);
        }
        return;
    }
}

size_t route_planning_index(const RoutePlanner *p)
{
    if(p->state==ROUTE_CLEARING && !p->passing_junction && p->next_segment_origin_valid) {
        size_t next=p->lap_boundary?0U:p->index+1U;
        if(next<p->count) return next;
    }
    return p->index;
}
float route_planning_origin(const RoutePlanner *p)
{
    return p->state==ROUTE_CLEARING && !p->passing_junction && p->next_segment_origin_valid?
        p->next_segment_origin_cm:p->final_segment_origin_cm;
}
float route_planning_entry_speed_limit(const RoutePlanner *p)
{
    bool preview=p->state==ROUTE_CLEARING && !p->passing_junction && p->next_segment_origin_valid;
    return entry_speed_limit_at(p,route_planning_index(p),!preview);
}
static void refresh_distance(RoutePlanner *p,float d,uint32_t now)
{
    RouteStep s=p->steps[route_planning_index(p)];
    if(s.segment_length_cm>0 && d-route_planning_origin(p)>=s.segment_length_cm &&
       !p->search_pending) {
        p->search_pending=true;p->search_ms=now;p->search_origin_cm=d;
    }
}
float route_cruise_speed(const RoutePlanner *p)
{
    size_t idx=route_planning_index(p);
    RouteStep s=p->steps[idx];
    if(s.segment_length_cm>ROUTE_LONG_SEGMENT_CM || route_scenario_dashed_row(&p->steps[idx]))
        return (float)s.cruise_speed;
    return ROUTE_SHORT_SPEED_CM_S;
}
bool route_target_ready(const RoutePlanner *p,float d,bool next)
{
    RouteStep s=p->steps[p->index];
    /* Positive distance is mandatory; a confirmed grey node must still call
     * this gate. Count-only rows retain their zero-distance semantics.
     * 2026-11-10：里程按探头位置计。8 路杆在轮轴前 24 cm，角点由探头先看到；
     * 只按轮轴里程时，目标角点会在门禁前约 24 cm 被确认，并被当作“通过型节点”
     * 丢弃，动作永远授权不了（实车第 0 行）。前瞻量还包含杆的半跨：角点横杠先被
     * 最外通道看到，只留 24 cm 时余量不足 1.5 cm（实车第 2 行差 1.37 cm 被判过口，
     * 之后无节点、盲行 30 cm 停车）。ROUTE_GATE_LOOKAHEAD_CM=0 恢复旧判据。 */
    if(s.segment_length_cm>0.0f)
        return d+ROUTE_GATE_LOOKAHEAD_CM-p->origin_cm>=s.segment_length_cm;
    return s.junction_count>0 &&
        (uint32_t)p->junctions_seen+(next?1U:0U)>=s.junction_count;
}
bool route_recover_navigation(RoutePlanner *p,float d,float h,uint32_t now)
{
    if(p->state!=ROUTE_FAILED) return false;
    switch(p->failure) {
    case ROUTE_FAILURE_CONFIRM_TIMEOUT: case ROUTE_FAILURE_ACTION_TIMEOUT:
    case ROUTE_FAILURE_TURN_LIMIT: case ROUTE_FAILURE_WRONG_WAY:
    case ROUTE_FAILURE_SEARCH: case ROUTE_FAILURE_WINDOW: case ROUTE_FAILURE_ENTRY_SPEED:
        break;
    default: return false; /* Invalid feedback/config and sustained loss remain stops. */
    }
    p->close_corner_tracking=false;
    p->short_link_tracking=p->short_link_active=p->turn_approaching=false;
    p->arc_confirm_valid=p->arc_anchor_valid=false;
    p->arc_confirm_cm=p->arc_confirm_heading_rad=0.0f;
    p->arc_just_exited=false;p->arc_exit_speed_cm_s=0.0f;
    p->bar_hold_state=ROUTE_BAR_HOLD_NONE;p->bar_hold_clear_count=0;
    p->post_turn_slow=false;p->post_turn_samples=0;
    p->navigation_warning=p->failure;
    if(p->navigation_recoveries<UINT32_MAX) ++p->navigation_recoveries;
    p->failure=ROUTE_FAILURE_NONE;
    reset_evidence(p,now);
    p->state=ROUTE_RECOVERING;p->phase_ms=now;p->clear_cm=d;p->entry_heading=h;
    p->capture_line_ms=now;p->capture_line_cm=d;
    return true;
}
/* 局部惯导滚动圆弧（2026-11-18 重构）：
 *   由路口确认瞬间锁存的局部 INS 状态建立角点 K 与入弯切线方向 u：
 *     L_tan = R * tan(|target|/2)     （90° 时等于 R）
 *     入弯切点 E = K - L_tan * u
 *     圆心     C = E + R * n         （n = u 按转向旋转 ±90°）
 *   到入弯切点前保持直线，进入圆弧后以径向闭环随动切线并在末段 CORNER_ARC_SETTLE_RAD
 *   平滑衰减径向微调；退出统一由陀螺仪计算转过角达到设定角判定。 */
static void corner_arc_update(RoutePlanner *p,float d,float h,float px,float py,float dt)
{
    float dir=route_turn_target_rad(p)<0.0f?-1.0f:1.0f;
    float target=fabsf(route_turn_target_rad(p));
    const float R=CORNER_ARC_RADIUS_CM, track=WHEEL_TRACK_CM;
    float v=fminf(p->steps[p->index].turn_speed,WHEEL_TARGET_MAX_CM_S);
    float half_t=0.5f*fminf(target,2.6f);
    float tan_len=R*fast_tanf(half_t);
    float h0=p->arc_base_heading_rad;
    float wh0=h0+p->start_heading_rad;
    float ux=cosf(wh0), uy=sinf(wh0);
    float nx=dir>0.0f?-uy:uy, ny=dir>0.0f?ux:-ux;
    bool use_2d=p->pose_valid && p->arc_anchor_valid;
    float Kx=0.0f, Ky=0.0f, Cx=0.0f, Cy=0.0f, Ex=0.0f, Ey=0.0f;
    float proj;
    if(use_2d) {
        Kx=p->arc_anchor_x_cm; Ky=p->arc_anchor_y_cm;
        Ex=Kx-tan_len*ux; Ey=Ky-tan_len*uy;
        Cx=Ex+R*nx; Cy=Ey+R*ny;
        proj=(Kx-px)*ux+(Ky-py)*uy;
        p->arc_lateral_cm=(px-Ex)*nx+(py-Ey)*ny;
    } else {
        proj=p->arc_corner_cm-d;
        p->arc_lateral_cm=0.0f;
    }
    p->arc_roll_cm=proj-tan_len;
    float enter_tol=fmaxf(CORNER_ARC_ENTER_TOL_CM,v*CORNER_ARC_ENTRY_LEAD_S);
    if(!p->arc_active && p->arc_roll_cm<=enter_tol &&
       (!use_2d || fabsf(p->arc_lateral_cm)<=CORNER_ARC_EXIT_TOL_CM*4.0f)) {
        p->arc_active=true;
        p->arc_start_cm=d;
        p->arc_last_heading=h;
        p->arc_yaw_rate_rad_s=0.0f;
    }
    float s_arc=p->arc_active?fmaxf(0.0f,d-p->arc_start_cm):0.0f;
    if(use_2d) {
        float rx=px-Cx, ry=py-Cy;
        float alpha=atan2f(ry,rx);
        float alpha_in=atan2f(Ey-Cy,Ex-Cx);
        p->arc_radius_err_cm=fast_hypot(rx,ry)-R;
        float dphi=wrap_rad(alpha-alpha_in)*dir;
        if(dphi<-0.5f && p->arc_progress_rad>0.5f*target) dphi+=2.0f*(float)M_PI;
        float phi_geom=dphi<0.0f?0.0f:(dphi>target?target:dphi);
        /* 提前入弧阶段（dphi < 0，车轴尚在切点 E 之前）按已走弧长推进参考角，
         * 避免 arc_progress_rad 被钳死在 0 而用航向 P 项反抗入弯。 */
        float phi_s=p->arc_active?fminf(target,s_arc/R):0.0f;
        p->arc_progress_rad=(dphi<0.0f && p->arc_active)?phi_s:phi_geom;
        float out_w=wh0+dir*target;
        float ox=cosf(out_w), oy=sinf(out_w);
        p->arc_along_cm=(px-Kx)*ox+(py-Ky)*oy;
        p->arc_across_cm=(px-Kx)*(-oy)+(py-Ky)*ox;
    } else {
        p->arc_radius_err_cm=0.0f;
        p->arc_progress_rad=p->arc_active?fminf(target,s_arc/R):0.0f;
        p->arc_along_cm=tan_len;
        p->arc_across_cm=0.0f;
    }
    float arc_turn=(h-h0)*dir;
    float omega_nom=v/R;
    float settle_rad=fminf(0.50f*target,fmaxf(CORNER_ARC_SETTLE_RAD,
        (omega_nom*omega_nom)/(2.0f*CORNER_ARC_SETTLE_ACCEL_RAD_S2)));
    p->arc_settle_rad=settle_rad;
    float rem_rad=fmaxf(0.0f,target-fmaxf(p->arc_progress_rad,arc_turn));
    float radial_trim=0.0f;
    if(use_2d && p->arc_active) {
        float out_err=-dir*p->arc_across_cm;
        float rad_cmd=CORNER_ARC_RADIAL_KP*p->arc_radius_err_cm;
        if(p->arc_progress_rad>=0.45f*target && out_err>0.0f)
            rad_cmd=fmaxf(rad_cmd,0.16f*out_err);
        radial_trim=fmaxf(-CORNER_ARC_RADIAL_MAX_RAD,
            fminf(CORNER_ARC_RADIAL_MAX_RAD,rad_cmd));
        /* 外偏（arc_radius_err_cm > 1.5 cm 或 out_err > 1.0 cm）时在收尾段保留向内收敛修偏，避免平行偏出线外。 */
        if(rem_rad<settle_rad && p->arc_radius_err_cm<=1.5f && out_err<=1.0f)
            radial_trim*=rem_rad/settle_rad;
    }
    p->arc_desired_heading_rad=p->arc_active
        ? h0+dir*(p->arc_progress_rad+radial_trim)
        : h0;
    p->arc_outer_cm_s=p->arc_active?v*(1.0f+track/(2.0f*R)):v;
    float diff_target=p->arc_active?(v*track)/(2.0f*R):0.0f;
    float step=CORNER_ARC_DIFF_SLEW_CM_S2*dt;
    if(diff_target>p->arc_diff_slew_cm_s)
        p->arc_diff_slew_cm_s=fminf(diff_target,p->arc_diff_slew_cm_s+step);
    else
        p->arc_diff_slew_cm_s=fmaxf(diff_target,p->arc_diff_slew_cm_s-step);
    p->arc_diff_cm_s=p->arc_diff_slew_cm_s;
    float out_heading=h0+dir*target;
    p->arc_heading_err_rad=wrap_rad(h-out_heading);
    if(dt>0.0f) {
        float raw=wrap_rad(h-p->arc_last_heading)/dt;
        float a=dt/(JUNCTION_YAW_FILTER_TAU_S+dt);
        p->arc_yaw_rate_rad_s+=a*(raw-p->arc_yaw_rate_rad_s);
    }
    p->arc_last_heading=h;
    p->arc_exit_lead_rad=p->arc_yaw_rate_rad_s*CORNER_ARC_EXIT_LEAD_S;
    float actual_turn=(h-p->entry_heading)*dir;
    if(p->arc_active &&
       s_arc>=CORNER_ARC_MIN_PROGRESS_RATIO*R*target &&
       arc_turn>=target-CORNER_ARC_EXIT_TOL_RAD &&
       actual_turn>=target-POST_TURN_ALIGNED_HEADING_RAD-CORNER_ARC_EXIT_TOL_RAD) {
        p->corner_arc_complete=true;
    }
}

void route_update_pose(RoutePlanner *p,GrayObservation o,float d,float h,uint32_t now,
                       float axle_x_cm,float axle_y_cm)
{
    if(p->state==ROUTE_FINISHED || p->state==ROUTE_FAILED || p->state==ROUTE_DISABLED) return;
    if(!p->valid || p->index>=p->count || !isfinite(d) || !isfinite(h) ||
       !isfinite(p->measured_left_cm_s) || !isfinite(p->measured_right_cm_s)) {
        fail(p,ROUTE_FAILURE_INVALID);return;
    }
    /* Pose (encoder/IMU) navigation state: the caller supplies the axle pose in
     * track cm. NaN (legacy wrapper) or POSE_NAV_ENABLED=0 keeps the grey-only
     * contract; see include/motion_config.h. */
    p->pose_valid = POSE_NAV_ENABLED && isfinite(axle_x_cm) && isfinite(axle_y_cm) &&
                    p->count>0 && p->count<=ROUTE_MAX_STEPS;
    p->pose_mode = p->pose_valid;
    p->pose_axle_x_cm=axle_x_cm;p->pose_axle_y_cm=axle_y_cm;
    refresh_pose_segment(p,h);
    RouteStep s=p->steps[p->index];
    update_bar_hold(p,o,d,h,now);
    if(p->state==ROUTE_FAILED) return;
    if(p->short_link_tracking || p->close_corner_tracking) {
        float ds=d-p->short_link_last_cm,dh=h-p->short_link_last_heading;
        float half=.5f*dh;
        float chord=fabsf(half)<.0001f?1.0f:sinf(half)/half;
        float angle=.5f*(h+p->short_link_last_heading)-p->short_link_heading;
        p->short_link_forward_cm+=ds*chord*cosf(angle);
        p->short_link_lateral_cm+=ds*chord*sinf(angle);
        p->short_link_last_cm=d;p->short_link_last_heading=h;
        if(p->short_link_active) {
            if((uint32_t)(now-p->short_link_ms)>=SHORT_LINK_TIMEOUT_MS || !((uint32_t)(now-p->last_sample_ms)<=CONTROL_MAX_INTERVAL_MS) ||
               fabsf(p->short_link_lateral_cm)>SHORT_LINK_MAX_LATERAL_CM ||
               fabsf(h-p->short_link_heading)>SHORT_LINK_MAX_HEADING_RAD ||
               ds<-.01f || p->short_link_forward_cm>s.short_link_cm+2.0f) {
                p->short_link_tracking=p->short_link_active=false;
                fail(p,ROUTE_FAILURE_EXIT_RECAPTURE);return;
            }
            float remaining=s.short_link_cm-p->short_link_pivot_lead_cm-p->short_link_forward_cm;
            p->turn_approach_origin_cm=d-(row_pivot_approach_cm(p)-remaining);
        }
    }
    if(p->state==ROUTE_RECOVERING) {
        /* Only sustained loss expires recovery, never time spent on reliable line.
         * Deadline precedes any late recovery sample; isolated frames cannot renew it. */
        if((uint32_t)(now-p->capture_line_ms)>=NAVIGATION_RECOVERY_MS ||
           fabsf(d-p->capture_line_cm)>=NAVIGATION_RECOVERY_CM) {
            fail(p,ROUTE_FAILURE_EXIT_LOST);return;
        }
        bool narrow=route_is_narrow_line(o);
        bool continuous=(uint32_t)(now-p->last_sample_ms)<=CONTROL_MAX_INTERVAL_MS;
        p->last_sample_ms=now;
        if(!narrow || !continuous) {p->exit_count=0;p->exit_candidate_pending=false;}
        if(narrow && !p->exit_candidate_pending) {
            p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
        }
        if(narrow && p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
        if(narrow && p->exit_count>=LINE_CONFIRM_SAMPLES) {
            p->capture_line_ms=now;p->capture_line_cm=d;
        }
        if(p->exit_count>=LINE_CONFIRM_SAMPLES &&
           (uint32_t)(now-p->exit_candidate_ms)>=JUNCTION_COUNT_CLEAR_MS &&
           d-p->exit_candidate_cm>=JUNCTION_COUNT_CLEAR_CM) {
            /* Abort maneuver without claiming success or advancing the table.
             * Keep total progress/count, retry only at a fresh junction. */
            p->passing_junction=false;p->state=ROUTE_FOLLOW;reset_evidence(p,now);return;
        }
        return;
    }
    bool adjacent=(uint32_t)(now-p->last_sample_ms)<=CONTROL_MAX_INTERVAL_MS;
    p->last_sample_ms=now;
    if(p->state==ROUTE_FOLLOW || p->state==ROUTE_CANDIDATE || p->state==ROUTE_CLEARING)
        refresh_distance(p,d,now);
    if(p->state==ROUTE_FOLLOW || p->state==ROUTE_CANDIDATE) {
        /* Pose predicts speed and geometry; only grey evidence authorizes a node. */
        bool narrow=route_is_narrow_line(o);
        bool center=narrow && fabsf(o.position)<=JUNCTION_CENTER_LIMIT;
        /* Post-turn slow ends only once narrow centering AND actual heading alignment
         * are both confirmed consecutively, avoiding false unlock on resistor bars. */
        if(p->post_turn_slow) {
            if(p->state==ROUTE_FOLLOW && p->bar_hold_state==ROUTE_BAR_HOLD_NONE) {
                float ref_h=p->pose_cross_valid?p->pose_seg_heading_rad:p->line_exit_heading_rad;
                bool dashed=route_scenario_dashed_row(&p->steps[p->index]);
                if(adjacent && post_turn_sample_ok(p,o,h,ref_h,dashed)) {
                    if(++p->post_turn_samples>=LINE_CONFIRM_SAMPLES) {
                        p->post_turn_slow=false;
                        p->arc_just_exited=false;
                    }
                } else {
                    p->post_turn_samples=0;
                }
            } else {
                p->post_turn_samples=0;
            }
        }
        /* A continuous overlapping narrow line sliding to one edge is curve
         * evidence, not a newly appearing branch. Latch until stable center
         * returns; a noisy missing frame must not reclassify the same edge. */
        if(adjacent && narrow && o.white_count<=JUNCTION_EDGE_MAX_WIDTH &&
           !center && p->previous_line_valid &&
           (p->previous_line_mask&o.line_mask) &&
           fabsf(o.position-p->previous_line_position)<=JUNCTION_SMOOTH_POSITION_STEP &&
           fabsf(o.position)>fabsf(p->previous_line_position))
            p->smooth_edge_sides|=o.position<0?1U:2U;
        p->previous_line_valid=adjacent && narrow && o.white_count<=JUNCTION_EDGE_MAX_WIDTH;
        p->previous_line_mask=o.line_mask;p->previous_line_position=o.position;
        if(center) {
            if(!adjacent) p->approach_center_count=0;
            if(p->approach_center_count<LINE_CONFIRM_SAMPLES) ++p->approach_center_count;
            if(p->approach_center_count>=LINE_CONFIRM_SAMPLES) {
                p->have_approach_center=true;p->approach_center_ms=now;p->approach_center_cm=d;
                p->smooth_edge_sides=0;
            }
        } else p->approach_center_count=0;
        /* 中心历史只负责开启候选；连续分支帧保持该证据至确认/超时。
         * 200 cm/s 每帧前进1 cm，若三帧都重新要求1.5 cm中心记忆，
         * 尚未确认就会失效。形状中断/采样中断仍在下方立即清空候选。 */
        bool recent_center=p->have_approach_center &&
             (uint32_t)(now-p->approach_center_ms)<JUNCTION_CENTER_MEMORY_MS &&
             d>=p->approach_center_cm && d-p->approach_center_cm<=JUNCTION_CENTER_MEMORY_CM;
        bool history=(p->state==ROUTE_CANDIDATE && d>=p->entry_cm) || recent_center;
        /* 整排横杠是横向结构，不会像窄线那样向边缘横移，可以独立作为节点证据；
         * 仍受同一距离门禁、计数和离口去重约束。2026-11-13（方案 1 实车）：
         * 环岛出口后车体略偏，接近段没有满足 |position|<=2 的中心记忆，
         * 到 (345,220) 的整排横杠时被 JUNCTION_REJECT_HISTORY 拒绝，直行出赛道
         * （读取快照 index=11、route=FOLLOW、rejection=HISTORY）。 */
        if(o.line_mask==0xffU && (!close_corner_row(&p->steps[p->index]) || d-p->clear_cm>4.0f))
            history=true;
        /* After HEXAGON INS arc exit, accept a confirmed >=4-channel target
         * branch/bar even if the car left the circle slightly offset without
         * building 3 centered frames before reaching (345,220) or Q13. */
        if(p->index>0 && p->steps[p->index-1].action==HEXAGON &&
           route_target_ready(p,d,true) && o.white_count>=4) {
            history=true;
            p->smooth_edge_sides=0;
        }
        uint8_t sides;
        JunctionEvidence kind=junction_shape(o,&sides);
        /* A dashed row may stay blank right up to its end bar: recent narrow
         * center history cannot be required there. The real wide bar still
         * needs the normal consecutive samples, travel and distance gate. */
        if(route_scenario_dashed_row(&p->steps[p->index])) {
            if(o.white_count<DASHED_NODE_MIN_WHITE) {
                kind=JUNCTION_EVIDENCE_NONE;sides=0;
            } else if(kind!=JUNCTION_EVIDENCE_NONE) history=true;
        }
        /* R17 紧接 (275,0) 的 T 形路口：穿越空心电阻期间灰度 PID 冻结，出电阻后至
         * (275,0) 车体微偏（|position|>2）即无 3 帧中心记忆且可能锁存 smooth_edge_sides；
         * 而 (275,0) 是顶边向下的单侧左支 T 口（0x0e/0x0f/0x1f/0x3f），已计过 R17 且达
         * 段距门禁后，直接放行历史并清除横移锁存。 */
        if(close_corner_row(&p->steps[p->index]) && p->junctions_seen>=1 &&
           route_target_ready(p,d,true) &&
           kind!=JUNCTION_EVIDENCE_NONE && (sides&1U)!=0 && o.line_mask!=0xffU) {
            history=true;
            p->smooth_edge_sides=0;
        }
        /* HEXAGON 入口（V0）：若上一弯偏边出弯导致一直未进中心区，到达段距门禁后
         * 出现 >=4 路分支（如 0xf0/0x0f）时放行历史并清除横移锁存，避免漏过入口。 */
        if(p->steps[p->index].action==HEXAGON && route_target_ready(p,d,true) &&
           kind!=JUNCTION_EVIDENCE_NONE && o.white_count>=4U && o.line_mask!=0xffU) {
            history=true;
            p->smooth_edge_sides=0;
        }
        /* The three-channel drift is a single sliding line, but a real branch
         * adds at least a fourth channel before it can reach center. Keep the
         * existing latch for narrow connected shapes; wider connected shapes
         * retain the ordinary strong-branch confirmation. */
        bool smooth=(kind==JUNCTION_EVIDENCE_EDGE ||
            (kind==JUNCTION_EVIDENCE_CENTER_BRANCH &&
             o.white_count<=JUNCTION_EDGE_MAX_WIDTH)) &&
            (sides&p->smooth_edge_sides);
        bool shape=history && kind!=JUNCTION_EVIDENCE_NONE && !smooth;
        /* Real loss / single abrupt frames never count as junctions. */
        if(!shape || !adjacent) {
            p->candidate_reject=!adjacent?JUNCTION_REJECT_SAMPLE_GAP:
                smooth?JUNCTION_REJECT_SMOOTH_EDGE:!history?JUNCTION_REJECT_HISTORY:JUNCTION_REJECT_SHAPE;
            unbind_bar_hold(p);
            if(smooth) ++p->smooth_edge_rejections;
            p->candidate_count=0;p->candidate_separated=false;
            p->candidate_kind=JUNCTION_EVIDENCE_NONE;p->candidate_sides=0;
            p->state=ROUTE_FOLLOW;return;
        }
        p->candidate_reject=JUNCTION_REJECT_NONE;
        if(p->state==ROUTE_CANDIDATE && !(p->candidate_sides&sides)) {
            unbind_bar_hold(p);
            ++p->candidate_restarts;p->candidate_reject=JUNCTION_REJECT_SIDE_CHANGE;
            p->candidate_count=0;p->candidate_separated=false;p->state=ROUTE_FOLLOW;
            p->candidate_kind=JUNCTION_EVIDENCE_NONE;p->candidate_sides=0;
            /* The old candidate can latch its own center history, but cannot
             * lend expired history to a different branch. */
            if(!recent_center) return;
        }
        bool same_sides=p->state==ROUTE_CANDIDATE && p->candidate_sides==sides;
        if(p->state==ROUTE_FOLLOW) {
            p->state=ROUTE_CANDIDATE;p->phase_ms=now;p->entry_cm=d;p->entry_heading=h;p->candidate_count=0;
            p->candidate_kind=kind;p->candidate_sides=sides;
        } else {
            p->candidate_sides&=sides; /* L -> both -> R cannot accumulate as one branch. */
            if(kind!=JUNCTION_EVIDENCE_CENTER_BRANCH) p->candidate_kind=kind;
        }
        if((uint32_t)(now-p->phase_ms)>=JUNCTION_CONFIRM_TIMEOUT_MS) {
            fail(p,ROUTE_FAILURE_CONFIRM_TIMEOUT);return;
        }
        bool weak=p->candidate_kind!=JUNCTION_EVIDENCE_CENTER_BRANCH && !p->candidate_separated;
        /* Start a clear target-side turn earlier without provisional motion.
         * Both-side bridge frames, weak graphics and non-target junctions
         * keep the longer evidence; counting still follows real confirmation. */
        bool early=same_sides && p->candidate_kind==JUNCTION_EVIDENCE_CENTER_BRANCH &&
            route_target_ready(p,d,true) &&
            ((s.action==LEFT && sides==1U) || (s.action==RIGHT && sides==2U));
        unsigned samples=early?JUNCTION_EARLY_CONFIRM_SAMPLES:
            weak?JUNCTION_EDGE_CONFIRM_SAMPLES:JUNCTION_CONFIRM_SAMPLES;
        float distance=early?JUNCTION_EARLY_CONFIRM_CM:
            weak?JUNCTION_EDGE_CONFIRM_CM:JUNCTION_CONFIRM_DISTANCE_CM;
        if(p->candidate_count<samples) ++p->candidate_count;
        if(p->candidate_count<samples || d-p->entry_cm<distance) return;
        p->last_confirmed_kind=p->candidate_kind;
        if(p->junctions_seen<UINT16_MAX) ++p->junctions_seen; /* Saturate; lock until clearance. */
        /* 几何枢轴行仍使用同一个实际段距门禁。授权后由 begin_action 定位到
         * 角点前半轮距，不从当前图形重新走完整接近距离；计数不能提前放行。 */
        p->passing_junction=!route_target_ready(p,d,false) && !bar_marks_corner(p);
        if(p->passing_junction) unbind_bar_hold(p);
        else if(p->bar_hold_state==ROUTE_BAR_HOLD_PENDING && p->bar_hold_index==p->index)
            p->bar_hold_state=ROUTE_BAR_HOLD_TARGET;
        else if(p->bar_hold_state!=ROUTE_BAR_HOLD_TARGET)
            p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
        p->search_pending=false;
        if(p->passing_junction) { begin_action(p,d,h,now);enter_clear(p,d,now);return; }
        p->arc_confirm_valid=true;
        p->arc_confirm_cm=d;
        p->arc_confirm_heading_rad=h;
        p->arc_confirm_x_cm=axle_x_cm;
        p->arc_confirm_y_cm=axle_y_cm;
        /* 直行过口无强转风险，不设入口轮速门禁；转弯/STOP 仍先降速到位。 */
        if(route_current_action(p)!=STRAIGHT && !entry_speed_ready(p)) {
            p->state=ROUTE_BRAKING;p->phase_ms=now;p->entry_cm=d;p->entry_heading=h;return;
        }
        accept_target(p,d,h,now);return;
    }
    if(p->state==ROUTE_BRAKING) {
        if((uint32_t)(now-p->phase_ms)>=JUNCTION_ENTRY_BRAKE_TIMEOUT_MS ||
           fabsf(d-p->entry_cm)>JUNCTION_ENTRY_BRAKE_MAX_CM ||
           fabsf(h-p->entry_heading)>JUNCTION_WRONG_WAY_RAD) {
            fail(p,ROUTE_FAILURE_ENTRY_SPEED);return;
        }
        /* Sustained loss while braking cannot re-find the node; hand over to the
         * bounded recovery instead of letting the generic loss guard stop the
         * run. Single lost frames are still ignored above. */
        if(!p->short_link_active && !p->pose_mode && o.line_mask==0 &&
           (uint32_t)(now-p->phase_ms)>=INTERFERENCE_TIMEOUT_MS) {
            fail(p,ROUTE_FAILURE_ENTRY_SPEED);return;
        }
        /* Never start a pivot without any line under the sensor: a component
         * symbol hides the wire for a few cm, so wait for it to reappear or
         * hand over to the bounded recovery after the loss budget above. */
        if(entry_speed_ready(p) && (o.line_mask!=0 || p->short_link_active || p->pose_mode)) {
            if(p->short_link_active) {
                p->state=ROUTE_EXECUTING;p->phase_ms=now;p->entry_cm=d;
                p->turn_approaching=false;reset_evidence(p,now);
                start_pivot_tracking(p,d,h,now);return;
            }
            /* Printed component symbols hide the wire for a few cm around a
             * node, so a zero mask here is not proof the node is gone. The
             * action's own approach/exit contracts and the bounded recovery
             * still guard a blind pivot; do not abort on a single lost frame. */
            accept_target(p,d,h,now);
        }
        return;
    }
    if(s.action==HEXAGON && !p->passing_junction && p->state==ROUTE_EXECUTING) {
        hexagon_update(p,o,d,h,now,adjacent);return;
    }
    if(p->state==ROUTE_EXECUTING && p->turn_approaching) {
        if((uint32_t)(now-p->phase_ms)>=JUNCTION_APPROACH_TIMEOUT_MS) {
            fail(p,ROUTE_FAILURE_ACTION_TIMEOUT);return;
        }
        if(d-p->turn_approach_origin_cm<p->turn_approach_cm) return;
        if(p->short_link_active && !entry_speed_ready(p)) {
            p->state=ROUTE_BRAKING;p->phase_ms=now;p->entry_cm=d;return;
        }
        p->turn_approaching=false;p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
        /* Approach wheel inertia may already yaw the chassis; retain the
         * action's heading reference, including for explicit short links. */
        p->phase_ms=now;p->entry_cm=d;reset_evidence(p,now);
        start_pivot_tracking(p,d,h,now);
    }
    Action action=route_current_action(p);
    /* 角度右正左负：CUSTOM_TURN 的转向符号必须取自配置角，
     * 不能用动作枚举推断，否则 -90° 自定义角会被当成右转。 */
    float sign=route_turn_target_rad(p)<0.0f?-1.0f:1.0f;
    float turn=(h-p->entry_heading)*sign;
    float target=fabsf(route_turn_target_rad(p));
    /* Pose exit: on a short leg the outgoing line can run out under the 24 cm
     * look-ahead bar a few cm after the pivot, so the grey-only contract would
     * time out.  When the axle has reached the pivot angle at the known corner,
     * hand the next row over immediately. */
    bool arc_row=action!=STRAIGHT && !p->passing_junction &&
        route_uses_corner_arc(p);
    if(arc_row && p->state==ROUTE_EXECUTING && !p->turn_exit_search) {
        float arc_dt=(float)(uint32_t)(now-p->last_arc_ms)/1000.0f;
        if(arc_dt<0.001f) arc_dt=0.001f;
        if(arc_dt>0.020f) arc_dt=0.020f;
        corner_arc_update(p,d,h,axle_x_cm,axle_y_cm,arc_dt);
        p->last_arc_ms=now;
    }
    /* Completion is a one-shot EXECUTING transition. Re-entering here from
     * CLEARING refreshed its deadline and moved the next segment origin every
     * frame while the axle remained within the corner exit radius. */
    if(p->state==ROUTE_EXECUTING && p->pose_mode && action!=STRAIGHT &&
       !p->passing_junction && !p->turn_exit_search) {
        if(arc_row) {
            /* 滚动转弯通过陀螺仪计算转角达到设定角后进入 CLEARING，
             * 在 CLEARING/FOLLOW 确认巡线居中与航向对准后再放行加速。 */
            if(p->corner_arc_complete) {
                p->line_exit_confirmed=true;
                p->line_exit_heading_rad=p->arc_base_heading_rad+route_turn_target_rad(p);
                p->arc_just_exited=true;
                p->arc_exit_speed_cm_s=fminf(s.turn_speed,WHEEL_TARGET_MAX_CM_S);
                enter_clear(p,d,now);return;
            }
        } else if(route_entering_dashed_row(p)) {
            /* 转弯进入虚线行：虚线行冻结位置 PID 且不补横偏，必须按陀螺仪惯导
             * 精确转到虚线计划轴（DASHED_ENTRY_EXIT_ANGLE_RAD=0.02 rad）才交棒，
             * 不沿用普通直角的 0.12 rad 提前交棒，也不受累积 XY 漂移（gap>14 cm）
             * 误入搜口或虚线短划提前截断的影响。 */
            float target_h=route_turn_exit_heading_rad(p);
            float rem=sign*(target_h-h);
            if(turn>=0.5f*target && rem<=DASHED_ENTRY_EXIT_ANGLE_RAD) {
                p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
                enter_clear(p,d,now);return;
            }
        } else {
            float gap=fast_hypot(axle_x_cm-p->waypoint_x_cm[p->index],
                                 axle_y_cm-p->waypoint_y_cm[p->index]);
            /* 2026-11-09 现场：这个“轴距角点 14 cm + 差 0.12 rad 就交棒”的提前退出
             * 只对普通直角（LEFT/RIGHT/±90° CUSTOM）成立：直角枢轴在角点附近原地
             * 旋转，残余 ~7° 由离口后的位置 PID 吃掉。非 90° 自定义角没有这条补偿，
             * 一旦枢轴在表内段距（角点前 5 cm）起转，车轴始终落在 14 cm 窗口内，
             * 旧条件会让车只转到 target-0.12 rad（例如设 62° 实际只转 55°）就交出，
             * 表现为“转弯达不到设定角度”。非 90° 自定义角仍按“必须到目标角”退出。 */
            bool pose_ordinary_exit=s.action!=CUSTOM_TURN ||
                fabsf(fabsf(route_turn_target_rad(p))-JUNCTION_TURN_TARGET_RAD)<0.0001f;
            /* 直角沿用 0.12 rad 余量（离口位置 PID 会补）；非 90° 自定义角必须在位姿
             * 上真正转到设定角才交棒，否则按键位退出会少 ~7°。但也不能要求“灰度看到
             * 出口线”才退出：现场 23:5x 的读数显示枢轴全程 mask=0，转完 62° 后被
             * CLEARING 的窄线门禁挡住，一直原地拧到 EXIT_LOST（turn_rad 从 +1.14 rad
             * 反向走到 -3.7 rad）。所以这里给一个很小的角度余量，转到位就交出，
             * 由离口/重捕线接手。 */
            float pose_exit_tolerance=pose_ordinary_exit?
                ROUTE_WAYPOINT_EXIT_ANGLE_RAD:0.02f;
            if(gap<=ROUTE_WAYPOINT_EXIT_CM &&
               turn>=target-pose_exit_tolerance) {
                p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
                enter_clear(p,d,now);return;
            }
        }
    }
    if(action!=STRAIGHT && (turn < -JUNCTION_WRONG_WAY_RAD ||
       turn>route_turn_threshold_rad(p,JUNCTION_TURN_MAX_RAD))) {
        fail(p,turn<0?ROUTE_FAILURE_WRONG_WAY:ROUTE_FAILURE_TURN_LIMIT);return;
    }
    if(p->state==ROUTE_EXECUTING) {
        if(p->turn_exit_search) {
            update_turn_exit_search(p,o,d,h,now,adjacent);return;
        }
        if((uint32_t)(now-p->phase_ms)>=route_action_timeout_ms(p)) {
            fail(p,ROUTE_FAILURE_ACTION_TIMEOUT);return;
        }
        bool pivot_right_angle=right_angle_step(s) && !route_uses_corner_arc(p);
        if(p->pose_mode && !p->passing_junction && pivot_right_angle &&
           !route_entering_dashed_row(p) && turn>=target) {
            begin_turn_exit_search(p,d,now);return;
        }
        /* 转弯进入虚线行在 pose_mode 下由上方纯惯导角度门禁完成，禁止虚线短划
         * 触发灰度提前离口或元件恢复。非 pose_mode 也按精确角度完成。 */
        if(route_entering_dashed_row(p) && action!=STRAIGHT) {
            if(!p->pose_mode && turn>=target-DASHED_ENTRY_EXIT_ANGLE_RAD) {
                p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
                enter_clear(p,d,now);
            }
            return;
        }
        if(action==STRAIGHT) {
            /* A target straight action also needs a real narrow exit before
             * entering clearance; loss/graphics cannot complete the action. */
            bool exit=route_is_clear_line(p,o);
            if(!exit || !adjacent) p->exit_count=0;
            if(exit && p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
            if(p->exit_count>=LINE_CONFIRM_SAMPLES) {
                p->line_exit_confirmed=true;p->line_exit_heading_rad=h;
                enter_clear(p,d,now);
                if(!p->passing_junction) anchor_next_segment(p,d,now);
            }
            return;
        }
        bool narrow=route_is_narrow_line(o);
        bool ordinary_rewind=pivot_right_angle;
        if(!p->turn_rewind_active && ordinary_rewind) {
            if(!narrow && turn>=target-0.03f && adjacent) {
                if(!p->turn_rewind_pending) {p->turn_rewind_pending=true;p->turn_rewind_ms=now;}
                if((uint32_t)(now-p->turn_rewind_ms)>=150U) p->turn_rewind_active=true;
            } else p->turn_rewind_pending=false;
        }
        /* Ordinary turns keep their angle/exit contract through gray loss.
         * Only the action bound aborts to RECOVERING; HEXAGON is separate. */
        if(!arc_row && component_recovery(p,o,d,h,now,adjacent,!narrow && p->capture_line_seen &&
           turn>=target*(1.0f-JUNCTION_EXIT_ANGLE_MARGIN_RATIO))) return;
        /* 30–40 cm 短段：前探头在转弯途中就会越过下一个节点。这里只记录
         * “转过 45° 之后”出现的带中心支路证据，作为下一段相邻交接的种子，
         * 避免把本路口自身的转角读数重复计入。 */
        if(!p->passing_junction && turn>=0.8f) {
            uint8_t tsides=0;
            if(junction_shape(o,&tsides)!=JUNCTION_EVIDENCE_NONE && tsides!=0) {
                if(p->turn_branch_samples==0) p->turn_branch_sides=tsides;
                else p->turn_branch_sides&=(uint8_t)tsides;
                if(p->turn_branch_samples<UINT8_MAX) ++p->turn_branch_samples;
            }
        }
        p->turn_capturing=narrow && turn>=route_turn_threshold_rad(p,JUNCTION_CAPTURE_MIN_RAD);
        if(p->turn_capturing) {
            if(!adjacent) p->capture_line_samples=0;
            if(p->capture_line_samples<LINE_CONFIRM_SAMPLES) ++p->capture_line_samples;
            if(!p->capture_line_seen || p->capture_line_samples>=LINE_CONFIRM_SAMPLES) {
                p->capture_line_ms=now;p->capture_line_cm=d;
            }
            p->capture_line_seen=true;
        } else p->capture_line_samples=0;
        /* 普通转弯找到连续居中窄出口即继续巡线；非90°自定义角保留角度门禁。
         * ±90° CUSTOM_TURN 与 LEFT/RIGHT 几何相同，捕到出口线后必须停止
         * 继续强转并交回位置 PID，否则会越过出口线、丢线。
         * 圆弧行须先由陀螺仪计算达到设定角（corner_arc_complete）再确认出口。 */
        bool ordinary_exit=s.action!=CUSTOM_TURN ||
            fabsf(fabsf(route_turn_target_rad(p))-JUNCTION_TURN_TARGET_RAD)<0.0001f;
        bool angle_full=turn>=target;
        float alignment=p->turn_rewind_active?fmaxf(JUNCTION_EXIT_ALIGNMENT_RAD,JUNCTION_EXIT_REWIND_RAD+0.03f):JUNCTION_EXIT_ALIGNMENT_RAD;
        bool line_ready=ordinary_exit && turn>=target-alignment && p->turn_capturing &&
            o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH;
        bool exit=narrow && fabsf(o.position)<=JUNCTION_CENTER_LIMIT &&
            (line_ready || angle_full || turn>=target-JUNCTION_EXIT_ANGLE_MARGIN_RATIO*target);
        if(!exit || !adjacent) {p->exit_count=0;p->exit_candidate_pending=false;}
        if(exit && !p->exit_candidate_pending) {
            p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
        }
        if(exit && p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
        if((!arc_row || p->corner_arc_complete) &&
           p->exit_count>=LINE_CONFIRM_SAMPLES &&
           (line_ready || angle_full || ((uint32_t)(now-p->exit_candidate_ms)>=2U*JUNCTION_EXIT_CONFIRM_MS &&
                           d-p->exit_candidate_cm>=2.0f*JUNCTION_EXIT_CONFIRM_CM))) {
            p->line_confirmed_exit_used=line_ready && !angle_full;
            p->line_exit_confirmed=true;
            p->line_exit_heading_rad=arc_row?(p->arc_base_heading_rad+route_turn_target_rad(p)):h;
            if(arc_row) {
                p->arc_just_exited=true;
                p->arc_exit_speed_cm_s=fminf(s.turn_speed,WHEEL_TARGET_MAX_CM_S);
            }
            enter_clear(p,d,now);
        }
        return;
    }
    if((uint32_t)(now-p->phase_ms)>=JUNCTION_CLEAR_TIMEOUT_MS || d-p->clear_cm>JUNCTION_CLEAR_MAX_CM) {
        fail(p,ROUTE_FAILURE_ACTION_TIMEOUT);return;
    }
    /* A passed symbol can be followed by the target corner at the 2 cm
     * boundary. Carry only a real, continuous center corridor across the pose
     * clearance reset, then let the ordinary candidate consume this frame. */
    if(p->pose_mode && p->passing_junction) {
        uint8_t sides=0;
        bool branch=junction_shape(o,&sides)!=JUNCTION_EVIDENCE_NONE;
        bool center=route_is_narrow_line(o) && !branch &&
            o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
            fabsf(o.position)<=JUNCTION_CENTER_LIMIT;
        if(adjacent && center) {
            if(!p->exit_candidate_pending) {
                p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
                p->exit_count=0;
            }
            if(p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
            if(p->exit_count>=LINE_CONFIRM_SAMPLES &&
               (uint32_t)(now-p->exit_candidate_ms)>=JUNCTION_ADJACENT_EXIT_MS &&
               d-p->exit_candidate_cm>=JUNCTION_ADJACENT_EXIT_CM) {
                p->have_approach_center=true;
                p->approach_center_ms=now;p->approach_center_cm=d;
            }
        } else {
            p->exit_count=0;p->exit_candidate_pending=false;
            if(!adjacent || !branch) p->have_approach_center=false;
        }
        bool history=adjacent && p->have_approach_center &&
            (uint32_t)(now-p->approach_center_ms)<JUNCTION_CENTER_MEMORY_MS &&
            d>=p->approach_center_cm && d-p->approach_center_cm<=JUNCTION_CENTER_MEMORY_CM;
        if(!history) unbind_bar_hold(p);
        /* A new bar after the proven corridor owns its own first sample, even
         * if it starts just before clearance completes. Never promote the
         * resistor's PASS hold, or restart this new bar on subsequent frames. */
        if(history && branch && o.line_mask==0xffU && s.turn_approach_cm>0 &&
           !s.corner_arc_enabled && s.short_link_cm==0 &&
           (s.action==LEFT || s.action==RIGHT || s.action==CUSTOM_TURN) &&
           p->bar_hold_state!=ROUTE_BAR_HOLD_PENDING) {
            p->bar_hold_state=ROUTE_BAR_HOLD_PENDING;p->bar_hold_index=p->index;
            p->bar_hold_origin_cm=d;p->bar_hold_heading_rad=h;p->bar_hold_ms=now;
            p->bar_hold_clear_count=0;p->bar_hold_complete=false;
        }
        /* 特例（用户明确允许）：R17 紧接 (275,0) 的 95 cm 行。电阻的 2 cm 离口屏蔽
         * 正好盖住紧随的真实角点横杠：等屏蔽结束时角点笔画已经消失，只能记到
         * 下一个路口才转（现场索引 14 的“过了”）。该行在已证实的中心走廊之后
         * 只要求 0.3 cm 就交回正常候选流程；角点仍须自己完成连续帧/位移确认，
         * 段距门禁、计数和解口去重其它行均不变。 */
        bool close_row=close_corner_row(&p->steps[p->index]);
        float clear_distance=close_row && history?JUNCTION_ADJACENT_EXIT_CM:ROUTE_CLEAR_POSE_CM;
        if(d-p->clear_cm<clear_distance || ((!route_is_narrow_line(o) || branch) && !history)) return;
        uint32_t center_ms=p->approach_center_ms;float center_cm=p->approach_center_cm;
        if(p->bar_hold_state==ROUTE_BAR_HOLD_PASS &&
           (close_row || (history && (branch || route_target_ready(p,d,false)))))
            p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
        if(!complete_clear(p,d,h,now) || !history) return;
        p->have_approach_center=true;p->approach_center_count=LINE_CONFIRM_SAMPLES;
        p->approach_center_ms=center_ms;p->approach_center_cm=center_cm;
        route_update_pose(p,o,d,h,now,axle_x_cm,axle_y_cm);return;
    }
    if(p->post_turn_slow && !p->passing_junction && route_current_action(p)!=STRAIGHT) {
        size_t next_idx=p->lap_boundary?0U:p->index+1U;
        float ref_h=(s.action==HEXAGON || route_uses_corner_arc(p))
            ? p->line_exit_heading_rad : (p->entry_heading+route_turn_target_rad(p));
        if(p->pose_valid && next_idx<p->count && p->steps[next_idx].segment_length_cm>0.0f) {
            float px=next_idx>0U?p->waypoint_x_cm[next_idx-1U]:p->start_x_cm;
            float py=next_idx>0U?p->waypoint_y_cm[next_idx-1U]:p->start_y_cm;
            float dx=p->waypoint_x_cm[next_idx]-px,dy=p->waypoint_y_cm[next_idx]-py;
            if(fast_hypot(dx,dy)>1e-3f) ref_h=atan2f(dy,dx)-p->start_heading_rad;
        }
        bool next_dashed=next_idx<p->count && route_scenario_dashed_row(&p->steps[next_idx]);
        if(adjacent && post_turn_sample_ok(p,o,h,ref_h,next_dashed)) {
            if(p->post_turn_samples<LINE_CONFIRM_SAMPLES) ++p->post_turn_samples;
        } else {
            p->post_turn_samples=0;
        }
    }
    /* Target maneuvers retain their pose clearance and next-segment anchor. */
    if(p->pose_mode && d-p->clear_cm>=ROUTE_CLEAR_POSE_CM) {
        complete_clear(p,d,h,now);return;
    }
    if(p->pose_mode && s.action==HEXAGON && !p->passing_junction) return;
    /* A turn has already confirmed its exit, so lateral recovery is allowed.
     * Straight passage must first prove a centered exit: a diode's side edge
     * is a valid sensor region but is not the intended straight line. */
    bool straight=route_current_action(p)==STRAIGHT;
    /* A new graphic can start before 2 cm of plain line after a turn.
     * Require a confirmed turn exit, a short continuous center corridor, then
     * three new separated-branch frames and real forward displacement.
     * Transfer only once all evidence exists; do not shorten normal dedup. */
    if(!straight && p->line_exit_confirmed && !p->passing_junction) {
        bool corridor=p->exit_candidate_pending && p->approach_center_count>=LINE_CONFIRM_SAMPLES &&
            (uint32_t)(now-p->exit_candidate_ms)>=JUNCTION_ADJACENT_EXIT_MS &&
            d-p->exit_candidate_cm>=JUNCTION_ADJACENT_EXIT_CM;
        /* 相邻路口也可能以单侧 T 形（中心+分支）出现，例如 30 cm 短段
         * (245,140)->(245,170)；这里与普通路口共用同一形状分型，
         * 仍需走廊、连续帧、侧别一致和前进位移，不直接放行。 */
        uint8_t sides=0;
        JunctionEvidence adjacent_kind=junction_shape(o,&sides);
        bool branch=adjacent_kind!=JUNCTION_EVIDENCE_NONE && sides!=0;
        if(p->next_junction_samples>0 && !(p->next_junction_sides&sides)) {
            p->next_junction_samples=0;p->candidate_reject=JUNCTION_REJECT_SIDE_CHANGE;
            ++p->candidate_restarts;
        }
        bool sensor_ready=next_segment_sensor_ready(p,d);
        /* 转弯中已越过的节点：只要按探头距离计已到达下一段长度，就用当时的
         * 侧别证据补齐交接样本，不再要求出口后的新走廊。 */
        if(sensor_ready && p->next_junction_samples==0 && p->turn_branch_samples>=LINE_CONFIRM_SAMPLES &&
           (p->turn_branch_sides&sides)) {
            p->next_junction_ms=now;p->next_junction_cm=d;
            p->next_junction_sides=p->turn_branch_sides;
            p->next_junction_samples=JUNCTION_CONFIRM_SAMPLES;
        }
        if(adjacent && branch && (corridor || p->next_junction_samples>0 || sensor_ready)) {
            if(p->next_junction_samples==0) {
                p->next_junction_ms=now;p->next_junction_cm=d;
                p->next_junction_sides=sides;
            }
            p->next_junction_sides&=sides;
            if((uint32_t)(now-p->next_junction_ms)>=JUNCTION_CONFIRM_TIMEOUT_MS) {
                fail(p,ROUTE_FAILURE_CONFIRM_TIMEOUT);return;
            }
            if(p->next_junction_samples<JUNCTION_CONFIRM_SAMPLES) ++p->next_junction_samples;
            if(p->next_junction_samples>=JUNCTION_CONFIRM_SAMPLES &&
               d-p->next_junction_cm>=JUNCTION_CONFIRM_DISTANCE_CM) {
                uint32_t candidate_ms=p->next_junction_ms;float candidate_cm=p->next_junction_cm;
                uint8_t confirmed_sides=p->next_junction_sides;
                if(!complete_clear(p,d,h,now)) return;
                p->state=ROUTE_CANDIDATE;p->phase_ms=candidate_ms;p->entry_cm=candidate_cm;
                p->candidate_count=JUNCTION_CONFIRM_SAMPLES;
                p->candidate_separated=adjacent_kind==JUNCTION_EVIDENCE_SEPARATED;
                p->candidate_kind=adjacent_kind;p->candidate_sides=confirmed_sides;
                /* Consume the already recorded real samples on the new step;
                 * recursion changes state once and cannot re-enter this branch. */
                route_update_pose(p,o,d,h,now,axle_x_cm,axle_y_cm);return;
            }
        } else p->next_junction_samples=0;
        if(adjacent && route_is_narrow_line(o) && fabsf(o.position)<=JUNCTION_CENTER_LIMIT) {
            if(p->approach_center_count<LINE_CONFIRM_SAMPLES) ++p->approach_center_count;
        } else p->approach_center_count=0;
    }
    /* A proven short corridor and new branch have priority: preserve actual
     * adjacent-junction counting instead of swallowing it as interference. */
    if(p->next_junction_samples==0 &&
       component_recovery(p,o,d,h,now,adjacent,straight ||
           (p->line_exit_confirmed && !route_is_narrow_line(o)))) return;
    bool clear=route_is_clear_line(p,o);
    if(!clear || !adjacent) {p->exit_count=0;p->exit_candidate_pending=false;}
    if(clear && !p->exit_candidate_pending) {
        p->exit_candidate_pending=true;p->exit_candidate_ms=now;p->exit_candidate_cm=d;
    }
    if(clear && p->exit_count<LINE_CONFIRM_SAMPLES) ++p->exit_count;
    if(straight && clear && p->exit_count>=LINE_CONFIRM_SAMPLES) {
        p->capture_line_ms=now;p->capture_line_cm=d;
        /* A straight target completes at its first confirmed narrow exit.
         * The following 50 ms/2 cm only unlock counting, not segment distance. */
        if(!p->passing_junction && !p->next_segment_origin_valid) {
            anchor_next_segment(p,d,now);refresh_distance(p,d,now);
        }
    }
    if(p->exit_count<LINE_CONFIRM_SAMPLES ||
       (uint32_t)(now-p->exit_candidate_ms)<JUNCTION_COUNT_CLEAR_MS ||
       d-p->exit_candidate_cm<JUNCTION_COUNT_CLEAR_CM) return;
    bool centered_exit=fabsf(o.position)<=JUNCTION_CENTER_LIMIT &&
        o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
        (straight || p->approach_center_count>=LINE_CONFIRM_SAMPLES);
    if(complete_clear(p,d,h,now) && centered_exit) {
        /* The confirmed exit already supplied real center history. Do not
         * demand three extra blank-corridor frames before the next graphic. */
        p->have_approach_center=true;p->approach_center_count=LINE_CONFIRM_SAMPLES;
        p->approach_center_ms=now;p->approach_center_cm=d;
    }
}
void route_dispatch_stop_callback(RoutePlanner *p)
{
    if(!p->stop_pending || p->callback_dispatched) return;
    p->stop_pending=false;p->callback_dispatched=true;
    if(p->stop_callback) p->stop_callback(p->index,p->callback_context);
}
