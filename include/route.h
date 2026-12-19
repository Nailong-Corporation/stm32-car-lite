#ifndef ROUTE_H
#define ROUTE_H
#include "gray_sensor.h"
#include "motion_config.h"
#include <math.h>
#include <stddef.h>

typedef enum {
    LEFT, RIGHT, STRAIGHT, STOP, CUSTOM_TURN, HEXAGON, FORK_LEFT, FORK_RIGHT, INS_EXIT
} Action;
/* 保持原表 false / true 的二值语义，显式标记从上一弯出口计距的圆弧行。 */
typedef enum { ROUTE_ARC_OFF = 0, ROUTE_ARC_GRAY = 1, ROUTE_ARC_FROM_EXIT = 2 } RouteArcMode;
typedef struct {
    /* 本段弧长里程门禁（cm，沿弯道/斜线累计）；0 表示仅按 junction_count 授权。 */
    float segment_length_cm;
    /* 仅当 segment_length_cm == 0 时作路口计数授权；正段距带半径 HEXAGON 有计数表示需直线确认，无计数表示纯 INS。 */
    uint16_t junction_count;
    /* 路口动作：
     * - LEFT / RIGHT / CUSTOM_TURN：大角度急弯（圆弧或切点枢轴）；
     * - FORK_LEFT / FORK_RIGHT：分叉路口选边高速巡线（不做定点转向）；
     * - STRAIGHT：直行通过；HEXAGON：局部 INS 圆弧绕环；STOP：终点停车。
     * 低角度缓弯无需单独写入路径表，直接并入本段弧长由高速巡线自然通过。 */
    Action action;
    int cruise_speed;        /* 本段巡航速度上限（cm/s，非 PWM）。 */
    float turn_speed;        /* 入口/过弯/分叉过口轮速上限（cm/s）。 */
    float angle_deg;         /* CUSTOM_TURN / HEXAGON 目标角。KEEP 行 ±1 表示守线侧（右正），其余为 0。 */
    RouteArcMode corner_arc_enabled; /* 大角度转弯启用局部 INS 滚动圆弧；FORK/STRAIGHT/HEXAGON/STOP 填 false。 */
    /* 非圆弧枢轴前保持航向的直走距离（cm，0 用 TURN_PIVOT_APPROACH_CM）；
     * 有段距的非圆弧 CUSTOM_TURN 填 ≥20 表示纯惯导直冲，实际接近距为 0.5 cm。
     * HEXAGON 用其设定入环直走至切点的距离（0 用 HEXAGON_ARC_APPROACH_CM）。 */
    float turn_approach_cm;
    /* 滚动圆弧单步半径（cm）：0 表示沿用全局 CORNER_ARC_RADIUS_CM。 */
    float arc_radius_cm;
} RouteStep;

/* 路径表便捷构造宏（段内低角度缓弯不建项，直接并入 segment_length_cm 连续巡线）。 */
#define ROUTE_FORK_LEFT(len, cruise, fork_spd) \
    { (len), 0U, FORK_LEFT,  (cruise), (fork_spd), 0.0f, false, 0.0f, 0.0f }
#define ROUTE_FORK_RIGHT(len, cruise, fork_spd) \
    { (len), 0U, FORK_RIGHT, (cruise), (fork_spd), 0.0f, false, 0.0f, 0.0f }
#define ROUTE_ARC_LEFT(len, cruise, turn_spd) \
    { (len), 0U, LEFT,       (cruise), (turn_spd), 0.0f, true,  0.0f, 0.0f }
#define ROUTE_ARC_RIGHT(len, cruise, turn_spd) \
    { (len), 0U, RIGHT,      (cruise), (turn_spd), 0.0f, true,  0.0f, 0.0f }
#define ROUTE_ARC_LEFT_R(len, cruise, turn_spd, radius_cm) \
    { (len), 0U, LEFT,       (cruise), (turn_spd), 0.0f, true,  0.0f, (radius_cm) }
#define ROUTE_ARC_RIGHT_R(len, cruise, turn_spd, radius_cm) \
    { (len), 0U, RIGHT,      (cruise), (turn_spd), 0.0f, true,  0.0f, (radius_cm) }
/* 旁侧平行虚线抗干扰滚动圆弧：keep_side = -1 靠左守实线(右侧有虚线)，+1 靠右守实线(左侧有虚线)。 */
#define ROUTE_ARC_LEFT_KEEP(len, cruise, turn_spd, keep_side) \
    { (len), 0U, LEFT,       (cruise), (turn_spd), (float)(keep_side), true, 0.0f, 0.0f }
#define ROUTE_ARC_RIGHT_KEEP(len, cruise, turn_spd, keep_side) \
    { (len), 0U, RIGHT,      (cruise), (turn_spd), (float)(keep_side), true, 0.0f, 0.0f }
#define ROUTE_ARC_LEFT_KEEP_R(len, cruise, turn_spd, keep_side, radius_cm) \
    { (len), 0U, LEFT,       (cruise), (turn_spd), (float)(keep_side), true, 0.0f, (radius_cm) }
#define ROUTE_ARC_RIGHT_KEEP_R(len, cruise, turn_spd, keep_side, radius_cm) \
    { (len), 0U, RIGHT,      (cruise), (turn_spd), (float)(keep_side), true, 0.0f, (radius_cm) }
/* 阶梯三直边均从前一圆弧修正原点计距，灰度只能在各自窗口内提前。 */
#define ROUTE_INS_LEFT_KEEP_R(len, cruise, spd, side, radius) \
    { (len), 0U, LEFT,  (cruise), (spd), (side), ROUTE_ARC_FROM_EXIT, 0.0f, (radius) }
#define ROUTE_INS_RIGHT_KEEP_R(len, cruise, spd, side, radius) \
    { (len), 0U, RIGHT, (cruise), (spd), (side), ROUTE_ARC_FROM_EXIT, 0.0f, (radius) }
#define ROUTE_PIVOT_LEFT(len, cruise, turn_spd, approach) \
    { (len), 0U, LEFT,       (cruise), (turn_spd), 0.0f, false, (approach), 0.0f }
#define ROUTE_PIVOT_RIGHT(len, cruise, turn_spd, approach) \
    { (len), 0U, RIGHT,      (cruise), (turn_spd), 0.0f, false, (approach), 0.0f }
#define ROUTE_STRAIGHT(len, cruise, pass_spd) \
    { (len), 0U, STRAIGHT,   (cruise), (pass_spd), 0.0f, false, 0.0f, 0.0f }
#define ROUTE_STRAIGHT_GAP(len, cruise, pass_spd, min_cm) \
    { (len), 0U, STRAIGHT,   (cruise), (pass_spd), 0.0f, false, (min_cm), 0.0f }
#define ROUTE_STOP(len, cruise, stop_spd) \
    { (len), 0U, STOP,       (cruise), (stop_spd), 0.0f, false, 0.0f, 0.0f }
/* 终点全速冲线：不减速直接冲过终点横线，过门禁并连续丢线 >= loss_cm 后停车完成。 */
#define ROUTE_STOP_SPRINT(len, cruise) \
    { (len), 0U, STOP,       (cruise), (float)(cruise), 0.0f, false, 5.0f, 0.0f }
#define ROUTE_CUSTOM_TURN(len, cruise, turn_spd, deg, arc, approach) \
    { (len), 0U, CUSTOM_TURN, (cruise), (turn_spd), (deg), (arc), (approach), 0.0f }
#define ROUTE_CUSTOM_TURN_R(len, cruise, turn_spd, deg, arc, approach, radius_cm) \
    { (len), 0U, CUSTOM_TURN, (cruise), (turn_spd), (deg), (arc), (approach), (radius_cm) }
/* 在分叉前直线上确认窄线后接管。接近距相对预计交叉位置。INS_EXIT 从上个圆弧结束处计距，直行捕线。 */
#define ROUTE_LINE_ARC(len, cruise, speed, deg, approach, radius) \
    { (len), 1U, HEXAGON, (cruise), (speed), (deg), false, (approach), (radius) }
#define ROUTE_INS_EXIT(min_cm, speed) \
    { (min_cm), 0U, INS_EXIT, (speed), (speed), 0.0f, false, 0.0f, 0.0f }
#define ROUTE_HEXAGON(len, cruise, turn_spd, deg, approach) \
    { (len), 0U, HEXAGON,     (cruise), (turn_spd), (deg), false, (approach), 0.0f }
#define ROUTE_HEXAGON_R(len, cruise, turn_spd, deg, approach, radius_cm) \
    { (len), 0U, HEXAGON,     (cruise), (turn_spd), (deg), false, (approach), (radius_cm) }
typedef enum {
    ROUTE_FOLLOW, ROUTE_CANDIDATE, ROUTE_EXECUTING, ROUTE_CLEARING,
    ROUTE_FINISHED, ROUTE_FAILED, ROUTE_DISABLED, ROUTE_BRAKING, ROUTE_RECOVERING
} RouteState;
/* 保留首个失败原因，区分可重启的路径停车与编码器/任务锁定故障。 */
typedef enum {
    ROUTE_FAILURE_NONE, ROUTE_FAILURE_INVALID, ROUTE_FAILURE_WINDOW,
    ROUTE_FAILURE_CONFIRM_TIMEOUT = 4, /* 旧路段超时值 3 停用，其余诊断编号保持。 */
    ROUTE_FAILURE_ACTION_TIMEOUT, ROUTE_FAILURE_TURN_LIMIT, ROUTE_FAILURE_WRONG_WAY,
    ROUTE_FAILURE_SEARCH = 9, ROUTE_FAILURE_ENTRY_SPEED = 10,
    ROUTE_FAILURE_EXIT_LOST = 11, /* 已捕获出口再次失线，超过独立时间/距离边界。 */
    ROUTE_FAILURE_CLEAR_LINE_LOST = 12, /* 直行过口未恢复可靠出口线，禁止长距离盲行。 */
    ROUTE_FAILURE_EXIT_RECAPTURE = 8, /* 捕获/离口超距仍未稳定回线。 */
    ROUTE_FAILURE_BRAKE_DISTANCE = 13 /* 末段余量耗尽仍超入口轮速。 */
} RouteFailure;
typedef void (*RouteStopCallback)(size_t step_index, void *context);
typedef enum {
    JUNCTION_EVIDENCE_NONE, JUNCTION_EVIDENCE_CENTER_BRANCH,
    JUNCTION_EVIDENCE_EDGE, JUNCTION_EVIDENCE_SEPARATED, JUNCTION_EVIDENCE_INS
} JunctionEvidence;
typedef enum {
    JUNCTION_REJECT_NONE, JUNCTION_REJECT_SHAPE, JUNCTION_REJECT_HISTORY,
    JUNCTION_REJECT_SAMPLE_GAP, JUNCTION_REJECT_SIDE_CHANGE,
    JUNCTION_REJECT_SMOOTH_EDGE
} JunctionReject;
/* Independent sub-FSM while RouteState remains EXECUTING. */
typedef enum {
    HEXAGON_OFF, HEXAGON_ENTERING, HEXAGON_FOLLOWING,
    HEXAGON_EXIT_CANDIDATE, HEXAGON_EXITING, HEXAGON_DONE
} HexagonState;
typedef struct {
    HexagonState state;
    uint32_t phase_ms, action_ms, line_ms, branch_ms, center_ms;
    float phase_cm, line_cm, branch_cm, center_cm, hold_heading;
    uint8_t line_samples, branch_samples, center_samples;
    bool line_seen, use_line, center_pending, exit_armed;
    float target_heading;
    bool turning;
    float speed_cm_s;
    /* Generic INS circular-arc state (R = HEXAGON_ARC_RADIUS_CM), dynamically anchored at entry. */
    float center_x_cm, center_y_cm;
    float radius_err_cm;
    float arc_progress_rad;
    float last_alpha_rad;
} HexagonNavigation;
typedef enum {
    ROUTE_BAR_HOLD_NONE, ROUTE_BAR_HOLD_PENDING, ROUTE_BAR_HOLD_PASS, ROUTE_BAR_HOLD_TARGET,
    ROUTE_BAR_HOLD_SIDE /* Partial passage evidence; no corner anchor until a fresh full bar. */
} RouteBarHoldState;
typedef enum {
    CORNER_ARC_ENABLED_OK = 0,
    CORNER_ARC_DISABLED_CONFIG = 1,
    CORNER_ARC_DISABLED_RADIUS = 2,
    CORNER_ARC_DISABLED_ACTION = 3,
    CORNER_ARC_DISABLED_NEXT_LEG = 4,
    CORNER_ARC_DISABLED_BRAKE_OVERRUN = 5
} CornerArcDisabledReason;
typedef struct {
    /* 每帧访问的字段集中在前部，Cortex-M3 可使用短偏移指令。 */
    const RouteStep *steps;
    size_t count, index;
    RouteState state;
    RouteFailure failure;
    bool passing_junction, final_segment_active, search_pending;
    bool dash_ins_armed; /* 上个圆弧已到角并重建了本段原点。 */
    bool pose_mode;
    bool pose_valid;
    uint8_t candidate_count, exit_count, approach_center_count;
    bool have_approach_center, have_approach_center_heading;
    bool corner_arc_complete; /* 90° 轨迹完成后保持捕线，避免纠偏回落时重进圆弧。 */
    /* 滚动转弯（局部惯导 INS）状态：由确认路口瞬间的局部里程/位姿与航向重建圆弧几何。 */
    bool arc_active;          /* 轴已到达入弯切点，开始走圆弧 */
    bool arc_just_exited;     /* 圆弧交出后到对准稳定前：保持出弯轴速/阻尼抑制并禁用回拨 */
    bool arc_confirm_valid;   /* 节点确认瞬间记录的局部 INS 状态（里程/航向/位姿） */
    bool arc_anchor_valid;
    bool turn_approaching; /* Straight approach before pivot, configured by the row. */
    bool turn_capturing, lap_boundary; /* 出口线捕获 / 非末轮 STOP 的闭合动作。 */
    bool capture_line_seen, line_exit_confirmed;
    float origin_cm, entry_cm, entry_heading, clear_cm, approach_center_cm;
    float action_start_heading;
    float turn_approach_origin_cm;
    RouteFailure navigation_warning;
    uint32_t navigation_recoveries;
    /* Action completion anchors the next segment before clearance unlocks counting. */
    float next_segment_origin_cm;
    uint32_t next_segment_ms;
    bool next_segment_origin_valid;
    uint16_t junctions_seen;
    float final_segment_origin_cm, search_origin_cm;
    uint32_t search_ms, last_sample_ms;
    float measured_left_cm_s, measured_right_cm_s;
    /* First transverse bar owns steering across candidate/pass transitions.
     * Only its original confirmed target may borrow these approach references. */
    size_t bar_hold_index;
    float bar_hold_origin_cm, bar_hold_heading_rad;
    uint32_t bar_hold_ms;
    uint8_t bar_hold_state, bar_hold_clear_count;
    bool bar_hold_complete; /* Latched once: deadline is checked before first completion. */
    uint32_t segment_ms, phase_ms, approach_center_ms;
    uint32_t exit_candidate_ms;
    float exit_candidate_cm;
    bool exit_candidate_pending; /* 接近退出角时的连续中心出口线证据。 */
    Action repeat_action; /* 非最终轮末项的闭合动作，由 motion_config.h 初始化。 */
    uint32_t repeat_count, completed_laps; /* 0 无限；完成末项路口确认后累计，START 清零。 */
    float approach_center_heading_rad;
    bool valid, stop_pending, callback_dispatched;
    bool sprint_loss_confirmed; /* 末圈冲刺全丢线，门禁前不报完赛。 */
    float arc_confirm_x_cm, arc_confirm_y_cm;
    float arc_confirm_cm, arc_confirm_heading_rad, arc_confirm_raw_heading_rad;
    float arc_base_heading_rad; /* 圆弧基准切线航向（由确认航向/当前段方向对齐） */
    float arc_corner_cm, arc_start_cm; /* 1D INS 确认角点里程与入弧切点里程 */
    float arc_exit_speed_cm_s; /* 本次圆弧交出时的设定轮速上限（cm/s） */
    float arc_anchor_x_cm, arc_anchor_y_cm;
    float arc_roll_cm;        /* 距入弯切点的剩余直走距离（>0 = 还没到） */
    float arc_progress_rad;   /* 已走过的圆弧角度 0..pi/2 */
    float arc_radius_err_cm;  /* 实测半径 - R（>0 = 轴在圆外） */
    float arc_desired_heading_rad; /* 圆弧切线目标航向（直走阶段为入弯段航向） */
    float arc_outer_cm_s;     /* 外轮目标速度 */
    float arc_diff_cm_s;      /* 已限幅的差速（正 = 外轮在左） */
    float arc_diff_slew_cm_s;
    float arc_lateral_cm;     /* 轴偏离入弯段线的横向距离 */
    float arc_along_cm;       /* 轴在出弯段方向上的投影（距角点） */
    float arc_across_cm;      /* 轴偏离出弯段线的横向距离（带符号） */
    float arc_heading_err_rad;
    float arc_yaw_rate_rad_s;
    float arc_last_heading;
    float arc_settle_rad;
    float arc_exit_lead_rad;
    float arc_entry_lead_rad;
    float arc_entry_x_cm, arc_entry_y_cm;
    bool arc_entry_override;
    bool arc_brake_fallback_pivot;
    uint8_t arc_disabled_reason; /* CornerArcDisabledReason */
    uint32_t last_arc_ms;
    uint8_t capture_line_samples;
    uint32_t capture_line_ms;
    float capture_line_cm;
    float line_exit_heading_rad;
    RouteStopCallback stop_callback;
    void *callback_context;
    bool turn_ended_on_line;
    bool candidate_separated; /* 已在转弯离口中连续确认的新分离分支证据。 */
    bool line_confirmed_exit_used;
    JunctionEvidence candidate_kind, last_confirmed_kind;
    JunctionReject candidate_reject;
    uint8_t candidate_sides; /* bit 0 left, bit 1 right; intersect across frames. */
    uint16_t previous_line_mask;
    uint8_t smooth_edge_sides;
    bool previous_line_valid;
    float previous_line_position;
    uint32_t candidate_restarts, smooth_edge_rejections;
    /* Local 2D odometry pose (used strictly for local INS corner-arc / hexagon / clearing;
     * segments themselves follow curved/diagonal lines by arc-length, not global straight waypoints). */
    float start_x_cm, start_y_cm, start_heading_rad;
    float pose_axle_x_cm, pose_axle_y_cm;
    float turn_approach_cm;
    bool post_turn_slow;
    uint8_t post_turn_samples;
    /* 以下均为本次运行的临时数据，route_start() 从此处起统一清零。 */
    uint8_t ins_gap_samples; /* 普通直行跨缺口计数，八字出口不使用。 */
    /* 出八字授权现场，保留至下一次 START，供终点失线后 DAP 回读。 */
    float ins_trigger_progress_cm;
    uint16_t ins_trigger_mask;
    uint8_t ins_trigger_gap_samples; /* 旧诊断布局保留，纯惯导出口恒为 0。 */
    bool ins_trigger_by_distance;
    /* 每段独立的直线观测，单位为 rad、灰度权重、cm。 */
    float grid_angle, grid_position;
    float survey_x, survey_y, survey_d, survey_h;
    uint8_t survey_state;
    /* 八字入口横轴的单位向量、投影原点与回程进度，均不跨圈累计。 */
    bool return_axis_valid, return_line_visible, return_sweeping;
    bool return_stripe_seen, return_inner_path; /* 仅用于离弧后的搜线基准。 */
    uint16_t return_scan_mask; /* 末弧回线窗口内滤波目标线掩码按位或 */
    float return_dx, return_dy, return_d, return_pos;
    float return_cross_cm; /* 末弧收尾和捕线期间补偿后的横偏估计，向外为正 */
    float return_lead_cm; /* 下环实测外扩量折算的末弧提前量 */
    float return_cut_cm;  /* 下环到角锁存，末弧半径缩减量的一半 */
    float triangle_x_cm; /* 预计探头扫到 X 分支时的累计里程，允许一次小范围校正。 */
    float triangle_exit_x_cm, triangle_exit_y_cm; /* 首弧切点平移到出口直线 */
    bool triangle_exit_valid;
    bool triangle_x_corrected;
    uint16_t triangle_lane_mask;
    HexagonNavigation hexagon;
#if GRAY_CHANNEL_COUNT == 16U && BLACKBOX_LOG_ENABLED
    /* 每边每厘米原始滤波掩码的并集。每次 START 清零，停车保留。 */
    uint16_t dash_mask_by_cm[3][128];
#endif
    uint16_t node_mask_by_cm[48]; /* X 前后，段距 64+i 至 65+i cm 的滤波掩码按位或。 */
    uint16_t ins_mask_by_cm[44]; /* 出八字第 i 到 i+1 cm 内所有滤波后目标线掩码的按位或。 */
} RoutePlanner;

/* Unwrapped target heading at the end of the current turn. */
float route_turn_exit_heading_rad(const RoutePlanner *planner);
/* Speed feedback must be updated before route_update in production. */
void route_set_speed(RoutePlanner *planner, float left_cm_s, float right_cm_s);
/* 三角形捕线后的九宫格 Y 形入口。调用者已确认当前路径行有效。 */
bool route_is_grid_entry(const RoutePlanner *planner);
bool route_target_ready(const RoutePlanner *planner, float distance_cm, bool next_junction);
bool route_bar_hold_active(const RoutePlanner *planner, float distance_cm);
bool route_bar_hold_caps_speed(const RoutePlanner *planner, float distance_cm);
/* Start a bounded soft recovery; false means a hard safety/loss fault. */
bool route_recover_navigation(RoutePlanner *planner, float distance_cm, float heading_rad, uint32_t now_ms);
size_t route_planning_index(const RoutePlanner *planner);
float route_planning_origin(const RoutePlanner *planner);
float route_planning_entry_speed_limit(const RoutePlanner *planner);
float route_cruise_speed(const RoutePlanner *planner);
/* Target maneuver's measured entry cap, also used before the target junction. */
float route_entry_speed_limit(const RoutePlanner *planner);
/* 回程轴横偏向外为正。末弧转向即车体系内侧方向，未进入捕线窗时返回 0。 */
float route_eight_return_inward(const RoutePlanner *p);

extern const RouteStep route[];
extern const size_t route_count;
void route_init(RoutePlanner *planner, const RouteStep *steps, size_t count,
                 RouteStopCallback callback, void *context);
void route_start(RoutePlanner *planner, float distance_cm, uint32_t now_ms);
/* Legacy entry point always returns false: explicit START is required. */
bool route_resume(RoutePlanner *planner, RouteState failed_phase, float distance_cm,
                  float heading_rad, uint32_t now_ms);
/* Full entry point: axle pose in track cm (x east, y south, origin at P).
 * Pass NaN/NaN (or build with POSE_NAV_ENABLED=0) for the legacy grey-only path. */
void route_update_pose(RoutePlanner *planner, GrayObservation obs, float distance_cm,
                       float heading_rad, uint32_t now_ms,
                       float axle_x_cm, float axle_y_cm);
/* Legacy wrapper keeps the historical five-argument call sites (host tests). */
static inline void route_update(RoutePlanner *planner, GrayObservation obs, float distance_cm,
                                float heading_rad, uint32_t now_ms)
{
    route_update_pose(planner, obs, distance_cm, heading_rad, now_ms, NAN, NAN);
}
/* 返回有效方向：CUSTOM_TURN / HEXAGON 按符号映射 LEFT/RIGHT；非末轮 STOP 使用闭合动作。 */
Action route_current_action(const RoutePlanner *planner);
/* 判断动作是否为分叉选边巡线（FORK_LEFT / FORK_RIGHT）。 */
#if ROUTE_FORK_ENABLED
bool route_action_is_fork(Action action);
/* 返回当前是否处于分叉选边高速巡线模式：-1 靠左、+1 靠右、0 普通巡线。 */
int route_fork_bias_dir(const RoutePlanner *planner, float distance_cm);
#else
static inline bool route_action_is_fork(Action a) { (void)a; return false; }
static inline int route_fork_bias_dir(const RoutePlanner *p, float d) { (void)p; (void)d; return 0; }
#endif
/* 返回旁侧平行虚线守实线方向：-1 守左(右侧虚线)、+1 守右(左侧虚线)、0 普通巡线。 */
int route_side_dash_keep_dir(const RoutePlanner *planner);
#if GRAY_CHANNEL_COUNT == 16U
bool route_keep_lane(GrayObservation *obs, int keep_dir);
#endif
/* Effective LEFT/RIGHT above includes CUSTOM_TURN direction; signed target stays unwrapped. */
bool route_uses_corner_arc(const RoutePlanner *planner);
bool route_is_ins_straight_push(const RoutePlanner *planner);
bool route_is_ins_hexagon_arc(const RoutePlanner *planner);
/* 路径已报错时传入报错前的阶段。弧间跟线仍由惯导控制。 */
bool route_ins_active(const RoutePlanner *planner, RouteState phase);
bool route_is_triangle_arc(const RoutePlanner *planner);
bool route_is_stop_sprint(const RoutePlanner *planner);
float route_step_arc_radius_cm(const RouteStep *step);
float route_step_hexagon_radius_cm(const RouteStep *step);
float route_hexagon_radius_cm(const RoutePlanner *p);
float route_arc_radius_cm(const RoutePlanner *planner);
float route_corner_arc_settle_rad(float target_rad, float axle_speed_cm_s);
float route_corner_arc_settle_rad_r(float target_rad, float axle_speed_cm_s, float radius_cm);
float route_turn_target_rad(const RoutePlanner *planner);
float route_turn_threshold_rad(const RoutePlanner *planner, float right_angle_threshold);
uint32_t route_action_timeout_ms(const RoutePlanner *planner);
bool route_narrow(const GrayObservation *obs);
static inline bool route_is_narrow_line(GrayObservation obs)
{
    return route_narrow(&obs);
}
bool route_centered(const GrayObservation *obs);
static inline bool route_post_turn_centered(GrayObservation obs)
{
    return route_centered(&obs);
}
bool route_clear(const RoutePlanner *planner, const GrayObservation *obs);
static inline bool route_is_clear_line(const RoutePlanner *planner, GrayObservation obs)
{
    return route_clear(planner, &obs);
}
/* 单区域但仍带“中心两路 + 侧支”证据 = 目标线与支路在 24 cm 杆下合并（环岛/分叉
 * 入口）。此时单区域质心偏向支路一侧，不能当作本行那一条线交给位置 PID。 */
bool route_has_branch(const GrayObservation *obs);
static inline bool route_gray_shows_branch(GrayObservation obs)
{
    return route_has_branch(&obs);
}
/* Caller MUST physically issue motor_stop / disabled output before dispatch.
 * Called in the main task, never an ISR. Callback must be short/nonblocking. */
void route_dispatch_stop_callback(RoutePlanner *planner);
#endif
