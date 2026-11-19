#ifndef ROUTE_H
#define ROUTE_H
#include "gray_sensor.h"
#include "motion_config.h"
#include <math.h>
#include <stddef.h>

typedef enum { LEFT, RIGHT, STRAIGHT, STOP, CUSTOM_TURN, HEXAGON } Action;
typedef struct {
    uint16_t junction_count; /* Count-only authorization when segment length is 0; otherwise diagnostic. */
    float turn_speed;        /* Maximum measured wheel speed before entering a turn, cm/s. */
    Action action;
    int cruise_speed;        /* cm/s, not PWM. */
    float angle_deg;         /* CUSTOM_TURN / HEXAGON: clockwise positive, unwrapped. */
    bool corner_arc_enabled;
    /* START / previous completion -> target; marked R17/Q18/Q22 rows retain
     * the preceding pivot's outgoing projection in the origin. 0 means unknown. */
    float segment_length_cm;
    float short_link_cm;     /* Explicit full corner-to-corner geometry, 0 disables; 20..40 cm. */
    /* 转弯前保持入口航向的直走总距离（cm），含候选确认和入口减速行程。
     * 配置正值的普通行遇全排横线，从首个滤波横线帧起锁航向；无横线则从路口确认起算。
     * 正值也适用于非90° CUSTOM_TURN；此阶段不使用灰度位置 PID。
     * 正值直接使用，不叠加全局接近距离；0 保留旧行为（仅90°用 TURN_PIVOT_APPROACH_CM）。
     * route_table.c 用宏分别配置普通直角和三极管角点；显式短连接仍按几何定位。 */
    float turn_approach_cm;
} RouteStep;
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
    JUNCTION_EVIDENCE_EDGE, JUNCTION_EVIDENCE_SEPARATED
} JunctionEvidence;
typedef enum {
    JUNCTION_REJECT_NONE, JUNCTION_REJECT_SHAPE, JUNCTION_REJECT_HISTORY,
    JUNCTION_REJECT_SAMPLE_GAP, JUNCTION_REJECT_SIDE_CHANGE,
    JUNCTION_REJECT_SMOOTH_EDGE
} JunctionReject;
/* Track-frame start anchor of the compiled table (x east, y south). The
 * production tables start at P(0,110) heading north; a scenario table whose
 * geometry is not reachable from P (e.g. the scheme 8 ring test, which starts
 * on the x=345 approach to the ring at (310,165)) may re-anchor it. */
typedef struct {
    float x_cm, y_cm, heading_rad;
} RouteStartPose;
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
    /* 2026-11-07 pose polygon drive (mirror of the simulator): the axle follows
     * the known hexagon with 30/60 deg pivot headings; the 8-channel bar only
     * centres the legs. */
    float target_heading;
    bool turning;
    uint8_t turn_index;
    float vertex_x_cm, vertex_y_cm;
    float leg_from_x_cm, leg_from_y_cm;
    float leg_start_cm;
    float cross_cm;
    /* 2026-11-09 环岛速度计划：顶点枢轴速度 / 直边速度（含到下一顶点的减速包络），
     * 由 hexagon_update 每周期写入，line_follow 直接采用。 */
    float speed_cm_s;
    /* 2026-11-13 整圈现场的环岛位姿锚点：入环直行按本行段距剩余推进，
     * 在 ENTERING→FOLLOWING 的枢轴点用“当前轴 + entry_lead”把固定六边形
     * 平移到该位姿。整圈 1000+ cm 的里程/航向误差可达几十 cm，固定几何的
     * 绝对位姿入口会永远到不了 V0；只平移、不旋转，保持车与环岛的相对关系
     * （方案 10 从环岛起步时该偏移≈0）。 */
    float anchor_dx_cm, anchor_dy_cm;
    /* 2026-11-15 INS circular-arc state (R = HEXAGON_ARC_RADIUS_CM). */
    float center_x_cm, center_y_cm;
    float radius_err_cm;
    float arc_progress_rad;
    float last_alpha_rad;
} HexagonNavigation;
typedef enum {
    ROUTE_BAR_HOLD_NONE, ROUTE_BAR_HOLD_PENDING, ROUTE_BAR_HOLD_PASS, ROUTE_BAR_HOLD_TARGET,
    ROUTE_BAR_HOLD_SIDE /* Partial passage evidence; no corner anchor until a fresh full bar. */
} RouteBarHoldState;
typedef struct {
    HexagonNavigation hexagon;
    RouteFailure navigation_warning;
    uint32_t navigation_recoveries;
    /* Action completion anchors the next segment before clearance unlocks counting. */
    float next_segment_origin_cm;
    uint32_t next_segment_ms;
    bool next_segment_origin_valid;
    uint16_t junctions_seen;
    bool passing_junction, final_segment_active, search_pending;
    float final_segment_origin_cm, search_origin_cm;
    uint32_t search_ms, last_sample_ms;
    float measured_left_cm_s, measured_right_cm_s;
    const RouteStep *steps;
    size_t count, index;
    RouteState state;
    RouteFailure failure;
    float origin_cm, entry_cm, entry_heading, clear_cm, approach_center_cm;
    float action_start_heading;
    float turn_approach_origin_cm;
    /* First transverse bar owns steering across candidate/pass transitions.
     * Only its original confirmed target may borrow these approach references. */
    size_t bar_hold_index;
    float bar_hold_origin_cm, bar_hold_heading_rad;
    uint32_t bar_hold_ms;
    uint8_t bar_hold_state, bar_hold_clear_count;
    bool bar_hold_complete; /* Latched once: deadline is checked before first completion. */
    bool turn_approaching; /* Straight approach before pivot, configured by the row. */
    bool turn_rewind_active, turn_rewind_pending;
    uint32_t turn_rewind_ms; /* Continuous near-target loss before one bounded rewind. */
    /* Position relative to the preceding pivot, integrated in its outgoing axis. */
    bool short_link_tracking, short_link_active;
    /* Marked geometric-corner rows reuse the projection below to retain outgoing
     * travel before exit capture. Mutually exclusive with short-link tracking. */
    bool close_corner_tracking;
    float short_link_heading, short_link_forward_cm, short_link_lateral_cm;
    float short_link_pivot_lead_cm; /* Prior pivot's measured lateral footprint, at least half-track. */
    float short_link_last_cm, short_link_last_heading;
    uint32_t short_link_ms;
    uint32_t segment_ms, phase_ms, approach_center_ms;
    uint32_t exit_candidate_ms;
    float exit_candidate_cm;
    bool exit_candidate_pending; /* 接近退出角时的连续中心出口线证据。 */
    Action repeat_action; /* 非最终轮末项的闭合动作，由 motion_config.h 初始化。 */
    uint8_t short_exit_edge_side, short_exit_edge_samples; /* Same-side short-link search window. */
    uint32_t repeat_count, completed_laps; /* 0 无限；完成末项路口确认后累计，START 清零。 */
    uint8_t candidate_count, exit_count, approach_center_count;
    bool have_approach_center;
    bool valid, stop_pending, callback_dispatched;
    bool corner_arc_complete; /* 90° 轨迹完成后保持捕线，避免纠偏回落时重进圆弧。 */
    /* 滚动转弯（局部惯导 INS）状态：由确认路口瞬间的局部里程/位姿与航向重建圆弧几何。 */
    bool arc_active;          /* 轴已到达入弯切点，开始走圆弧 */
    bool arc_just_exited;     /* 圆弧交出后到对准稳定前：保持出弯轴速/阻尼抑制并禁用回拨 */
    bool arc_confirm_valid;   /* 节点确认瞬间记录的局部 INS 状态（里程/航向/位姿） */
    bool arc_anchor_valid;
    float arc_confirm_x_cm, arc_confirm_y_cm;
    float arc_confirm_cm, arc_confirm_heading_rad;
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
    uint32_t last_arc_ms;
    bool turn_capturing, lap_boundary; /* 出口线捕获 / 非末轮 STOP 的闭合动作。 */
    bool capture_line_seen, line_exit_confirmed;
    uint8_t capture_line_samples;
    /* Pose pivot reached its full angle away from the estimated corner.
     * Remains EXECUTING until a real exit is confirmed within capture_line_ms/cm. */
    bool turn_exit_search;
    bool exit_component_extension_used; /* 宽线图形只延长一次出口搜索 */
    uint32_t capture_line_ms;
    float capture_line_cm;
    float line_exit_heading_rad;
    RouteStopCallback stop_callback;
    void *callback_context;
    bool turn_ended_on_line;
    uint8_t next_junction_samples;
    /* 短段：转弯过程中前探头已越过的相邻节点证据（含本路口前经过的节点）。 */
    uint8_t turn_branch_samples;
    uint8_t turn_branch_sides;
    uint32_t next_junction_ms;
    float next_junction_cm;
    bool candidate_separated; /* 已在转弯离口中连续确认的新分离分支证据。 */
    bool line_confirmed_exit_used;
    JunctionEvidence candidate_kind, last_confirmed_kind;
    JunctionReject candidate_reject;
    uint8_t candidate_sides; /* bit 0 left, bit 1 right; intersect across frames. */
    uint8_t next_junction_sides;
    uint8_t previous_line_mask, smooth_edge_sides;
    bool previous_line_valid;
    float previous_line_position;
    uint32_t candidate_restarts, smooth_edge_rejections;
    bool component_recovery_active, component_recovery_used;
    uint8_t component_recovery_line_samples;
    uint32_t component_recovery_ms;
    float component_recovery_cm, component_recovery_heading;
    /* ===== 2026-11-07 pose (encoder/IMU) navigation, mirrors the simulator =====
     * waypoint_x/y: absolute corner (track cm) of every row, derived in
     * route_init from the start pose plus the cumulative table chain.
     * pose_*: current axle pose, bar gap, bearing, cross-track (axle and 24 cm
     * look-ahead bar), active segment heading; pose_valid is false when the
     * caller has no pose (legacy grey-only contract / host tests). */
    /* Track-frame pose the route table is anchored on (production: P heading
     * north; route_scenario_start_pose() may select another one). A scenario
     * can still re-anchor it before route_start. */
    float start_x_cm, start_y_cm, start_heading_rad;
    bool pose_mode;
    bool pose_valid, pose_cross_valid;
    float pose_gap_bar_cm, pose_bearing_rad;
    float pose_axle_x_cm, pose_axle_y_cm;
    float pose_cross_cm, pose_cross_bar_cm, pose_seg_heading_rad;
    float pose_trigger_late_cm, turn_approach_cm;
    bool post_turn_slow;
    uint8_t post_turn_samples;
    float waypoint_x_cm[ROUTE_MAX_STEPS], waypoint_y_cm[ROUTE_MAX_STEPS];
} RoutePlanner;

/* Scenario start anchor selected by the compiled route table.
 * route.c ships a weak default = ROUTE_START_*; a table that needs another
 * origin (scheme 8 ring test) provides a strong definition. */
const RouteStartPose *route_scenario_start_pose(void);
/* Explicit R17/Q18/Q16/Q22 table rows: preserve the preceding outgoing projection,
 * then place the pivot half a track before the geometric corner after node
 * authorization — independent of when the transistor's centre+branch node was
 * confirmed. Passage dedup can shorten only after a real center corridor; the
 * gate remains. */
bool route_scenario_close_corner(const RouteStep *step);
/* 虚线行（5/5 cm）：当前行或下一行是虚线行时放宽有界丢线窗口。
 * 入口转弯确认出口后的离口及整行按固定轴行驶，不追短划或位姿横偏；
 * 末端宽横杠仍需连续帧/位移/段距门禁。默认 weak=false，路由表强定义。 */
bool route_scenario_dashed_row(const RouteStep *step);
bool route_dashed_hold(const RoutePlanner *planner);
bool route_entering_dashed_row(const RoutePlanner *planner);
/* Unwrapped target heading at the end of the current turn; when turning into
 * the dashed row in pose mode, locks onto the dashed segment's IMU track axis
 * instead of inheriting entry_heading yaw error. */
float route_turn_exit_heading_rad(const RoutePlanner *planner);
/* Speed feedback must be updated before route_update in production. */
void route_set_speed(RoutePlanner *planner, float left_cm_s, float right_cm_s);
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
/* Effective LEFT/RIGHT above includes CUSTOM_TURN direction; signed target stays unwrapped. */
bool route_uses_corner_arc(const RoutePlanner *planner);
float route_turn_target_rad(const RoutePlanner *planner);
float route_turn_threshold_rad(const RoutePlanner *planner, float right_angle_threshold);
uint32_t route_action_timeout_ms(const RoutePlanner *planner);
bool route_is_narrow_line(GrayObservation obs);
bool route_is_clear_line(const RoutePlanner *planner, GrayObservation obs);
/* 单区域但仍带“中心两路 + 侧支”证据 = 目标线与支路在 24 cm 杆下合并（环岛/分叉
 * 入口）。此时单区域质心偏向支路一侧，不能当作本行那一条线交给位置 PID。 */
bool route_gray_shows_branch(GrayObservation obs);
/* Caller MUST physically issue motor_stop / disabled output before dispatch.
 * Called in the main task, never an ISR. Callback must be short/nonblocking. */
void route_dispatch_stop_callback(RoutePlanner *planner);
#endif
