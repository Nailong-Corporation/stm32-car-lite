#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H
#include "odometry.h"
#include "braking_planner.h"
#include "route.h"
#include "speed_control.h"
#include "steer_control.h"

typedef enum { LINE_IDLE, LINE_TRACKING, LINE_GAP_HOLD, LINE_JUNCTION, LINE_STOPPED } LineState;
typedef enum { HEADING_ENCODER, HEADING_IMU } HeadingSource;
typedef enum { HEADING_FALLBACK_NONE, HEADING_FALLBACK_STARTUP,
               HEADING_FALLBACK_DATA, HEADING_FALLBACK_I2C } HeadingFallbackReason;
/* IMU 采样状态（issue #9）：区分“本轮无新样本”与“数据不可信”。
 * 旧 bool 接口把两者混成 false，使正常的 1 kHz/200 Hz 采样相位竞争也会
 * 永久锁定编码器。STALE 保持上一帧航向；I2C 失败需连续多帧确认；
 * 数据非法（NaN/越界角速度/俯仰保护）仍立即降级。 */
typedef enum {
    HEADING_SAMPLE_OK = 0,
    HEADING_SAMPLE_STALE = 1,
    HEADING_SAMPLE_FAULT_I2C = 2,
    HEADING_SAMPLE_FAULT_DATA = 3
} HeadingSample;
typedef enum {
    LINE_STOP_NONE, LINE_STOP_REQUEST, LINE_STOP_LOST, LINE_STOP_FAULT,
    LINE_STOP_ENCODER, LINE_STOP_CALIBRATION, LINE_STOP_ROUTE, LINE_STOP_ROUTE_COMPLETE,
    LINE_STOP_IMU, LINE_STOP_TILT
} LineStopReason;
/* 最近一次启动请求或自动恢复的结果；避免启动门禁静默拒绝。 */
typedef enum {
    LINE_START_NONE, LINE_START_ACCEPTED, LINE_START_REJECTED_LINE,
    LINE_START_REJECTED_CALIBRATION, LINE_START_REJECTED_ROUTE,
    LINE_START_REJECTED_FAULT, LINE_START_ALREADY_RUNNING, LINE_START_AUTO_RESUMED
} LineStartResult;
/* 20 ms 历史陀螺航向环缓冲（抗全白/全黑/斑马线进入边沿畸变）。 */
#define HEADING_HISTORY_CAPACITY 16U
typedef struct {
    uint32_t ms;
    float heading_rad;
} HeadingHistorySample;
#if BLACKBOX_LOG_ENABLED
/* 停车时在清零输出之前锁存；正常采样不覆盖，START/自动恢复接受后清空。
 * 只保存在 RAM，复位/断电后丢失；数据用于停稳后读取，不要求运行中断点。 */
typedef struct {
    bool valid;
    LineStopReason reason;
    LineState state_before_stop;
    RouteState route_state, route_state_before_update;
    RouteFailure route_failure;
    SpeedFault speed_fault;
    uint8_t speed_fault_wheel;
    GrayObservation observation;
    EncoderCounts counts;
    uint32_t sample_ms, reliable_age_ms, route_phase_age_ms;
    uint32_t route_index;
    uint16_t junctions_seen;
    bool final_segment_active;
    float final_segment_progress_cm;
    float dt_s, base; /* base 在编码器模式为 cm/s，普通 PWM 模式为 PWM 指令。 */
    float left_target_cm_s, right_target_cm_s;
    float left_speed_cm_s, right_speed_cm_s;
    float distance_cm, route_progress_cm, clear_progress_cm, turn_rad;
    float actual_turn_rad; /* 实际动作起点以来的转角；turn_rad 相对规划入口轴。 */
    uint32_t exit_candidate_age_ms;
    float exit_candidate_progress_cm;
    bool exit_candidate_pending;
    uint8_t exit_confirm_samples;
    bool handoff_early;
    float segment_start_progress_cm;
    bool turn_exit_branch;
    uint16_t exit_line_mask;
    float braking_accel_cm_s2, braking_required_cm_s2;
    uint32_t braking_reverse_ms;
    bool braking_imu_used, braking_reverse_active;
    HeadingSource heading_source;
    HeadingFallbackReason heading_fallback_reason;
    uint32_t heading_fallback_ms;
} LineStopSnapshot;
typedef struct {
    bool valid, handed_off;
    bool capture_seen;
    bool line_confirmed_exit;
    uint32_t capture_ms;
    float capture_turn_rad, capture_left_target_cm_s, capture_right_target_cm_s;
    uint16_t capture_mask;
    bool inertial_entry;      /* 此次由局部惯导触发。 */
    float confirm_progress_cm; /* 圆弧确认时相对本段原点的里程。 */
    uint32_t clearing_ms, handoff_ms;
    float clearing_turn_rad, minimum_turn_rad, handoff_turn_rad;
    uint16_t clearing_mask, handoff_mask;
} TurnExitDiagnostics;
/* 按路径行保留发车到八字出口的独立记录，包含阶梯的四个角。 */
#define TURN_EXIT_COUNT 32U
/* 最近的转弯采样，停车后保留；20 ms 间隔，循环覆盖（轻量化精简至 32 帧省 RAM）。 */
#define TURN_TRACE_CAPACITY 32U
typedef struct {
    uint32_t ms;
    float distance_cm, turn_rad, position;
    float left_target, right_target, left_speed, right_speed;
    uint16_t mask;
    uint8_t kind, route_state, capturing;
} TurnTraceSample;
typedef struct {
    TurnTraceSample samples[TURN_TRACE_CAPACITY];
    uint32_t last_ms;
    uint8_t next, count;
} TurnTrace;
/* Full control-period input/output-state record; freezes at first stop（精简至 64 帧省 ~3.5 KB RAM）。 */
#define NAVIGATION_TRACE_CAPACITY 64U
typedef struct {
    uint32_t ms;
    float dt_s, heading_rad, distance_cm, left_speed_cm_s, right_speed_cm_s;
    uint32_t route_index;
    uint16_t junctions_seen;
    EncoderCounts counts;
    uint16_t raw_mask, line_mask, prefilter_mask;
    uint8_t observation;
    uint8_t route_before, route_after, evidence, sides, rejection, heading_source;
    uint8_t candidate_samples, stop_reason;
} NavigationTraceSample;
typedef struct {
    NavigationTraceSample samples[NAVIGATION_TRACE_CAPACITY];
    uint16_t next, count;
} NavigationTrace;
#endif
typedef struct {
    LineState state;
    LineStopReason stop_reason, bypassed_stop_reason;
    LineStartResult start_result;
    bool have_reliable, abnormal;
    /* 方框内发车直行捕线阶段：收到 START 后立即保持初始姿态直行，
     * 忽略无线/全白方框边缘，直到捕到稳定窄线才归零距离/路径原点并开始巡线。 */
    bool start_line_seeking;
    bool exit_accelerating; /* 低速离口完成后快速加速，达到规划目标后清除。 */
    bool post_turn_aligning; /* 出弯未完成灰度居中+实际航向对准：期间缓慢提速，达标后切快速提速。 */
    uint8_t post_turn_align_samples;
    uint8_t valid_count;
    uint8_t single_line_count;
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
    uint16_t split_gap; /* 仅供普通巡线，保留路口与发车使用的原始观测。 */
    uint8_t split_count, split_weak;
#endif
    bool gray_bus_healthy;
    uint8_t gray_fault_streak;
    bool imu_yaw_rate_sample_valid;
    float reliable_position, base, correction, left_target_cm_s, right_target_cm_s;
    float hold_heading_rad, abnormal_origin_cm;
    float held_pwm_correction; /* Open-loop interference hold, not measured heading. */
    float yaw_rate_rad_s; /* 当前有效偏航角速度（IMU 优先直接角速度，否则编码器微分），右转正。 */
    float outer_omega_ref_rad_s; /* 外环/航向保持输出给角速度内环的参考角速度 (rad/s)。 */
    float imu_yaw_rate_sample_rad_s;
    Odometry odometry;
    RoutePlanner route;
    SpeedControl speed;
    BrakingSlew braking_slew;
    bool braking_active;
    float braking_origin_cm;
    float braking_accel_cm_s2, braking_previous_speed_cm_s;
    /* 本轮 START 以来、速度包络真正在限速时观测到的最负减速度（cm/s²，负值）。
     * 只用于标定 BRAKING_SAFE_DECEL_CM_S2，不参与任何控制决策。 */
    float braking_accel_min_cm_s2;
    float braking_required_cm_s2;
    uint32_t braking_reverse_ms;
    bool braking_speed_primed, braking_imu_used, braking_reverse_active;
    bool braking_imu_sample_valid;
    float braking_imu_sample_cm_s2;
    Pid pid; /* 外环非线性 PD 状态（输出期望角速度 rad/s，或 PWM 模式半差）。 */
    Pid pivot_pid; /* 紧凑切点枢轴角度 PID 状态（含近目标抗饱和积分与零滞后角速度阻尼）。 */
    SteerInnerLoop inner_yaw; /* 内环陀螺仪角速度环（LADRC 默认 / 高速 PID 备选）。 */
    MotorCommand command; /* Final PWM output in either mode. */
    uint32_t start_seek_ms;
    float start_seek_distance_cm;
    HeadingHistorySample heading_history[HEADING_HISTORY_CAPACITY];
    uint8_t heading_history_next, heading_history_count;
    uint32_t heading_history_last_ms;
    float turn_yaw_rate_rad_s; /* 航向增量低通值，仅用于转弯对齐门禁判断。 */
    bool exit_heading_pending; /* 捕线后未对齐：相邻非目标过口暂用几何出口轴。 */
    float exit_heading_rad, exit_heading_origin_cm;
    float post_turn_heading_rad; /* 本次转弯期望出弯航向（供非位姿或编码器降级对准判据使用）。 */
    bool stop_sprint_esc_off; /* 末段全速冲刺确认出弯回正后锁存关闭负压风扇。 */
    float startup_elapsed_s; /* 每次明确 START 重新计时。 */
    uint32_t last_reliable_ms;
    uint32_t sample_ms;
    float sample_dt_s;
    GrayObservation observation;
    EncoderCounts sample_counts;
    RouteState route_state_before_update;
    HeadingSource heading_source;
    HeadingFallbackReason heading_fallback_reason;
    uint32_t heading_fallback_ms; /* Sticky until line_follow_init / MCU reset. */
    /* issue #9：IMU 采样状态与降级确认。
     * imu_fault_streak 在 I2C 失败帧累计，只有 OK（新样本）清零；STALE
     * 既不计失败也不清零，避免“失败/无新样本”交替时永远不降级。
     * imu_heading_last_* 保存最近一次可用航向，短暂故障期间继续使用。 */
    uint8_t imu_sample_state; /* 最近一次 HeadingSample（诊断）。 */
    uint8_t imu_fault_streak; /* 连续 I2C 失败帧数。 */
    bool imu_heading_last_valid;
    float imu_heading_last_rad;
    /* 灰度总线运行期健康状态（Issue #13）：默认 true，故障时屏蔽旧掩码并有界停车。 */
    uint32_t gray_fault_count;
    uint32_t gray_fault_since_ms;
    float gray_fault_origin_cm;
    /* 纯巡线模式（PRESET_ROUTE_ENABLED=0）急弯转弯搜索状态（Issue #2）。 */
    int8_t pure_corner_dir;
    uint32_t pure_corner_armed_ms;
    float pure_corner_armed_cm;
    bool pure_corner_searching;
    uint32_t pure_corner_start_ms;
    float pure_corner_start_cm;
    float pure_corner_start_heading_rad;
    float pure_corner_start_speed_cm_s;
    /* 2026-11-08 START 时对齐 IMU 相对航向的零点：位姿导航假设「START 瞬间车头朝向
     * 赛道起点航向、里程位姿为零」。上电后被搬动/旋转过的车体会让相对航向不为 0，
     * 旧换算 world = h − π/2 会把本行 waypoint 算到车后，位姿触发在 d≈0 就接受动作
     * （现场表现为一按 START 就左转，而不是先直行）。 */
    float imu_heading_offset_rad;
#if BLACKBOX_LOG_ENABLED
    LineStopSnapshot stop_snapshot;
    /* 停止后仍可读取先前各角的确认里程、灰度掩码和离口角度。 */
    TurnExitDiagnostics turn_exit[TURN_EXIT_COUNT];
    TurnTrace turn_trace; /* 接受人工 START 清零；停止后读取 follow.turn_trace。 */
    NavigationTrace navigation_trace;
#endif
} LineFollow;
void line_follow_init(LineFollow *follow, OdometryCalibration calibration,
                       const RouteStep *steps, size_t count,
                       RouteStopCallback callback, void *context);
void line_follow_stop(LineFollow *follow, LineStopReason reason);
/* A fresh, calibrated IMU longitudinal acceleration sample for the next update. */
void line_follow_set_braking_accel(LineFollow *follow, bool valid, float accel_cm_s2);
/* A fresh IMU yaw-rate sample (rad/s, clockwise/right positive) for the 500 Hz inner steering loop. */
void line_follow_set_imu_yaw_rate(LineFollow *follow, bool valid, float yaw_rate_rad_s);
/* Grayscale bus runtime health (Issue #13): false masks stale sensor history and bounds fault stop. */
void line_follow_set_gray_health(LineFollow *follow, bool healthy);
/* Caller has a fresh level IMU sample and an explicit START; preserves snapshot
 * until START is actually accepted. Other fault stops cannot be cleared here. */
void line_follow_acknowledge_tilt(LineFollow *follow);
void line_follow_update(LineFollow *follow, GrayObservation observation, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request);
/* IMU 首个无效航向锁定降级编码器，从当前航向继续积分；不自动切回 IMU。
 * 兼容旧夹具：imu_valid=false 等价于 HEADING_SAMPLE_FAULT_DATA（立即降级）。 */
void line_follow_update_heading(LineFollow *follow, GrayObservation observation,
                        EncoderCounts counts, uint32_t now_ms, float dt, bool start_request,
                        bool imu_valid, float imu_heading_rad);
/* 运行期 IMU 采样接口：STALE 保持上一帧航向，I2C 故障须连续
 * MPU6050_HEADING_FAULT_FRAMES 帧才降级，数据非法立即降级。 */
void line_follow_update_heading_sample(LineFollow *follow, GrayObservation observation,
                        EncoderCounts counts, uint32_t now_ms, float dt, bool start_request,
                        HeadingSample imu_sample, float imu_heading_rad);
bool line_follow_have_recent_position(const LineFollow *follow, uint32_t now_ms);
/* 根据当前运动状态（停车/直道巡航/弯前重刹/入弯前瞻/圆弧或环岛）给出推荐无刷负压风扇油门 [0, 1]。 */
float line_follow_recommended_esc_throttle(const LineFollow *follow);
#endif
