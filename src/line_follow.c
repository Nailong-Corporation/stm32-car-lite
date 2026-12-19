/* GCC 7.2 在 F103 上为巡线大状态机单独关闭全局公共子表达式消除、尾合并和高成本优化。
 * 为压缩 B468 启扇固件，本文件单独启用 tree-sra 和 caller-saves。 */
#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os","no-gcse","no-tree-tail-merge","no-expensive-optimizations", \
                      "tree-sra","no-ipa-sra","no-reorder-blocks","no-tree-dominator-opts", \
                      "no-tree-vrp","no-move-loop-invariants","caller-saves","no-tree-fre")
#endif
#include "braking_planner.h"
#include "fast_math.h"
#include "line_follow.h"
#include "control_config.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

/* 多处轮差和航向限幅共享同一实现，减少 F103 的 Flash 占用。 */
static float __attribute__((noinline)) limit_symmetric(float value, float bound)
{
    return fmaxf(-bound, fminf(bound, value));
}

static void __attribute__((noinline)) advance_startup_ramp(LineFollow *f, float dt)
{
    f->startup_elapsed_s = fminf(STARTUP_RAMP_TIME_S, f->startup_elapsed_s + dt);
}

#if ENCODER_CONTROL_ENABLED
static float wrap_angle_rad(float a)
{
    return fast_wrap_rad(a);
}
#endif

#if PRESET_ROUTE_ENABLED
/* ROUTE owns gray loss across active maneuvers (including HEXAGON INS arc) and clearances. */
static bool route_owns_gray_loss(const RoutePlanner *p)
{
    return p->state==ROUTE_BRAKING || p->state==ROUTE_RECOVERING ||
        p->state==ROUTE_EXECUTING || p->state==ROUTE_CLEARING ||
        ((p->state==ROUTE_FOLLOW || p->state==ROUTE_CANDIDATE) &&
         /* 虚线三弯从离口重建原点到下一弯由路径窗口接管失线。 */
         ((p->dash_ins_armed && p->pose_mode) ||
          route_is_ins_straight_push(p) || route_is_ins_hexagon_arc(p) ||
          (p->index < p->count && p->steps[p->index].action == INS_EXIT)));
}

/* A front sensor may capture a perpendicular exit while the axle still yaws.
 * Only the adjacent non-target passage may borrow this bounded exit reference;
 * normal narrow-line steering continues to use position PID. */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static float passage_heading(const LineFollow *f, float fallback)
{
    return f->exit_heading_pending &&
        fabsf(wrap_angle_rad(f->exit_heading_rad-f->odometry.heading_rad))<=JUNCTION_SETTLE_BAND_RAD ?
        f->exit_heading_rad : fallback;
}
#endif

static bool locked(LineStopReason reason)
{
    return reason == LINE_STOP_FAULT || reason == LINE_STOP_ENCODER ||
           reason == LINE_STOP_IMU || reason == LINE_STOP_TILT;
}

void line_follow_set_braking_accel(LineFollow *f, bool valid, float accel_cm_s2)
{
    f->braking_imu_sample_valid=valid && isfinite(accel_cm_s2);
    f->braking_imu_sample_cm_s2=f->braking_imu_sample_valid?accel_cm_s2:0;
}

void line_follow_set_imu_yaw_rate(LineFollow *f, bool valid, float yaw_rate_rad_s)
{
    if (!f) return;
    f->imu_yaw_rate_sample_valid = valid && isfinite(yaw_rate_rad_s);
    f->imu_yaw_rate_sample_rad_s = f->imu_yaw_rate_sample_valid ? yaw_rate_rad_s : 0.0f;
}

void line_follow_set_gray_health(LineFollow *f, bool healthy)
{
    if (!f) return;
    f->gray_bus_healthy = healthy;
}

void line_follow_acknowledge_tilt(LineFollow *f)
{
    if (f->state == LINE_STOPPED && f->stop_reason == LINE_STOP_TILT)
        f->stop_reason = LINE_STOP_NONE;
}

static void heading_history_reset(LineFollow *f)
{
    memset(f->heading_history, 0, sizeof(f->heading_history));
    f->heading_history_next = 0U;
    f->heading_history_count = 0U;
    f->heading_history_last_ms = 0U;
}

static void __attribute__((noinline)) reset_steering_history(LineFollow *f)
{
    heading_history_reset(f);
    pid_reset(&f->pid);
    pid_reset(&f->pivot_pid);
}

#if ENCODER_CONTROL_ENABLED
static void heading_history_push(LineFollow *f, uint32_t now_ms, float heading_rad)
{
    if (!isfinite(heading_rad)) return;
    if (f->heading_history_count > 0U &&
        (uint32_t)(now_ms - f->heading_history_last_ms) < 2U)
        return;
    f->heading_history[f->heading_history_next] = (HeadingHistorySample){now_ms, heading_rad};
    f->heading_history_next = (uint8_t)((f->heading_history_next + 1U) % HEADING_HISTORY_CAPACITY);
    if (f->heading_history_count < HEADING_HISTORY_CAPACITY) ++f->heading_history_count;
    f->heading_history_last_ms = now_ms;
}

static float heading_history_lookup(const LineFollow *f, uint32_t now_ms, float fallback)
{
    if (f->heading_history_count == 0U) return fallback;
    uint8_t oldest_idx = f->heading_history_count < HEADING_HISTORY_CAPACITY
        ? 0U : f->heading_history_next;
    for (uint8_t age = 0U; age < f->heading_history_count; ++age) {
        uint8_t idx = (uint8_t)((f->heading_history_next + HEADING_HISTORY_CAPACITY - 1U - age) %
                                HEADING_HISTORY_CAPACITY);
        HeadingHistorySample s = f->heading_history[idx];
        if ((uint32_t)(now_ms - s.ms) >= HEADING_HOLD_LOOKBACK_MS) return s.heading_rad;
    }
    return f->heading_history[oldest_idx].heading_rad;
}

static float __attribute__((noinline)) fastest_wheel(const LineFollow *f)
{
    return fmaxf(0.0f, fmaxf(f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s));
}

static bool compute_tracking_steering(LineFollow *f, float position, float base_speed,
                                      float half_limit, float dt, float *correction_out)
{
    (void)base_speed;
    float meas_fast = fastest_wheel(f);
    float quad_scale = OUTER_CURVE_SPEED_REF_CM_S > 1.0f
        ? meas_fast / OUTER_CURVE_SPEED_REF_CM_S : 1.0f;
    if (quad_scale < 1.0f) quad_scale = 1.0f;
    if (quad_scale > OUTER_CURVE_SPEED_MAX_SCALE) quad_scale = OUTER_CURVE_SPEED_MAX_SCALE;
    float omega_ref = 0.0f;
    if (!steer_outer_pd_update(&f->pid, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, OUTER_KD_RAD_S,
                               OUTER_DERIVATIVE_TAU_S, position, quad_scale, dt,
                               OUTER_MAX_YAW_RATE_RAD_S, &omega_ref))
        return false;
    float fwd = 0.5f * (f->odometry.left_speed_cm_s + f->odometry.right_speed_cm_s);
#if !PRESET_ROUTE_ENABLED
    /* 前瞻纯追踪曲率前馈：纯巡线 |position|>1 平滑介入，
     * 给入弯提供与车速成正比的角速度指令，同时保持直道区零扰动。 */
    if (fabsf(position) > 1.0f && fwd > 20.0f) {
        float blend = fminf(1.0f, fabsf(position) - 1.0f);
        float kappa = steer_line_preview_curvature(position);
        float sign = position >= 0.0f ? 1.0f : -1.0f;
        omega_ref = fmaxf(-OUTER_MAX_YAW_RATE_RAD_S,
                          fminf(OUTER_MAX_YAW_RATE_RAD_S,
                                omega_ref + 0.85f * blend * sign * fwd * kappa));
    }
#endif
    f->outer_omega_ref_rad_s = omega_ref;
    return steer_inner_update(&f->inner_yaw, omega_ref, f->yaw_rate_rad_s, fwd,
                              f->heading_source == HEADING_IMU, dt, half_limit,
                              correction_out);
}

#if PRESET_ROUTE_ENABLED
static float lateral_cross_err_cm(const RoutePlanner *r, float ref_h, float ax, float ay)
{
    float out_w = ref_h + r->start_heading_rad;
    float oy = 0.0f, ox = 1.0f;
    fast_sincosf(out_w, &oy, &ox);
    return (r->pose_axle_x_cm - ax) * (-oy) + (r->pose_axle_y_cm - ay) * ox;
}

/* 直线段共用航向反馈与角速度阻尼，避免重复展开软浮点运算。 */
static float __attribute__((noinline)) axis_steering(const LineFollow *f, float heading, float kp)
{
    return kp * (heading - f->odometry.heading_rad) - 3.0f * f->yaw_rate_rad_s;
}

/* 两类圆弧收尾都要在尚未到角、偏航过慢时保留同向轮差。 */
static float __attribute__((noinline)) arc_min_steering(float diff, float dir, float axle, float yaw)
{
    if (dir * yaw < 0.8f) {
        float minimum = fminf(CORNER_ARC_SETTLE_MIN_DIFF_CM_S, 0.4f * axle);
        if (dir * diff < minimum) return dir * minimum;
    }
    return diff;
}

static float __attribute__((noinline)) triangle_exit_steering(const LineFollow *f, const GrayObservation *obs)
{
    float ins_h = f->route.line_exit_heading_rad;
    float offset = 0.0f;
    if (route_narrow(obs) && obs->white_count <= 4)
        offset = (GRAY_SENSOR_HALF_SPAN_CM / 7.0f) * obs->position +
                 GRAY_FORWARD_OFFSET_CM * (f->odometry.heading_rad - ins_h);
    else if (f->route.triangle_exit_valid && f->route.pose_valid)
        offset = -lateral_cross_err_cm(&f->route, ins_h,
            f->route.triangle_exit_x_cm, f->route.triangle_exit_y_cm);
    /* 前置探头的位置换算到轮轴。捕线窗末段回到出口切向。 */
    if (f->route.triangle_exit_valid && f->odometry.distance_cm - f->route.origin_cm < 22.0f && fabsf(offset) > 3.0f)
        ins_h += 0.075f * limit_symmetric(offset, INS_EXIT_HALF_TRACK_CM);
    return axis_steering(f, ins_h, 140.0f);
}
#endif

static bool compute_heading_hold_steering(LineFollow *f, float target_heading,
                                          float cross_err_cm, float base_speed,
                                          float dt, float *correction_out)
{
    float heading_err = wrap_angle_rad(target_heading - f->odometry.heading_rad);
    float omega_ref = HEADING_HOLD_KP_RAD_S_PER_RAD * heading_err;
    if (cross_err_cm != 0.0f) {
        omega_ref -= (JUNCTION_CROSS_KP / fmaxf(STEER_YAW_FF_CM_S_PER_RAD_S, 1.0f)) * cross_err_cm;
    }
    omega_ref = limit_symmetric(omega_ref, HEADING_HOLD_MAX_YAW_RATE_RAD_S);
    f->outer_omega_ref_rad_s = omega_ref;
    float fwd = 0.5f * (f->odometry.left_speed_cm_s + f->odometry.right_speed_cm_s);
    return steer_inner_update(&f->inner_yaw, omega_ref, f->yaw_rate_rad_s, fwd,
                              f->heading_source == HEADING_IMU, dt,
                              0.5f * fmaxf(base_speed, 1.0f), correction_out);
}
#endif

/* 只记录请求结果，不排队、不放宽故障与灰度总线健康门禁；
 * 比赛要求方框内发车，允许发车时未压在线上（进入 start_line_seeking 直行捕线）。 */
static bool start_allowed(LineFollow *f)
{
    if (locked(f->stop_reason)) {
        f->start_result = LINE_START_REJECTED_FAULT;
        return false;
    }
    if (!f->gray_bus_healthy) {
        f->start_result = LINE_START_REJECTED_LINE;
        return false;
    }
    return true;
}

/**
 * @brief 初始化巡线状态及当前编译模式的控制器，上电保持 IDLE。
 * 编码器模式绑定标定和双环；仅开启预设路径时绑定路径表和停止回调。
 */
void line_follow_init(LineFollow *f, OdometryCalibration calibration,
                       const RouteStep *steps, size_t count,
                       RouteStopCallback callback, void *context)
{
    memset(f, 0, sizeof(*f));
    f->state = LINE_IDLE;
    f->gray_bus_healthy = true;
#if MPU6050_ENABLED
    f->heading_source = HEADING_IMU;
#else
    f->heading_source = HEADING_ENCODER;
#endif
#if PRESET_ROUTE_ENABLED
    route_init(&f->route, steps, count, callback, context);
#else
    (void)steps;
    (void)count;
    (void)callback;
    (void)context;
    f->route.state = ROUTE_DISABLED;
#endif
#if ENCODER_CONTROL_ENABLED
    odometry_init(&f->odometry, calibration);
    speed_control_init(&f->speed);
    steer_inner_init(&f->inner_yaw);
    steer_pivot_pid_init(&f->pivot_pid);
    pid_init(&f->pid, (PidConfig){OUTER_KP1_RAD_S, 0.0f, OUTER_KD_RAD_S,
                                  0.0f, OUTER_DERIVATIVE_TAU_S});
#else
    (void)calibration;
    steer_pivot_pid_init(&f->pivot_pid);
    pid_init(&f->pid, (PidConfig){OPEN_LOOP_POSITION_KP1, 0.0f,
                                  OPEN_LOOP_POSITION_KD, 0.0f, PID_DERIVATIVE_TAU_S});
#endif
}

#if !AUTO_STOP_ENABLED
/* 路径报错时 state 已是 FAILED，须按报错前的阶段判断是否正在执行惯导动作。 */
static bool ins_in_control(const LineFollow *f)
{
#if PRESET_ROUTE_ENABLED && ENCODER_CONTROL_ENABLED
    const RoutePlanner *p = &f->route;
    RouteState phase = p->state == ROUTE_FAILED ? f->route_state_before_update : p->state;
    return !f->start_line_seeking && (f->post_turn_aligning || route_ins_active(p, phase));
#else
    (void)f;
    return false;
#endif
}
#endif

/**
 * @brief 清空控制输出与 PID 历史，进入 STOPPED，并保留已锁定的故障原因。
 * 本函数仅更新软件状态，实际电机停车由调用者下发；非路径完成会取消待分派回调。
 */
void line_follow_stop(LineFollow *f, LineStopReason reason)
{
#if !AUTO_STOP_ENABLED
    if (reason != LINE_STOP_REQUEST &&
        !(f->route.sprint_loss_confirmed &&
          (reason == LINE_STOP_LOST || reason == LINE_STOP_ROUTE_COMPLETE)) &&
        !(reason == LINE_STOP_ENCODER && f->speed.fault == SPEED_FAULT_STALL)) {
        if (f->state == LINE_IDLE || f->state == LINE_STOPPED) return;
        if (ins_in_control(f)) {
            /* 瞬时无效采样只撤本帧输出。不可恢复的路径故障走正常锁停。 */
            if (f->route.state != ROUTE_FAILED && (reason == LINE_STOP_FAULT || reason == LINE_STOP_ENCODER)) {
                f->command = (MotorCommand){0};
                f->valid_count = 0;
                return;
            }
        } else {
            if (f->bypassed_stop_reason == LINE_STOP_NONE) {
                f->bypassed_stop_reason = reason;
                f->hold_heading_rad = f->odometry.heading_rad;
                f->route.stop_pending = false;
                f->start_line_seeking = false;
                f->state = LINE_GAP_HOLD;
            }
            /* 无效周期撤输出，下一次有效采样恢复速度环和堵转检测。 */
            f->command = (MotorCommand){0};
            return;
        }
    }
#endif
    f->bypassed_stop_reason = LINE_STOP_NONE;
#if BLACKBOX_LOG_ENABLED
    if (!f->stop_snapshot.valid) {
        f->stop_snapshot = (LineStopSnapshot){
            .braking_accel_cm_s2=f->braking_accel_cm_s2,
            .braking_required_cm_s2=f->braking_required_cm_s2,
            .braking_reverse_ms=f->braking_reverse_ms,
            .braking_imu_used=f->braking_imu_used,
            .braking_reverse_active=f->braking_reverse_active,
            .turn_exit_branch = 0,
            .exit_line_mask = 0,
            .handoff_early = 0,
            .segment_start_progress_cm = 0,
            .valid = true, .reason = reason, .state_before_stop = f->state,
            .route_state = f->route.state, .route_state_before_update = f->route_state_before_update,
            .route_failure = f->route.failure, .speed_fault = f->speed.fault,
            .speed_fault_wheel = f->speed.fault_wheel, .observation = f->observation,
            .counts = f->sample_counts,
            .sample_ms = f->sample_ms,
            .reliable_age_ms = (uint32_t)(f->sample_ms - f->last_reliable_ms),
            .route_phase_age_ms = (uint32_t)(f->sample_ms - f->route.phase_ms),
            .route_index = (uint32_t)f->route.index, .dt_s = f->sample_dt_s,
            .junctions_seen=f->route.junctions_seen,
            .final_segment_active=f->route.final_segment_active,
            .final_segment_progress_cm=f->odometry.distance_cm-f->route.final_segment_origin_cm,
            .base = f->base, .left_target_cm_s = f->left_target_cm_s,
            .right_target_cm_s = f->right_target_cm_s,
            .left_speed_cm_s = f->odometry.left_speed_cm_s,
            .right_speed_cm_s = f->odometry.right_speed_cm_s,
            .distance_cm = f->odometry.distance_cm,
            .route_progress_cm = f->odometry.distance_cm - f->route.origin_cm,
            .clear_progress_cm = f->odometry.distance_cm - f->route.clear_cm,
            .turn_rad = f->odometry.heading_rad - f->route.entry_heading,
            .actual_turn_rad = f->odometry.heading_rad - f->route.action_start_heading,
            .exit_candidate_pending = f->route.exit_candidate_pending,
            .exit_candidate_age_ms = f->route.exit_candidate_pending ?
                (uint32_t)(f->sample_ms - f->route.exit_candidate_ms) : 0U,
            .exit_candidate_progress_cm = f->route.exit_candidate_pending ?
                f->odometry.distance_cm - f->route.exit_candidate_cm : 0.0f,
            .exit_confirm_samples = f->route.exit_count,
            .heading_source = f->heading_source,
            .heading_fallback_reason = f->heading_fallback_reason,
            .heading_fallback_ms = f->heading_fallback_ms
        };
    }
#endif
    f->state = LINE_STOPPED;
    if (!locked(f->stop_reason)) f->stop_reason = reason;
    f->command = (MotorCommand){0};
    f->left_target_cm_s = f->right_target_cm_s = f->base = f->correction = 0.0f;
    f->yaw_rate_rad_s = f->outer_omega_ref_rad_s = 0.0f;
    f->imu_yaw_rate_sample_valid = false;
    f->exit_accelerating = false;
    f->post_turn_aligning = false;
    f->post_turn_align_samples = 0;
    f->post_turn_heading_rad = 0.0f;
    f->stop_sprint_esc_off = false;
    f->held_pwm_correction = 0.0f;
    f->have_reliable = f->abnormal = false;
    f->start_line_seeking = false;
    f->start_seek_distance_cm = 0.0f;
    f->valid_count = 0;
    f->single_line_count = 0;
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
    f->split_count = 0;
#endif
    f->gray_fault_streak = 0U;
    f->pure_corner_dir = 0;
    f->pure_corner_searching = false;
    f->pure_corner_start_speed_cm_s = 0.0f;
    reset_steering_history(f);
#if ENCODER_CONTROL_ENABLED
    steer_inner_reset(&f->inner_yaw);
    speed_control_reset(&f->speed);
#endif
    if (reason != LINE_STOP_ROUTE_COMPLETE) f->route.stop_pending = false;
}

/**
 * @brief 判断最近稳定白线位置是否仍处于有效时间窗口内。
 * now_ms 使用毫秒时基；返回值供传感器连续性选择参考，不会刷新可靠观测时间。
 */
bool line_follow_have_recent_position(const LineFollow *f, uint32_t now_ms)
{
    return f->have_reliable && (uint32_t)(now_ms - f->last_reliable_ms) < INTERFERENCE_TIMEOUT_MS;
}

/* 三处速度包络共用启动斜坡，避免重复展开软浮点除法。 */
static float __attribute__((noinline)) startup_fraction(const LineFollow *f, float dt)
{
    return fminf(1.0f, (f->startup_elapsed_s + dt) / STARTUP_RAMP_TIME_S);
}

/* 根据实际 dt 规划下一周期基础值；启动包络不阻塞采样，降速及停止不等待。 */
#if PRESET_ROUTE_ENABLED || !ENCODER_CONTROL_ENABLED
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static float next_base(const LineFollow *f, float base, float rise, float dt)
{
    float fraction = startup_fraction(f, dt);
    return fminf(base * fraction, f->base + rise * dt);
}
#endif

#if ENCODER_CONTROL_ENABLED
/* 完成低速离口后按对准状态决定提速斜率：未居中或航向有偏差时缓慢提速，
 * 同时满足居中且航向对齐后切回快速提速；START 保留原包络。 */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static float target_rise(const LineFollow *f)
{
#if PRESET_ROUTE_ENABLED && TURN_EXIT_ACCEL_ENABLED
    if (f->post_turn_aligning &&
        (f->route.state != ROUTE_CLEARING || f->route.passing_junction))
        return POST_TURN_SLOW_ACCEL_CM_S2;
    if (f->route.state == ROUTE_EXECUTING && f->route.steps[f->route.index].action == STRAIGHT &&
        f->route.steps[f->route.index].turn_approach_cm >= 20.0f)
        return GAP_CROSS_RISE_CM_S2;
    if (f->exit_accelerating && f->route.state != ROUTE_CLEARING)
        return TURN_EXIT_ACCEL_CM_S2;
#else
    (void)f;
#endif
    return TARGET_RISE_CM_S2;
}

#if PRESET_ROUTE_ENABLED
/**
 * @brief 在编码器模式混合左右目标速度，base/correction 单位均为 cm/s。
 * 按实际 dt 限制基础速度上升，并限制差值以保证两轮目标非负且不超上限。
 */
static void targets(LineFollow *f, float base, float correction, float dt)
{
    f->base = next_base(f, base, target_rise(f), dt);
    if (f->base >= base) f->exit_accelerating = false;
    advance_startup_ramp(f, dt);
    if (!isfinite(correction)) correction = 0.0f;
    /* 逐轮 [0,MAX] 限幅：基准等于天花板时不再把差速钳成零，转向方向永远保留。 */
    f->left_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base + correction));
    f->right_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base - correction));
    f->correction = 0.5f * (f->left_target_cm_s - f->right_target_cm_s);
}
#endif

static void update_wheel_mix(LineFollow *f)
{
    f->base = 0.5f * (f->left_target_cm_s + f->right_target_cm_s);
    f->correction = 0.5f * (f->left_target_cm_s - f->right_target_cm_s);
}

static float __attribute__((noinline)) outer_target(const LineFollow *f)
{
    return fmaxf(f->left_target_cm_s, f->right_target_cm_s);
}

/* 正常巡线与非圆弧转弯保持外轮基准，内轮减速，满速仍有PID修正余量。 */
static float next_outer(const LineFollow *f, float outer, float dt)
{
    float previous=outer_target(f);
    float fraction=startup_fraction(f, dt);
    return fminf(WHEEL_TARGET_MAX_CM_S,fminf(outer*fraction,previous+target_rise(f)*dt));
}
static void outer_targets(LineFollow *f, float outer, float correction, float dt)
{
    float requested_outer = outer;
    outer=next_outer(f,outer,dt);
    if(f->state==LINE_TRACKING || f->state==LINE_GAP_HOLD) {
        float measured=fastest_wheel(f);
        outer=fminf(outer,measured+TRACKING_SPEED_LEAD_CM_S);
    }
    if (outer >= requested_outer) f->exit_accelerating = false;
    float limit = 0.5f*outer;
#if PRESET_ROUTE_ENABLED
    /* 九宫格离口扫到边线时，按最终外轮目标限制半差，避免把内轮压停。 */
    if (f->state == LINE_TRACKING && f->route.arc_just_exited &&
        f->route.state == ROUTE_CLEARING &&
        (f->route.steps[f->route.index].arc_radius_cm == CORNER_ARC_GRID_RADIUS_CM ||
         route_is_grid_entry(&f->route)))
        limit = ARC_CLEAR_HALF_LIMIT_RATIO*outer;
#endif
    correction=limit_symmetric(correction, limit);
    float mean=outer-fabsf(correction);
    f->left_target_cm_s=mean+correction;
    f->right_target_cm_s=mean-correction;
    /* Tracking must preserve the grey PID/yaw half-difference: common wheel
     * lag must not become a large steering demand that swaps at zero error.
     * Retain the existing manoeuvre compensation only while route/hold owns
     * steering; its turn/exit behaviour is calibrated independently. */
    if(f->state!=LINE_TRACKING &&
       fabsf(correction)>=STEERING_FEEDBACK_MIN_HALF_CM_S && outer>0) {
        float measured=correction>0?f->odometry.left_speed_cm_s:f->odometry.right_speed_cm_s;
        float inner=correction>0?f->right_target_cm_s:f->left_target_cm_s;
        if(measured>=STEERING_FEEDBACK_MIN_CM_S && measured<outer) {
            inner=fminf(inner,measured*inner/outer);
            if(correction>0) f->right_target_cm_s=inner;
            else f->left_target_cm_s=inner;
        }
    }
    update_wheel_mix(f);
    advance_startup_ramp(f, dt);
}

static void cap_wheel_targets(LineFollow *f, float cap)
{
    float peak = outer_target(f);
    if (peak > cap) {
        float scale = cap / peak;
        f->left_target_cm_s *= scale;
        f->right_target_cm_s *= scale;
        update_wheel_mix(f);
    }
}

#if PRESET_ROUTE_ENABLED
/* 圆弧与枢轴共用轮差混合，超出轮速上限时按相同比例缩放。 */
static void axle_targets(LineFollow *f, float axle, float diff, float dt)
{
    float left = axle + diff, right = axle - diff;
    float peak = fmaxf(left, right);
    if (peak > WHEEL_TARGET_MAX_CM_S) {
        float scale = WHEEL_TARGET_MAX_CM_S / peak;
        left *= scale;
        right *= scale;
    }
    f->left_target_cm_s = fmaxf(0.0f, left);
    f->right_target_cm_s = fmaxf(0.0f, right);
    update_wheel_mix(f);
    advance_startup_ramp(f, dt);
}

/* 紧凑枢轴对称差速混合：围绕常值轴速 base = 0.5*outer 对称分配左右轮速。
 * 满差速 (|corr|==base) 时外轮=outer、内轮=0（定轴紧凑枢轴）；收尾制动 (|corr|<base 或反向)
 * 时直接压低外轮并柔和拉起内轮，轴速恒为 0.5*outer 不翻倍前冲，且允许反向半差主动刹停偏航惯性。 */
static void pivot_targets(LineFollow *f, float outer, float correction, float dt)
{
    float requested_base = 0.5f * outer;
    float prev_base = fmaxf(f->base, 0.5f * (f->left_target_cm_s + f->right_target_cm_s));
    float fraction = startup_fraction(f, dt);
    float b = (f->route.state == ROUTE_EXECUTING)
        ? fminf(0.5f * WHEEL_TARGET_MAX_CM_S,
                fminf(requested_base * fraction, fabsf(correction)))
        : fminf(0.5f * WHEEL_TARGET_MAX_CM_S,
                fminf(requested_base * fraction, prev_base + target_rise(f) * dt));
    if (b >= requested_base) f->exit_accelerating = false;
    if (!isfinite(correction)) correction = 0.0f;
    correction = limit_symmetric(correction, b);
    /* b <= MAX/2 且 |correction| <= b，两轮已在 [0, MAX] 内。 */
    axle_targets(f, b, correction, dt);
}
#endif

#if PRESET_ROUTE_ENABLED
/* STRAIGHT 按表速通过；满轮速时只钳外轮，仍允许内轮降速纠偏，避免航向半差被钳成零。 */
static void straight_targets(LineFollow *f, float base, float correction, float dt)
{
    targets(f, base, correction, dt);
    f->base = 0.5f * (f->left_target_cm_s + f->right_target_cm_s);
}
#endif
#else
/**
 * @brief 在普通 PWM 模式限制基础指令上升速率并混合左右轮输出。
 * base/correction 为 PWM 指令值；保存限幅后的实际半差，供干扰保持使用。
 */
static void pwm_output(LineFollow *f, float base, float correction, float dt)
{
    f->base = next_base(f, base, OPEN_LOOP_PWM_RISE_PER_S, dt);
    advance_startup_ramp(f, dt);
    /* 满速基准保留转向余量：外轮维持基准，内轮降低两倍半差。
     * 交给 motor_mix 的均值随半差降低，避免基准 255 时差速被钳为零。 */
    bool keep_base = f->state == LINE_TRACKING ||
        (f->state == LINE_GAP_HOLD && f->observation.kind != GRAY_NONE);
    float limit = keep_base ?
        fminf(0.5f * f->base, OPEN_LOOP_CORRECTION_MAX_PWM) :
        fminf(f->base, MOTOR_PWM_LIMIT - f->base);
    correction = limit_symmetric(correction, limit);
    if (keep_base)
        f->command = motor_mix(f->base - fabsf(correction), correction);
    else
        f->command = motor_mix(f->base, correction);
    f->correction = 0.5f * (f->command.left - f->command.right);
}

/**
 * @brief 执行无编码器的巡线状态机，由白线位置 PID 直接生成左右 PWM。
 * 启动和重获需连续单一区域目标线（最多 7 路）；干扰时冻结 PID、衰减历史差值，超时停止。
 * dt 单位为秒，now_ms 单位为毫秒；不计算轮速、厘米里程或真实航向。
 */
static void open_loop_update(LineFollow *f, GrayObservation obs, uint32_t now_ms,
                              float dt, bool start_request)
{
    bool narrow = route_narrow(&obs);
    if (!narrow) f->valid_count = 0;
    else if (f->valid_count < LINE_CONFIRM_SAMPLES) ++f->valid_count;
    if (route_narrow(&obs)) {
        if (f->single_line_count < LINE_CONFIRM_SAMPLES) ++f->single_line_count;
    } else f->single_line_count = 0;
    bool stable = f->valid_count >= LINE_CONFIRM_SAMPLES && f->gray_bus_healthy;
    bool start_stable = f->single_line_count >= LINE_CONFIRM_SAMPLES && f->gray_bus_healthy;
    if (f->state == LINE_IDLE || f->state == LINE_STOPPED) {
        if (!start_request || !start_allowed(f)) return;
        f->start_result = LINE_START_ACCEPTED;
        f->start_line_seeking = !start_stable;
        f->start_seek_ms = now_ms;
        f->start_seek_distance_cm = 0.0f;
        f->stop_sprint_esc_off = false;
        f->state = f->start_line_seeking ? LINE_GAP_HOLD : LINE_TRACKING;
        f->stop_reason = LINE_STOP_NONE;
#if BLACKBOX_LOG_ENABLED
        f->stop_snapshot = (LineStopSnapshot){0};
#endif
        f->have_reliable = start_stable;
        f->last_reliable_ms = now_ms;
        f->abnormal = false;
        f->base = 0.0f;
        f->startup_elapsed_s = 0.0f;
        f->braking_slew = (BrakingSlew){0};
        f->braking_active=false;
        pid_reset(&f->pid);
    }
#if !AUTO_STOP_ENABLED
    if (f->bypassed_stop_reason != LINE_STOP_NONE) {
        f->state = narrow ? LINE_TRACKING : LINE_GAP_HOLD;
        pwm_output(f, OPEN_LOOP_HOLD_PWM, narrow ? 2.0f * obs.position : 0.0f, dt);
        return;
    }
#endif
    if (f->start_line_seeking) {
        if (narrow && stable) {
            f->start_line_seeking = false;
            f->have_reliable = true;
            f->last_reliable_ms = now_ms;
            f->reliable_position = obs.position;
            f->abnormal = false;
            pid_reset(&f->pid);
        } else {
            if (LINE_LOSS_STOP_ACTIVE &&
                (uint32_t)(now_ms - f->start_seek_ms) >= START_LINE_SEEK_TIMEOUT_MS) {
                line_follow_stop(f, LINE_STOP_LOST);
                return;
            }
            /* 方框内直行捕线：无线与方框边缘全白均不作为歧义处理，直行直到捕线。 */
            f->state = LINE_GAP_HOLD;
            f->abnormal = false;
            pwm_output(f, OPEN_LOOP_BASE_PWM, 0.0f, dt);
            return;
        }
    }
    if (LINE_LOSS_STOP_ACTIVE && f->abnormal &&
        (uint32_t)(now_ms - f->last_reliable_ms) >= INTERFERENCE_TIMEOUT_MS) {
        line_follow_stop(f, LINE_STOP_LOST);
        return;
    }
    if (narrow && (!f->abnormal || stable)) {
        if (f->abnormal) pid_reset(&f->pid);
        f->abnormal = false;
        f->state = LINE_TRACKING;
        if (stable) {
            f->have_reliable = true;
            f->reliable_position = obs.position;
            f->last_reliable_ms = now_ms;
        }
        float base = OPEN_LOOP_BASE_PWM;
        float next = next_base(f, base, OPEN_LOOP_PWM_RISE_PER_S, dt);
        float correction;
        if (!steer_outer_pd_update(&f->pid, OPEN_LOOP_POSITION_KP1, OPEN_LOOP_POSITION_KP2,
                                   OPEN_LOOP_POSITION_KD, PID_DERIVATIVE_TAU_S, obs.position,
                                   1.0f, dt, fminf(0.5f * next, OPEN_LOOP_CORRECTION_MAX_PWM),
                                   &correction)) {
            line_follow_stop(f, LINE_STOP_FAULT);
            return;
        }
        pwm_output(f, base, correction, dt);
    } else {
        if (!f->abnormal) {
            f->abnormal = true;
            f->held_pwm_correction = f->correction;
        }
        f->state = LINE_GAP_HOLD;
        float decay = fmaxf(0.0f, 1.0f -
            (float)(uint32_t)(now_ms - f->last_reliable_ms) / (float)INTERFERENCE_TIMEOUT_MS);
        /* No encoder: bounded historical PWM difference only, not heading feedback. */
        /* 歧义与恢复确认期沿用正常基准；完全无线仍按原上限降速。 */
        float base = obs.kind == GRAY_NONE ? fminf(OPEN_LOOP_HOLD_PWM, f->base) :
                                             OPEN_LOOP_BASE_PWM;
        pwm_output(f, base, f->held_pwm_correction * decay, dt);
    }
}
#endif

#if PRESET_ROUTE_ENABLED && ENCODER_CONTROL_ENABLED && GRAY_CHANNEL_COUNT == 16U
/* 仅在路径已处理原始观测后，用中心窄带估计横偏。不能为节点、发车或离口补证据。 */
static bool split_lane_tracking(LineFollow *f, const GrayObservation *o, int bias, float *position)
{
    uint16_t m = o->line_mask;
    uint16_t gap = (uint16_t)((m << 1U) & (m >> 1U) & ~m);
    if (!f->route.pose_mode || f->route.state != ROUTE_FOLLOW || bias ||
        f->route.bar_hold_state != ROUTE_BAR_HOLD_NONE ||
        (f->state != LINE_TRACKING && f->state != LINE_GAP_HOLD) ||
        !f->gray_bus_healthy || !line_follow_have_recent_position(f, f->sample_ms) ||
        o->region_count != 2U || !(m & GRAY_CENTER_MASK) || !gap) {
        f->split_count = 0;
        return false;
    }
    if (gap != f->split_gap) {
        f->split_count = 0;
        f->split_gap = gap;
    }
    /* 2/3 只短暂沿用同一缺口的已确认位置，两个孤点不能独立建立或维持巡线。 */
    if (o->white_count == 2U && f->split_count == LINE_CONFIRM_SAMPLES &&
        f->split_weak < LINE_CONFIRM_SAMPLES - 1U) {
        ++f->split_weak;
        *position = f->reliable_position;
        return true;
    }
    if (o->white_count != 3U) {
        f->split_count = 0;
        return false;
    }
    float center = gray_classify((uint16_t)(m | gap), false, 0).position;
    if (fabsf(center - f->reliable_position) > JUNCTION_SMOOTH_POSITION_STEP) {
        f->split_count = 0;
        return false;
    }
    f->split_weak = 0;
    if (f->split_count < LINE_CONFIRM_SAMPLES) ++f->split_count;
    *position = center;
    return f->split_count == LINE_CONFIRM_SAMPLES;
}
#endif

/**
 * @brief 执行一个实际 dt 控制周期，更新巡线状态及最终 PWM 命令。
 * 编码器模式用 counts 更新里程和速度内环，仅开启路径时推进路口；PWM 模式忽略 counts。
 * 非法观测或时序进入故障停车；启动请求为一次性，超时判断先于恢复确认。
 */
static void line_follow_update_heading_impl(LineFollow *f, GrayObservation obs, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request,
                        HeadingSample imu_sample, float imu_heading_rad)
{
#if !MPU6050_ENABLED
    (void)imu_sample;
    (void)imu_heading_rad;
#endif
    f->sample_ms = now_ms;
    f->sample_dt_s = dt;
    f->observation = obs;
    f->sample_counts = counts;
    f->route_state_before_update = f->route.state;
    if (start_request) f->start_result = LINE_START_ALREADY_RUNNING;
    if (!isfinite(dt) || dt <= 0.0f || dt > (float)CONTROL_MAX_INTERVAL_MS / 1000.0f ||
        (obs.kind != GRAY_VALID && obs.kind != GRAY_NONE && obs.kind != GRAY_AMBIGUOUS) ||
        (obs.kind == GRAY_VALID && (!isfinite(obs.position) || fabsf(obs.position) > 7.0f))) {
        line_follow_stop(f, LINE_STOP_FAULT);
        if (start_request) f->start_result = LINE_START_REJECTED_FAULT;
        return;
    }
    bool gray_bus_fault_expired = false;
    if (!f->gray_bus_healthy) {
        if (f->gray_fault_count < UINT32_MAX) ++f->gray_fault_count;
        if (f->gray_fault_streak < UINT8_MAX) ++f->gray_fault_streak;
        if (f->gray_fault_streak == GRAY_BUS_FAULT_CONFIRM_FRAMES) {
            f->gray_fault_since_ms = now_ms;
            f->gray_fault_origin_cm = f->odometry.distance_cm;
        }
        /* 总线异常期间严禁使用上一帧残留掩码参与巡线、路口计数或出口确认。 */
        obs = (GrayObservation){.kind = GRAY_NONE, .raw_mask = obs.raw_mask};
        f->observation = obs;
        if (f->gray_fault_streak >= GRAY_BUS_FAULT_CONFIRM_FRAMES &&
            ((uint32_t)(now_ms - f->gray_fault_since_ms) >= GRAY_BUS_FAULT_TIMEOUT_MS ||
             (ENCODER_CONTROL_ENABLED &&
              fabsf(f->odometry.distance_cm - f->gray_fault_origin_cm) >=
                  INTERFERENCE_MAX_DISTANCE_CM))) {
            gray_bus_fault_expired = true;
        }
    } else {
        f->gray_fault_streak = 0U;
    }
    if (AUTO_STOP_ENABLED && gray_bus_fault_expired && f->state != LINE_IDLE && f->state != LINE_STOPPED) {
        line_follow_stop(f, LINE_STOP_FAULT);
        return;
    }
#if !ENCODER_CONTROL_ENABLED
    (void)counts;
    open_loop_update(f, obs, now_ms, dt, start_request);
#else
    if (!f->odometry.ready) {
        if (start_request) {
            line_follow_stop(f, LINE_STOP_CALIBRATION);
            f->start_result = LINE_START_REJECTED_CALIBRATION;
        }
        return;
    }
#if MPU6050_ENABLED
    /* issue #9：区分“本轮没有新样本”和“数据不可信”。
     * - STALE：1 kHz 传感器 / 200 Hz 控制下的正常相位竞争，保持上一帧航向；
     * - I2C 故障：先保持上一帧航向，连续 MPU6050_HEADING_FAULT_FRAMES 帧才降级；
     * - 数据非法（NaN/越界角速度/俯仰保护）：立即降级，与既有授权规则一致。 */
    HeadingSample sample = imu_sample;
    if (sample == HEADING_SAMPLE_OK && !isfinite(imu_heading_rad))
        sample = HEADING_SAMPLE_FAULT_DATA;
    float imu_heading_used = imu_heading_rad;
    if (f->heading_source == HEADING_IMU) {
        f->imu_sample_state = (uint8_t)sample;
        if (sample == HEADING_SAMPLE_OK) {
            f->imu_heading_last_rad = imu_heading_rad;
            f->imu_heading_last_valid = true;
            f->imu_fault_streak = 0;
        } else if (sample == HEADING_SAMPLE_STALE) {
            /* 无新样本不是失效，但也不是“IMU 已恢复”的证据：不清零失败链，
             * 避免故障与无新样本交替时永远达不到连续确认帧数。 */
            if (f->imu_heading_last_valid) imu_heading_used = f->imu_heading_last_rad;
        } else {
            if (f->imu_fault_streak < UINT8_MAX) ++f->imu_fault_streak;
            if (f->imu_heading_last_valid) imu_heading_used = f->imu_heading_last_rad;
            /* 没有可保持的上一帧航向时无法继续用 IMU，立即降级。 */
            uint8_t needed = (sample == HEADING_SAMPLE_FAULT_I2C && f->imu_heading_last_valid) ?
                             (uint8_t)MPU6050_HEADING_FAULT_FRAMES : 1U;
            if (f->imu_fault_streak >= needed) {
                f->heading_source = HEADING_ENCODER;
                f->heading_fallback_reason = !f->odometry.primed ? HEADING_FALLBACK_STARTUP :
                    (sample == HEADING_SAMPLE_FAULT_I2C ? HEADING_FALLBACK_I2C : HEADING_FALLBACK_DATA);
                f->heading_fallback_ms = now_ms;
            }
        }
    }
#endif
    float previous_heading=f->odometry.heading_rad;
    bool heading_primed=f->odometry.primed;
    if (!odometry_update_with_heading(&f->odometry, counts, dt,
#if MPU6050_ENABLED
                                      f->heading_source == HEADING_IMU,
                                      imu_heading_used - f->imu_heading_offset_rad
#else
                                      false, 0.0f
#endif
                                      )) {
        line_follow_stop(f, LINE_STOP_ENCODER);
        if (start_request) f->start_result = LINE_START_REJECTED_FAULT;
        return;
    }
#if !AUTO_STOP_ENABLED
    /* 消费锁存前复核，旧的低速请求也不能抢占当前惯导阶段。 */
    if (f->bypassed_stop_reason != LINE_STOP_NONE && ins_in_control(f))
        f->bypassed_stop_reason = LINE_STOP_NONE;
    if (f->bypassed_stop_reason != LINE_STOP_NONE) {
        bool narrow = route_narrow(&obs);
        float error = narrow ? obs.position * 0.04f :
            wrap_angle_rad(f->hold_heading_rad - f->odometry.heading_rad);
        if (narrow) f->hold_heading_rad = f->odometry.heading_rad;
        float correction = limit_symmetric(HEADING_KP_CM_S_PER_RAD * error, 6.0f);
        f->left_target_cm_s = 24.0f + correction;
        f->right_target_cm_s = 24.0f - correction;
        update_wheel_mix(f);
        f->state = narrow ? LINE_TRACKING : LINE_GAP_HOLD;
        if (!speed_control_update(&f->speed, f->left_target_cm_s, f->right_target_cm_s,
                                  f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s,
                                  dt, &f->command))
            line_follow_stop(f, LINE_STOP_ENCODER);
        return;
    }
#endif
    if (f->start_line_seeking) {
        /* 捕线前不计正式里程与位姿坐标，仅累计安全边界距离；轮速与航向继续正常更新。 */
        f->start_seek_distance_cm += fabsf(f->odometry.distance_cm);
        f->odometry.distance_cm = 0.0f;
        f->odometry.left_distance_cm = 0.0f;
        f->odometry.right_distance_cm = 0.0f;
        f->odometry.sensor_distance_cm = 0.0f;
        f->odometry.x_cm = 0.0f;
        f->odometry.y_cm = 0.0f;
        float s_h, c_h;
        fast_sincosf(f->odometry.heading_rad, &s_h, &c_h);
        f->odometry.sensor_x_cm = GRAY_FORWARD_OFFSET_CM * c_h;
        f->odometry.sensor_y_cm = GRAY_FORWARD_OFFSET_CM * s_h;
    }
    if (heading_primed) {
        float rate = (f->odometry.heading_rad - previous_heading) / dt;
        float alpha = dt / (JUNCTION_YAW_FILTER_TAU_S + dt);
        f->turn_yaw_rate_rad_s += alpha * (rate - f->turn_yaw_rate_rad_s);
#if MPU6050_ENABLED
        if (f->heading_source == HEADING_IMU) {
            if (f->imu_yaw_rate_sample_valid) {
                f->yaw_rate_rad_s = f->imu_yaw_rate_sample_rad_s;
            } else if (sample != HEADING_SAMPLE_STALE) {
                f->yaw_rate_rad_s = rate;
            }
        } else {
            float enc_alpha = dt / (0.006f + dt);
            f->yaw_rate_rad_s += enc_alpha * (rate - f->yaw_rate_rad_s);
        }
#else
        float enc_alpha = dt / (0.006f + dt);
        f->yaw_rate_rad_s += enc_alpha * (rate - f->yaw_rate_rad_s);
#endif
    } else if (f->heading_source == HEADING_IMU && f->imu_yaw_rate_sample_valid) {
        f->yaw_rate_rad_s = f->imu_yaw_rate_sample_rad_s;
    }
    f->imu_yaw_rate_sample_valid = false;
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
    uint8_t previous_valid_count = f->valid_count;
#endif
    bool single = route_narrow(&obs);
#if !PRESET_ROUTE_ENABLED
    bool opposite_search_edge = f->pure_corner_searching &&
                                obs.kind == GRAY_VALID &&
                                obs.position * (float)f->pure_corner_dir <= -5.0f;
    bool narrow = single && !opposite_search_edge;
#else
    bool narrow = single;
#endif
    if (narrow) {
        if (f->valid_count < LINE_CONFIRM_SAMPLES) ++f->valid_count;
    } else f->valid_count = 0;
    if (single) {
        if (f->single_line_count < LINE_CONFIRM_SAMPLES) ++f->single_line_count;
    } else f->single_line_count = 0;
    bool stable = f->valid_count >= LINE_CONFIRM_SAMPLES && f->gray_bus_healthy;
    bool start_stable = f->single_line_count >= LINE_CONFIRM_SAMPLES && f->gray_bus_healthy;
    if (f->state == LINE_IDLE || f->state == LINE_STOPPED) {
        if (!start_request || !start_allowed(f)) return;
#if PRESET_ROUTE_ENABLED
        if (!f->route.valid) {
            line_follow_stop(f, LINE_STOP_ROUTE);
            f->start_result = LINE_START_REJECTED_ROUTE;
            return;
        }
        /* START 是位姿原点。旧的位姿导航假设「START 时相对航向 = 0、里程位姿 = 0」，
         * 但上电后把车搬上赛道时会转动车体，IMU 相对航向在 START 已不是 0；此时
         * world = h − π/2 的换算把本行 waypoint 算到车后（bar_proj<0 → passed），
         * 位姿触发在 d≈0 立刻接受动作 —— 现场表现就是一按 START 就左转、不先直行。
         * 这里在每次 START 重新对齐：航向零点取当前 IMU 读数，里程位姿清零。 */
#if MPU6050_ENABLED
        f->imu_heading_offset_rad = (f->heading_source == HEADING_IMU &&
                                     (sample == HEADING_SAMPLE_OK || sample == HEADING_SAMPLE_STALE) &&
                                     isfinite(imu_heading_used)) ? imu_heading_used : 0.0f;
#else
        f->imu_heading_offset_rad = 0.0f;
#endif
        f->odometry.heading_rad = 0.0f;
        f->odometry.x_cm = f->odometry.y_cm = 0.0f;
        f->odometry.sensor_x_cm = GRAY_FORWARD_OFFSET_CM;
        f->odometry.sensor_y_cm = 0.0f;
        if (!start_stable) {
            f->odometry.distance_cm = 0.0f;
            f->odometry.left_distance_cm = 0.0f;
            f->odometry.right_distance_cm = 0.0f;
            f->odometry.sensor_distance_cm = 0.0f;
        }
        route_start(&f->route, f->odometry.distance_cm, now_ms);
#else
        if (!start_stable) {
            f->odometry.distance_cm = 0.0f;
            f->odometry.left_distance_cm = 0.0f;
            f->odometry.right_distance_cm = 0.0f;
            f->odometry.sensor_distance_cm = 0.0f;
            f->odometry.x_cm = f->odometry.y_cm = 0.0f;
        }
#endif
        f->start_result = LINE_START_ACCEPTED;
        f->start_line_seeking = !start_stable;
        f->start_seek_ms = now_ms;
        f->start_seek_distance_cm = 0.0f;
        f->stop_sprint_esc_off = false;
        f->hold_heading_rad = f->odometry.heading_rad;
        f->state = f->start_line_seeking ? LINE_GAP_HOLD : LINE_TRACKING;
        f->stop_reason = LINE_STOP_NONE;
#if BLACKBOX_LOG_ENABLED
        memset(f->turn_exit, 0, sizeof f->turn_exit);
        f->stop_snapshot = (LineStopSnapshot){0};
#endif
        f->last_reliable_ms = now_ms;
        f->have_reliable = start_stable;
        f->abnormal = false;
        f->base = 0.0f;
        f->startup_elapsed_s = 0.0f;
        f->braking_slew = (BrakingSlew){0};
        f->braking_active=false;
        f->braking_speed_primed=false;
        f->braking_reverse_ms=0;
        f->braking_reverse_active=false;
        f->braking_required_cm_s2=0;
        /* 标定用：每次 START 重新记录本轮最负实测减速度。 */
        f->braking_accel_cm_s2=0;
        f->braking_accel_min_cm_s2=0;
        f->turn_yaw_rate_rad_s=0;
        f->yaw_rate_rad_s = 0.0f;
        f->outer_omega_ref_rad_s = 0.0f;
        f->pure_corner_dir = 0;
        f->pure_corner_armed_ms = now_ms;
        f->pure_corner_armed_cm = f->odometry.distance_cm;
        f->pure_corner_searching = false;
        reset_steering_history(f);
        steer_inner_reset(&f->inner_yaw);
        speed_control_reset(&f->speed);
    }
    if (f->start_line_seeking) {
        if (narrow && stable) {
            /* 捕线成功：从此帧起归零里程/路径原点并切入正常巡线。 */
            f->start_line_seeking = false;
            f->have_reliable = true;
            f->last_reliable_ms = now_ms;
            f->reliable_position = obs.position;
            f->abnormal = false;
            f->braking_active = false;
            f->braking_speed_primed = false;
            f->braking_reverse_ms = 0;
            f->braking_reverse_active = false;
            reset_steering_history(f);
#if PRESET_ROUTE_ENABLED
            route_start(&f->route, f->odometry.distance_cm, now_ms);
#endif
        } else {
            if (LINE_LOSS_STOP_ACTIVE &&
                ((uint32_t)(now_ms - f->start_seek_ms) >= START_LINE_SEEK_TIMEOUT_MS ||
                 f->start_seek_distance_cm >= START_LINE_SEEK_MAX_CM)) {
                line_follow_stop(f, LINE_STOP_LOST);
                return;
            }
            /* 方框内直行捕线：保持初始发车航向直行；无线及方框边缘全白不作为歧义处理。 */
            f->state = LINE_GAP_HOLD;
            f->abnormal = false;
#if PRESET_ROUTE_ENABLED
            float launch_speed = fminf(route_cruise_speed(&f->route), START_LINE_SEEK_SPEED_CM_S);
#else
            float launch_speed = fminf(LINE_FOLLOW_SPEED_CM_S, START_LINE_SEEK_SPEED_CM_S);
#endif
            float correction = 0.0f;
            if (!compute_heading_hold_steering(f, f->hold_heading_rad, 0.0f,
                                               launch_speed, dt, &correction)) {
                line_follow_stop(f, LINE_STOP_FAULT);
                return;
            }
            outer_targets(f, launch_speed, correction, dt);
        #if PRESET_ROUTE_ENABLED
    f->speed.traction_accel_cm_s2 = 0.0f;
#else
    f->speed.traction_accel_cm_s2 = PROFILE_TRACTION_ACCEL_CM_S2;
#endif
            if (!speed_control_update_decel(&f->speed, f->left_target_cm_s, f->right_target_cm_s,
                                            f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s,
                                            dt, false, false, &f->command)) {
                line_follow_stop(f, LINE_STOP_ENCODER);
            }
            return;
        }
    }
#if PRESET_ROUTE_ENABLED
    bool bar_hold_loss=f->route.bar_hold_state!=ROUTE_BAR_HOLD_NONE &&
        f->route.bar_hold_index==f->route.index;
#else
    bool bar_hold_loss=false;
#endif
    bool pose_bounded_loss=(f->route.pose_mode || bar_hold_loss) &&
        (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE);
    bool after_hexagon=PRESET_ROUTE_ENABLED && f->route.pose_mode &&
        f->route.index>0 && f->route.steps[f->route.index-1].action==HEXAGON &&
        f->route.index<f->route.count && f->route.steps[f->route.index].action!=STOP &&
        (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE);
#if PRESET_ROUTE_ENABLED
    uint32_t lost_ms = pose_bounded_loss ? POSE_BOUNDED_LOSS_MS : INTERFERENCE_TIMEOUT_MS;
    float lost_cm = pose_bounded_loss ? POSE_BOUNDED_LOSS_CM : INTERFERENCE_MAX_DISTANCE_CM;
#else
    uint32_t lost_ms = pose_bounded_loss
        ? POSE_BOUNDED_LOSS_MS
        : (f->pure_corner_searching ? PURE_CORNER_SEARCH_TIMEOUT_MS : INTERFERENCE_TIMEOUT_MS);
    float lost_cm = pose_bounded_loss
        ? POSE_BOUNDED_LOSS_CM
        : (f->pure_corner_searching ? PURE_CORNER_SEARCH_MAX_CM : INTERFERENCE_MAX_DISTANCE_CM);
#endif
    if(after_hexagon) {
        /* 环岛出环直行段允许覆盖本行段距并留有余量，避免未到下一路口即按 30 cm 判丢线。 */
        float row_len=f->route.index<f->route.count
            ?f->route.steps[f->route.index].segment_length_cm:0.0f;
        lost_cm=fmaxf(lost_cm,row_len+ROUTE_WAYPOINT_MARGIN_CM+10.0f);
        uint32_t row_ms=(uint32_t)((lost_cm/10.0f)*1000.0f);
        if(row_ms>lost_ms) lost_ms=row_ms;
    }
    bool gray_loss_expired=LINE_LOSS_STOP_ACTIVE && f->abnormal &&
        ((uint32_t)(now_ms-f->last_reliable_ms)>=lost_ms ||
         fabsf(f->odometry.distance_cm-f->abnormal_origin_cm)>=lost_cm);
#if !PRESET_ROUTE_ENABLED
    bool pure_corner_overturned = LINE_LOSS_STOP_ACTIVE &&
        f->pure_corner_searching &&
        fabsf(f->odometry.heading_rad - f->pure_corner_start_heading_rad) >=
            PURE_CORNER_SEARCH_MAX_TURN_RAD;
    if(gray_loss_expired || pure_corner_overturned) {line_follow_stop(f,LINE_STOP_LOST);return;}
#endif
#if PRESET_ROUTE_ENABLED
    bool route_owned_gray_loss=route_owns_gray_loss(&f->route);
    RouteState previous_route = f->route.state;
    size_t previous_index = f->route.index;
    float previous_exit_axis=route_turn_exit_heading_rad(&f->route);
    bool right_angle_handoff=previous_route==ROUTE_EXECUTING &&
        !f->route.passing_junction && f->route.steps[previous_index].action!=HEXAGON &&
        fabsf(fabsf(route_turn_target_rad(&f->route))-JUNCTION_TURN_TARGET_RAD)<0.0001f;
    bool completing_turn=previous_route==ROUTE_CLEARING &&
        !f->route.passing_junction &&
        route_current_action(&f->route)!=STRAIGHT &&
        !route_action_is_fork(route_current_action(&f->route));
#if BLACKBOX_LOG_ENABLED
    float previous_turn=(f->odometry.heading_rad-f->route.entry_heading)*
        (route_current_action(&f->route)==LEFT?-1.0f:1.0f);
#endif
    route_set_speed(&f->route, f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s);
    /* Odometry frame -> track frame. The odometry origin is the START point in
     * the car's initial heading (x forward, y right); the planner's anchored
     * start pose places it in track coordinates (production: P headong north). */
    {
        static bool start_sc_valid = false;
        static float cached_start_h = 0.0f, cos_h = 1.0f, sin_h = 0.0f;
        float start_h = f->route.start_heading_rad;
        if (!start_sc_valid || start_h != cached_start_h) {
            fast_sincosf(start_h, &sin_h, &cos_h);
            cached_start_h = start_h;
            start_sc_valid = true;
        }
        float axle_x=f->route.start_x_cm+f->odometry.x_cm*cos_h-f->odometry.y_cm*sin_h;
        float axle_y=f->route.start_y_cm+f->odometry.x_cm*sin_h+f->odometry.y_cm*cos_h;
        /* 总线失败在巡线层按无线保护，但不能给路径层提供真实断线证据。 */
        GrayObservation nav_obs = obs;
        if (!f->gray_bus_healthy) nav_obs.kind = GRAY_AMBIGUOUS;
        route_update_pose(&f->route, nav_obs, f->odometry.distance_cm, f->odometry.heading_rad, now_ms,
                          axle_x, axle_y);
    }
    if (f->route.sprint_loss_confirmed && f->route.state != ROUTE_FINISHED) {
        line_follow_stop(f, LINE_STOP_LOST);
        return;
    }
    /* Let real same-frame node confirmation transfer the budget. Unconfirmed
     * candidates/FOLLOW still expire before normal line recovery can renew it. */
    if(gray_loss_expired && !route_owned_gray_loss && !route_owns_gray_loss(&f->route)) {
        line_follow_stop(f,LINE_STOP_LOST);return;
    }
    if(f->route.state==ROUTE_EXECUTING && !f->route.passing_junction &&
       previous_route!=ROUTE_EXECUTING) f->exit_heading_pending=false;
    if(right_angle_handoff && f->route.state==ROUTE_CLEARING) {
        f->exit_heading_rad=previous_exit_axis;
        f->exit_heading_origin_cm=f->odometry.distance_cm;
        f->exit_heading_pending=true;
    }
    Action active_action = route_current_action(&f->route);
    bool active_is_turn = active_action != STRAIGHT && !route_action_is_fork(active_action);
    if(previous_route!=ROUTE_EXECUTING && f->route.state==ROUTE_EXECUTING &&
       !f->route.passing_junction && active_action==STRAIGHT) {
        if(f->route.steps[f->route.index].turn_approach_cm>=20.0f &&
           (f->route.post_turn_slow || f->post_turn_aligning || (f->route.index && f->route.steps[f->route.index-1U].action == CUSTOM_TURN))) {
            f->hold_heading_rad=f->route.line_exit_heading_rad;
        } else {
            f->hold_heading_rad=heading_history_lookup(f,now_ms,f->route.entry_heading);
        }
    }
    /* 格内到角帧可同时交给下一格，仍保存上一弯出口轴和黑匣子记录。 */
    bool direct_exit = previous_route == ROUTE_EXECUTING && previous_index != f->route.index &&
                       f->route.arc_just_exited;
    bool entered_clear = previous_route == ROUTE_EXECUTING && (f->route.state == ROUTE_CLEARING || direct_exit);
    if(entered_clear && !f->route.passing_junction && active_is_turn) {
        f->post_turn_heading_rad=
            (f->route.steps[previous_index].action==HEXAGON ||
             (f->route.steps[previous_index].corner_arc_enabled && f->route.line_exit_confirmed))
                ? f->route.line_exit_heading_rad : previous_exit_axis;
        f->post_turn_align_samples=0;
        f->post_turn_aligning=false;
        f->exit_accelerating=false;
    }
    bool handed_off = (completing_turn || direct_exit) && f->route.index!=previous_index &&
              f->route.state!=ROUTE_EXECUTING && f->route.state!=ROUTE_BRAKING &&
              f->route.state!=ROUTE_RECOVERING && f->route.state!=ROUTE_FAILED &&
              f->route.state!=ROUTE_FINISHED;
    bool in_clear = f->route.state==ROUTE_CLEARING && !f->route.passing_junction && active_is_turn;
    bool on_line = f->route.state==ROUTE_FOLLOW &&
                   !route_bar_hold_active(&f->route,f->odometry.distance_cm);
    /* 八字全程不借用灰度居中帧。交接后从新帧开始确认。 */
    if (f->route.return_axis_valid || route_is_ins_straight_push(&f->route)) {
        f->valid_count = f->post_turn_align_samples = 0;
        narrow = stable = false;
    } else if (in_clear || (on_line && (handed_off || f->post_turn_aligning))) {
        bool settled = !in_clear && !handed_off && f->odometry.distance_cm-f->route.origin_cm>=30.0f &&
                       fabsf(f->yaw_rate_rad_s)<=POST_TURN_ALIGNED_YAW_RATE_RAD_S;
        bool aligned = fabsf(wrap_angle_rad(f->post_turn_heading_rad-f->odometry.heading_rad)) <= POST_TURN_ALIGNED_HEADING_RAD &&
                       fabsf(f->turn_yaw_rate_rad_s) <= POST_TURN_ALIGNED_YAW_RATE_RAD_S;
        if ((settled || aligned) && route_centered(&obs)) {
            if(f->post_turn_align_samples<LINE_CONFIRM_SAMPLES) ++f->post_turn_align_samples;
        } else f->post_turn_align_samples=0;
    }
    if (!in_clear && (handed_off || f->post_turn_aligning)) {
#if !TURN_EXIT_ACCEL_ENABLED
        if (handed_off) {
            f->post_turn_aligning = f->exit_accelerating = false;
        } else
#endif
        if (!handed_off && !on_line) {
            f->post_turn_align_samples = 0;
        } else if (f->post_turn_align_samples >= LINE_CONFIRM_SAMPLES) {
            f->post_turn_aligning = false;
            f->route.post_turn_slow = false;
            f->route.arc_just_exited = f->route.arc_anchor_valid = false;
            f->exit_accelerating = TURN_EXIT_ACCEL_ENABLED;
        } else if (handed_off) {
            f->post_turn_aligning = true;
            f->exit_accelerating = false;
        }
    }
    if((f->route.state==ROUTE_EXECUTING && !f->route.passing_junction) ||
       f->route.state==ROUTE_BRAKING || f->route.state==ROUTE_RECOVERING) {
        f->post_turn_aligning=false;
        f->post_turn_align_samples=0;
    }
#if ESC_STOP_SPRINT_CUTOFF_ENABLED
    if (!route_is_stop_sprint(&f->route) || f->start_line_seeking ||
        f->route.state == ROUTE_BRAKING || f->route.state == ROUTE_RECOVERING ||
        f->route.state == ROUTE_EXECUTING || f->route.state == ROUTE_CLEARING) {
        f->stop_sprint_esc_off = false;
    } else if (!f->stop_sprint_esc_off &&
               f->route.state == ROUTE_FOLLOW &&
               !f->post_turn_aligning && !f->route.post_turn_slow && !f->route.arc_just_exited &&
               (f->odometry.distance_cm - f->route.origin_cm) >= ESC_STOP_SPRINT_CUTOFF_MIN_CM &&
               fabsf(f->yaw_rate_rad_s) <= ESC_STOP_SPRINT_MAX_YAW_RATE_RAD_S) {
        f->stop_sprint_esc_off = true;
    }
#else
    f->stop_sprint_esc_off = false;
#endif
    /* The borrowed axis is local to the front-sensor handoff corridor. */
    if(f->exit_heading_pending &&
       fabsf(f->odometry.distance_cm-f->exit_heading_origin_cm)>GRAY_FORWARD_OFFSET_CM)
        f->exit_heading_pending=false;
    if(f->exit_heading_pending && f->route.state==ROUTE_FOLLOW &&
       !f->post_turn_aligning &&
       f->route.approach_center_count>=LINE_CONFIRM_SAMPLES &&
       (fabsf(wrap_angle_rad(f->odometry.heading_rad-f->exit_heading_rad))<=JUNCTION_PASS_ALIGNED_RAD ||
        fabsf(f->turn_yaw_rate_rad_s)<=JUNCTION_PASS_SETTLED_YAW_RAD_S))
        f->exit_heading_pending=false;
#if BLACKBOX_LOG_ENABLED
    if (previous_index < TURN_EXIT_COUNT) {
        TurnExitDiagnostics *record = &f->turn_exit[previous_index];
        if (previous_route != ROUTE_EXECUTING && f->route.state == ROUTE_EXECUTING &&
            previous_index == f->route.index && !f->route.passing_junction) {
            *record = (TurnExitDiagnostics){
                .capture_seen = true, .capture_ms = now_ms,
                .capture_mask = f->route.previous_line_mask,
                .inertial_entry = f->route.last_confirmed_kind == JUNCTION_EVIDENCE_INS,
                .confirm_progress_cm = f->route.arc_confirm_cm - f->route.origin_cm,
                .capture_turn_rad = f->odometry.heading_rad - f->route.entry_heading
            };
        } else if (entered_clear) {
            record->valid = true;
            record->clearing_ms = now_ms;
            record->clearing_turn_rad = record->minimum_turn_rad = previous_turn;
            record->clearing_mask = obs.line_mask;
        }
        if ((previous_route == ROUTE_CLEARING || direct_exit) && record->valid) {
            record->minimum_turn_rad = fminf(record->minimum_turn_rad, previous_turn);
            if (f->route.index != previous_index) {
                record->handed_off = true;
                record->handoff_ms = now_ms;
                record->handoff_turn_rad = previous_turn;
                record->handoff_mask = obs.line_mask;
            }
        }
    }
#endif
    if (f->route.state == ROUTE_FAILED &&
        !route_recover_navigation(&f->route,f->odometry.distance_cm,f->odometry.heading_rad,now_ms)) {
        line_follow_stop(f, LINE_STOP_ROUTE); return;
    }
    if(f->route.state==ROUTE_RECOVERING && previous_route!=ROUTE_RECOVERING) {
        pid_reset(&f->pid);pid_reset(&f->pivot_pid);f->abnormal=false;f->exit_heading_pending=false;
        f->post_turn_aligning=false;f->post_turn_align_samples=0;
    }
    if (f->route.state == ROUTE_FINISHED) { line_follow_stop(f, LINE_STOP_ROUTE_COMPLETE); return; }
    if (previous_route == ROUTE_EXECUTING && f->route.state == ROUTE_CLEARING) {
        f->exit_accelerating = false; /* 离口完成才开启下一段加速。 */
        /* Capture and clearance share the same line/velocity loops. Preserve
         * lateral derivative and reverse evidence through this FSM boundary. */
        f->abnormal = false;
        if(f->route.line_exit_confirmed) f->have_reliable = true;
        f->last_reliable_ms = now_ms;
    }
    const RouteStep *step = &f->route.steps[f->route.index];
#if GRAY_CHANNEL_COUNT == 16U
    int keep_dir = (f->route.state == ROUTE_FOLLOW || f->route.state == ROUTE_CANDIDATE ||
                    (f->route.state == ROUTE_CLEARING && f->route.arc_just_exited))
                       ? route_side_dash_keep_dir(&f->route) : 0;
    float dash_travel = f->odometry.distance_cm - f->route.clear_cm;
    bool dash_seeking = f->route.arc_just_exited && !f->route.have_approach_center;
    bool dash_fresh = (uint32_t)(f->last_reliable_ms - f->route.last_arc_ms) <=
                      (LINE_CONFIRM_SAMPLES - 1U) * CONTROL_PERIOD_MS;
    if (keep_dir) {
        /* 双区按图中实线所在侧选取。单区靠近虚线一侧时需用入口几何
         * 或最近位置排除跳线。原始观测仍供路口、离口和黑匣子使用。 */
        narrow = route_keep_lane(&obs, keep_dir);
        /* 第二边的宽实线可与虚线只隔一路。仅使用分类器在守线侧
         * 选定的独立连续带，不跨缺口补齐，也不改变路径层的节点证据。 */
        if (!narrow && f->route.dash_ins_armed && f->route.state == ROUTE_FOLLOW &&
            step->angle_deg * keep_dir > 0 && obs.kind == GRAY_VALID &&
            (obs.selected_mask & GRAY_CENTER_MASK) && obs.position * keep_dir > 0) {
            unsigned band = obs.selected_mask;
            unsigned width = 32U - __builtin_clz(band) - __builtin_ctz(band);
            narrow = width == 5U || width == 6U;
        }
        if (narrow && obs.region_count == 1U && obs.position * keep_dir < -JUNCTION_CENTER_LIMIT) {
            if (dash_seeking && dash_travel <= DASH_EXIT_WINDOW_CM) {
                float axis = f->route.line_exit_heading_rad;
                float projected = lateral_cross_err_cm(&f->route, axis, f->route.arc_anchor_x_cm,
                                                        f->route.arc_anchor_y_cm) +
                                  GRAY_FORWARD_OFFSET_CM * (f->odometry.heading_rad - axis);
                float residual = projected + obs.position * (GRAY_SENSOR_HALF_SPAN_CM / 7.0f);
                narrow = (f->route.arc_anchor_valid && fabsf(residual) < DASH_EXIT_MATCH_CM) ||
                         fabsf(obs.position) <= DASH_EXIT_POSITION_LIMIT ||
                         (dash_fresh && f->abnormal && dash_travel >= 3.0f && fabsf(obs.position) <= 6.1f);
            } else {
                narrow = line_follow_have_recent_position(f, now_ms) &&
                         fabsf(obs.position - f->reliable_position) <= JUNCTION_SMOOTH_POSITION_STEP;
            }
        }
        f->valid_count = narrow ? previous_valid_count : 0;
        if (narrow && f->valid_count < LINE_CONFIRM_SAMPLES) ++f->valid_count;
        stable = f->valid_count >= LINE_CONFIRM_SAMPLES;
    }
#endif
    float entry_speed_limit = route_entry_speed_limit(&f->route);
    float raw_cruise_speed = route_cruise_speed(&f->route);
    float base_speed = raw_cruise_speed;
    const RouteStep *planning_step = &f->route.steps[route_planning_index(&f->route)];
    float planning_origin=route_planning_origin(&f->route);
    float planning_entry_speed=route_planning_entry_speed_limit(&f->route);
    float navigation_wheel_cap=WHEEL_TARGET_MAX_CM_S;
    float envelope_cap = raw_cruise_speed;
    /* Segment length selects cruise speed; every known length needs the same
     * entry-speed envelope, including short segments and clearance previews.
     * Final sprint-finish rows skip deceleration completely. */
    bool stop_sprint_planning = (planning_step->action == STOP && planning_step->turn_approach_cm > 0.0f);
    if (TURN_APPROACH_SLOWDOWN_ENABLED && planning_step->segment_length_cm>0 &&
        !stop_sprint_planning &&
        f->route.final_segment_active && (f->route.state==ROUTE_FOLLOW ||
        f->route.state==ROUTE_CANDIDATE || f->route.state==ROUTE_CLEARING)) {
        if(!f->braking_active || f->braking_origin_cm!=planning_origin) {
            f->braking_slew=(BrakingSlew){outer_target(f),0};
            f->braking_origin_cm=planning_origin;
            f->braking_active=true;
            f->braking_speed_primed=false;
            f->braking_reverse_ms=0;
            f->braking_reverse_active=false;
        }
        float speed=fmaxf(fabsf(f->odometry.left_speed_cm_s),
                          fabsf(f->odometry.right_speed_cm_s));
        float raw_accel=f->braking_imu_sample_valid && f->heading_source==HEADING_IMU ?
            f->braking_imu_sample_cm_s2 :
            (f->braking_speed_primed ? (speed-f->braking_previous_speed_cm_s)/dt : 0.0f);
        f->braking_imu_used=f->braking_imu_sample_valid && f->heading_source==HEADING_IMU;
        f->braking_previous_speed_cm_s=speed;
        if(!f->braking_speed_primed) f->braking_accel_cm_s2=raw_accel;
        else f->braking_accel_cm_s2+=dt/(BRAKING_ACCEL_FILTER_TAU_S+dt)*
            (raw_accel-f->braking_accel_cm_s2);
        f->braking_speed_primed=true;
        /* 跨 U 后已在捕线点重锚，直线接管前没有上个转弯的轮轴前移。 */
        bool line_arc = planning_step->action == HEXAGON && planning_step->junction_count &&
                        planning_step->arc_radius_cm > 0;
        float exit_advance=route_planning_index(&f->route)>0 && !line_arc ? WHEEL_TRACK_CM : 0;
        float target_distance=fmaxf(0,planning_step->segment_length_cm-
            GRAY_FORWARD_OFFSET_CM-exit_advance);
        BrakingPlan plan = braking_plan(base_speed, fminf(base_speed,planning_entry_speed),
            target_distance, f->odometry.distance_cm-planning_origin,
            speed,
            BRAKING_SAFE_DECEL_CM_S2, BRAKING_DISTANCE_MARGIN_CM, BRAKING_CALIBRATION_CONFIRMED);
        if (!plan.valid) { line_follow_stop(f,LINE_STOP_ROUTE); return; }
        navigation_wheel_cap=fminf(navigation_wheel_cap,plan.allowed_speed);
        envelope_cap=fminf(envelope_cap,plan.allowed_speed);
        /* 标定用（不参与决策）：包络上限低于路段巡航速度时，车确实在减速，
         * 记录这一轮观测到的最负实测减速度，供 BRAKING_SAFE_DECEL_CM_S2 标定。
         * 只在速度高于量化噪声区（>20 cm/s）时记录。 */
        if(plan.allowed_speed<base_speed-0.5f && speed>20.0f &&
           f->braking_accel_cm_s2<f->braking_accel_min_cm_s2)
            f->braking_accel_min_cm_s2=f->braking_accel_cm_s2;
        BrakingDecision decision=braking_decide(speed,planning_entry_speed,plan.remaining_cm,
            -f->braking_accel_cm_s2,BRAKING_SAFE_DECEL_CM_S2,BRAKING_REVERSE_GUARD_CM);
        f->braking_required_cm_s2=decision.required_decel;
        f->braking_reverse_active=false;
        if(decision.distance_exhausted && speed>planning_entry_speed+REVERSE_BRAKE_MARGIN_CM_S) {
            /* 余量不足只记诊断，弯前仍按表速包络减速。 */
            f->route.navigation_warning=ROUTE_FAILURE_BRAKE_DISTANCE;
        }
#if BRAKING_REVERSE_HARDWARE_CONFIRMED && MOTOR_REVERSE_BRAKE_ENABLED
        if(decision.reverse_needed && !decision.distance_exhausted && narrow && stable &&
           step->cruise_speed>=REVERSE_BRAKE_MIN_CRUISE_CM_S &&
           f->route.state==ROUTE_FOLLOW &&
           fminf(f->odometry.left_speed_cm_s,f->odometry.right_speed_cm_s)>
               BRAKING_REVERSE_MIN_SPEED_CM_S &&
           f->braking_reverse_ms<BRAKING_REVERSE_MAX_MS) {
            uint32_t frame_ms=(uint32_t)(dt*1000.0f+0.5f);
            if(frame_ms<=BRAKING_REVERSE_MAX_MS-f->braking_reverse_ms)
                f->braking_reverse_active=true;
        }
#endif
        /* 斜坡只跟踪速度包络，不得钳到实际轮目标：目标本身含位置曲线降速，
         * 两者相扣会衰减收敛到 rise/(曲线损失)，pos=1 时约 15 cm/s，车辆无法加速。
         * 包络下降由 braking_slew 的 cap 即时钳低，状态限速在下方 fminf 处理，
         * 上升仍受 next_outer/next_base 的 rise*dt 限制，不会跳变。 */
        base_speed = braking_slew(&f->braking_slew,plan.allowed_speed,dt,
                                   TARGET_RISE_CM_S2,BRAKING_TARGET_JERK_CM_S3);
    }
    else {f->braking_active=false;f->braking_reverse_active=false;}
    if (f->route.search_pending && planning_step->segment_length_cm>0) {
        base_speed=fminf(base_speed,planning_entry_speed);
        envelope_cap=fminf(envelope_cap,planning_entry_speed);
    }
    bool uses_corner_arc = route_uses_corner_arc(&f->route);
    bool rolled_corner = uses_corner_arc || f->route.arc_just_exited;
    if(f->route.pose_mode) {
#if !TURN_EXIT_ACCEL_ENABLED
        if(f->route.post_turn_slow && !rolled_corner && !f->route.passing_junction)
            base_speed=fminf(base_speed,fminf(step->turn_speed,JUNCTION_EXIT_SPEED_CM_S));
#endif
    }
#if TURN_EXIT_ACCEL_ENABLED
    if(f->post_turn_aligning &&
       (f->route.state!=ROUTE_CLEARING || f->route.passing_junction)) {
        float arc_cap=(f->route.arc_just_exited && f->route.arc_exit_speed_cm_s>0.0f)
            ? f->route.arc_exit_speed_cm_s
            : entry_speed_limit;
        float unaligned_cap=rolled_corner
            ? fmaxf(POST_TURN_UNALIGNED_SPEED_CM_S,arc_cap)
            : POST_TURN_UNALIGNED_SPEED_CM_S;
        base_speed=fminf(base_speed,unaligned_cap);
    }
#endif
    /* Exit handoff stays slow even while previewing the next distance envelope;
     * a rolling corner keeps turn_speed instead; fork/straight keep base_speed. */
    if(f->route.state==ROUTE_CLEARING && active_is_turn)
        base_speed=fminf(base_speed,rolled_corner
            ? entry_speed_limit
            : fminf(step->turn_speed,JUNCTION_EXIT_SPEED_CM_S));
    if (f->route.state==ROUTE_CANDIDATE &&
        route_target_ready(&f->route,f->odometry.distance_cm,true))
        base_speed=fminf(base_speed,entry_speed_limit);
    if (f->route.state == ROUTE_BRAKING) {
        /* A confirmed node transferred loss ownership to the bounded entry
         * phase (zero targets, time/distance/yaw guards). Do not let a stale
         * CANDIDATE ambiguity preempt its abort into navigation recovery. */
        f->abnormal=false;
        reset_steering_history(f);
        steer_inner_reset(&f->inner_yaw);
        targets(f,0,0,dt);
        f->state=LINE_JUNCTION;
        if(!speed_control_update(&f->speed,0,0,f->odometry.left_speed_cm_s,
                                 f->odometry.right_speed_cm_s,dt,&f->command))
            line_follow_stop(f,LINE_STOP_FAULT);
        return;
    }
#else
    float base_speed = LINE_FOLLOW_SPEED_CM_S;
#endif
    float tracking_position = obs.position;
    /* 同一帧的分支识别只做一次，供转向和干净航向历史共用。 */
    bool branch = route_has_branch(&obs);
    bool split_lane = false;
#if PRESET_ROUTE_ENABLED
    bool arc_settle_decel = false;
    int fork_bias = route_fork_bias_dir(&f->route, f->odometry.distance_cm);
#if GRAY_CHANNEL_COUNT == 16U
    split_lane = split_lane_tracking(f, &obs, fork_bias || keep_dir, &tracking_position);
#else
    /* 8 路兼容模式仍用分叉选边。 */
    if (!fork_bias && f->route.state == ROUTE_FOLLOW && obs.line_mask != GRAY_MASK_ACTIVE)
        fork_bias = route_side_dash_keep_dir(&f->route);
#endif
    float fork_pos = 0.0f;
    bool fork_track_ok = fork_bias && gray_select_fork_position(obs.line_mask, fork_bias, &fork_pos);
    if(route_bar_hold_active(&f->route,f->odometry.distance_cm)) {
        /* A transverse bar hold freezes position PID until approach completes. */
        f->state=LINE_JUNCTION;pid_reset(&f->pid);
        if(!f->abnormal) {
            f->abnormal=true;f->abnormal_origin_cm=f->odometry.distance_cm;
            f->hold_heading_rad=heading_history_lookup(f,now_ms,f->odometry.heading_rad);
        }
        if(f->route.bar_hold_ms==now_ms)
            f->route.bar_hold_heading_rad=f->hold_heading_rad;
        bool cap_to_turn=f->route.state==ROUTE_EXECUTING ||
            route_bar_hold_caps_speed(&f->route,f->odometry.distance_cm);
        float cap=f->route.state==ROUTE_EXECUTING
            ? entry_speed_limit
            : (cap_to_turn ? fminf(base_speed,step->turn_speed) : base_speed);
        float correction=HEADING_KP_CM_S_PER_RAD*
            wrap_angle_rad(f->route.bar_hold_heading_rad-f->odometry.heading_rad)-
            JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
        straight_targets(f,cap,correction,dt);
        cap_wheel_targets(f, cap);
    } else if((f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE) &&
              (step->action==INS_EXIT || route_is_ins_straight_push(&f->route) || route_is_ins_hexagon_arc(&f->route))) {
        /* 直穿段沿用上一动作的出口轴。灰度修正只作用于当前帧。 */
        f->state=LINE_JUNCTION;
        f->abnormal=false;
        pid_reset(&f->pid);
        float ins_speed=fminf(base_speed,entry_speed_limit);
        float correction=0.0f;
        float ins_h=f->route.line_exit_heading_rad;
        if (route_is_triangle_arc(&f->route)) {
            /* 两弧之间穿过 X。只跟连续窄带，禁止分支改变第二弧的起点和转角。 */
            if (previous_index != f->route.index || !narrow || branch || obs.white_count > 4U)
                f->valid_count = 0;
            else if (stable) {
                f->state = LINE_TRACKING;
                f->have_reliable = true;
                f->last_reliable_ms = now_ms;
                f->reliable_position = obs.position;
                ins_h += limit_symmetric(TRIANGLE_LINK_TRIM_RAD * obs.position, 0.20f);
            }
            /* 首弧残留角速度较大时也保留内轮驱动，外轮仍受入口包络约束。 */
            correction = limit_symmetric(axis_steering(f, ins_h, 100.0f), 0.25f * ins_speed);
        } else {
            f->have_reliable=true;
            f->last_reliable_ms=now_ms;
            if (step->action == INS_EXIT) {
                correction = triangle_exit_steering(f, &obs);
            } else if(!compute_heading_hold_steering(f,ins_h,0.0f,ins_speed,dt,&correction)) {
                line_follow_stop(f,LINE_STOP_FAULT);return;
            }
            if (route_is_ins_straight_push(&f->route)) {
                correction=axis_steering(f, ins_h, 58.0f);
            }
        }
        straight_targets(f,ins_speed,correction,dt);
    } else if(fork_track_ok) {
        /* 分叉路口选边高速巡线：全程不停车、不做陀螺仪定点转向，直接沿左/右目标分支连续巡线。 */
        if (f->abnormal) {
            pid_reset(&f->pid);
            if (!(f->odometry.left_speed_cm_s > 20.0f && f->odometry.right_speed_cm_s > 20.0f))
                speed_control_reset(&f->speed);
            f->abnormal = false;
        }
        f->state = LINE_TRACKING;
        f->have_reliable = true;
        f->last_reliable_ms = now_ms;
        f->reliable_position = fork_pos;
        if (narrow && !branch)
            heading_history_push(f, now_ms, f->odometry.heading_rad);
        float fork_cap = (f->route.state == ROUTE_EXECUTING || f->route.state == ROUTE_CANDIDATE)
            ? fminf(base_speed, entry_speed_limit) : base_speed;
        float base = fork_cap * (1.0f - POSITION_CURVE_SLOWDOWN * fabsf(fork_pos) / 7.0f);
        float next = next_outer(f, base, dt);
        float correction = 0.0f;
        if (!compute_tracking_steering(f, fork_pos, base, 0.5f * next, dt, &correction)) {
            line_follow_stop(f, LINE_STOP_FAULT);
            return;
        }
        outer_targets(f, base, correction, dt);
    } else if(f->route.state==ROUTE_CANDIDATE &&
       !route_target_ready(&f->route,f->odometry.distance_cm,true)) {
        f->state=LINE_JUNCTION;f->abnormal=false;pid_reset(&f->pid);
        steer_inner_reset(&f->inner_yaw);
        outer_targets(f,base_speed,HEADING_KP_CM_S_PER_RAD*
            wrap_angle_rad(passage_heading(f,f->route.entry_heading)-f->odometry.heading_rad),dt);
    } else if(f->route.state==ROUTE_RECOVERING) {
        f->state=LINE_JUNCTION;f->abnormal=false;
        steer_inner_reset(&f->inner_yaw);
        heading_history_reset(f);
        if(narrow && stable) {
            float correction;
            if(!steer_outer_pd_update(&f->pid, OUTER_KP1_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
                                      OUTER_KP2_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
                                      OUTER_KD_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
                                      OUTER_DERIVATIVE_TAU_S, obs.position, 1.0f, dt,
                                      NAVIGATION_RECOVERY_SPEED_CM_S*.5f, &correction)) {
                line_follow_stop(f,LINE_STOP_FAULT);return;
            }
            outer_targets(f,NAVIGATION_RECOVERY_SPEED_CM_S,correction,dt);
        } else {
            pid_reset(&f->pid);
            outer_targets(f,NAVIGATION_RECOVERY_SPEED_CM_S,
                HEADING_KP_CM_S_PER_RAD*wrap_angle_rad(f->route.entry_heading-f->odometry.heading_rad)-
                    JUNCTION_YAW_DAMPING*f->yaw_rate_rad_s,dt);
        }
    } else if((f->route.state==ROUTE_EXECUTING ||
               (f->route.state==ROUTE_CLEARING && f->route.pose_mode && !f->route.passing_junction)) &&
              step->action==HEXAGON && !f->route.passing_junction) {
        HexagonNavigation *x=&f->route.hexagon;
        f->state=LINE_JUNCTION;
        f->abnormal=false;
        f->have_reliable=true;
        f->last_reliable_ms=now_ms;
        pid_reset(&f->pid);
        steer_inner_reset(&f->inner_yaw);
        heading_history_reset(f);
        float requested = x->speed_cm_s > 0.0f ? x->speed_cm_s : step->turn_speed;
        bool triangle=route_is_triangle_arc(&f->route);
        /* 先建立曲率，避免入弧时纵向加速与差速同时耗尽抓地力。 */
        bool turning = f->route.state == ROUTE_EXECUTING && x->turning;
        float target = turning ? route_turn_target_rad(&f->route) : 0.0f;
        bool triangle_turn = triangle && turning;
        if (triangle_turn) {
            float boost_at = TRIANGLE_ACCEL_START_RATIO * fabsf(target);
            if (x->arc_progress_rad >= boost_at) requested *= TRIANGLE_ARC_SPEED_SCALE;
            else if (!ESC_ENABLED) requested = fminf(requested, TRIANGLE_FAN_OFF_ENTRY_CM_S);
        }
        /* 仅八字的连续三段 INS 弧使用大半径收尾和专用差速斜坡。 */
        bool eight = !triangle && route_is_ins_hexagon_arc(&f->route);
        float axle=next_base(f,fminf(WHEEL_TARGET_MAX_CM_S,requested),
            triangle_turn ? TRIANGLE_ARC_RISE_CM_S2 : eight ? EIGHT_ACCEL_CM_S2 : target_rise(f),dt);
        float diff;
        if (turning) {
            float dir=target>=0.0f?1.0f:-1.0f;
            float R=route_hexagon_radius_cm(&f->route);
            float yaw_scale=(ODOMETRY_HEADING_SCALE>0.1f) ? ODOMETRY_HEADING_SCALE : 1.0f;
            float exit_heading=f->route.entry_heading+target;
            float rem_err=(exit_heading-f->odometry.heading_rad)*dir;
            bool settle_enabled = eight || R <= CORNER_ARC_RADIUS_CM + 4.0f;
            bool eight_esc = ESC_ENABLED && eight && f->route.return_axis_valid;
            bool tight = eight_esc && f->route.ins_trigger_by_distance && R < EIGHT_RETURN_RADIUS_CM;
            /* 三角形提速后，通用角速度平方包络会在末弧大半程内收差速。 */
            float settle_rad = triangle ? TRIANGLE_SETTLE_RAD :
                               eight ? (eight_esc ? EIGHT_ESC_SETTLE_RAD : 0.33f)
                                     : route_corner_arc_settle_rad_r(target, axle, R);
            float look = rem_err;
            if (eight) {
                yaw_scale = EIGHT_YAW_SCALE;
                look -= (tight ? EIGHT_TIGHT_LOOK_S : 0.024f) * fmaxf(0.0f, dir * f->yaw_rate_rad_s);
            }
            bool in_settle = settle_enabled && look < settle_rad;
            float blend=!in_settle ? 1.0f : sqrtf(fmaxf(0.0f, look/settle_rad));
            float ff=dir*axle*(WHEEL_TRACK_CM/(2.0f*R))*blend;
            float omega_ref=dir*(axle/R)*blend;
            float err=fast_wrap_rad(x->target_heading-f->odometry.heading_rad);
            if(in_settle && dir*err>0.0f) err*=blend;
            float damping = in_settle ? CORNER_ARC_SETTLE_DAMPING :
                triangle ? TRIANGLE_YAW_DAMPING : eight_esc ? EIGHT_ESC_YAW_DAMPING : HEXAGON_ARC_YAW_DAMPING;
            diff=(ff+(triangle ? TRIANGLE_HEADING_KP : eight ? 60.0f : HEXAGON_ARC_HEADING_KP)*err-
                  damping*(f->yaw_rate_rad_s-omega_ref))/yaw_scale;
            if (settle_enabled && rem_err > 0.0f)
                diff = arc_min_steering(diff, dir, axle, f->yaw_rate_rad_s);
            if (triangle || eight) {
                /* 限制两轮半差的变化率，避免瞬间施加全曲率造成横滑。 */
                float last=f->route.arc_diff_slew_cm_s;
                float slew = triangle ? TRIANGLE_DIFF_SLEW_CM_S2 :
                    tight ? EIGHT_TIGHT_SLEW_CM_S2 : eight_esc ? EIGHT_ESC_DIFF_SLEW_CM_S2 : EIGHT_DIFF_SLEW_CM_S2;
                float delta = slew * dt;
                diff=fmaxf(last-delta,fminf(last+delta,diff));
                f->route.arc_diff_slew_cm_s=diff;
            }
            arc_settle_decel=in_settle;
            diff=limit_symmetric(diff, 0.9f*axle);
        } else {
            float ref_h=(f->route.state==ROUTE_CLEARING)
                ? f->route.line_exit_heading_rad : x->target_heading;
            float err=fast_wrap_rad(ref_h-f->odometry.heading_rad);
            bool approach=triangle && step->junction_count && x->state==HEXAGON_ENTERING;
            float inward = route_eight_return_inward(&f->route);
            if (inward != 0.0f) {
                float cross = f->route.return_cross_cm;
                float kp = 95.0f;
                float trim;
                if (f->route.return_line_visible) {
                    trim = 0.085f * f->route.previous_line_position;
                } else if (f->route.return_inner_path && (f->route.return_sweeping || f->route.return_scan_mask)) {
                    /* 先前连续扫到外侧窄带，按未补偿的长直线轴收敛。 */
                    kp = 170.0f;
                    trim = inward * 0.055f * limit_symmetric(cross - 2.0f * f->route.return_cut_cm, INS_EXIT_HALF_TRACK_CM);
                } else if (f->route.return_sweeping) {
                    if (f->route.return_cut_cm >= EIGHT_TIGHT_SEARCH_CM && !f->route.return_scan_mask) kp = 170.0f;
                    trim = inward * EIGHT_RETURN_TRIM_RAD;
                } else {
                    trim = inward * 0.055f * limit_symmetric(cross, INS_EXIT_HALF_TRACK_CM);
                }
                diff = kp * (err + limit_symmetric(trim, EIGHT_RETURN_TRIM_RAD)) - 6.0f * f->yaw_rate_rad_s;
            } else {
                diff=(approach ? 58.0f : HEADING_KP_CM_S_PER_RAD)*err-
                     JUNCTION_YAW_DAMPING*f->yaw_rate_rad_s;
            }
            diff=limit_symmetric(diff, 0.5f*axle);
        }
        axle_targets(f, axle, diff, dt);
        f->exit_accelerating=(f->route.state==ROUTE_CLEARING);
    } else if (f->route.state == ROUTE_EXECUTING) {
        f->exit_accelerating=false;
        bool arc_exec=route_uses_corner_arc(&f->route);
        if(previous_route!=ROUTE_EXECUTING) {
            reset_steering_history(f);
            steer_inner_reset(&f->inner_yaw);
            if(!(arc_exec && previous_route!=ROUTE_BRAKING &&
                 f->odometry.left_speed_cm_s>5.0f &&
                 f->odometry.right_speed_cm_s>5.0f))
                speed_control_reset(&f->speed);
        }
        f->abnormal=false; f->state=LINE_JUNCTION;
        float direction=route_current_action(&f->route)==LEFT?-1.0f:1.0f;
        float target=route_turn_target_rad(&f->route);
        float outer=entry_speed_limit;
        float base=.5f*outer;
        if(f->route.turn_approaching) {
            pid_reset(&f->pid);
            pid_reset(&f->pivot_pid);
            straight_targets(f,outer,HEADING_KP_CM_S_PER_RAD*
                wrap_angle_rad(f->route.action_start_heading-f->odometry.heading_rad),dt);
        } else if(route_current_action(&f->route)==STRAIGHT ||
                  route_action_is_fork(route_current_action(&f->route))) {
            float pass=fminf(base_speed,fmaxf(outer,JUNCTION_PASS_SPEED_CM_S));
            if(route_current_action(&f->route)==STRAIGHT && !f->route.passing_junction) {
                f->abnormal=false;
                f->have_reliable=true;
                f->last_reliable_ms=now_ms;
                pid_reset(&f->pid);
                float cross_err_cm = (f->route.pose_mode && f->route.arc_anchor_valid)
                    ? lateral_cross_err_cm(&f->route, f->hold_heading_rad,
                                           f->route.arc_anchor_x_cm, f->route.arc_anchor_y_cm)
                    : 0.0f;
                float next_spd=next_outer(f,pass,dt);
                float correction=0.0f;
                float aim=f->hold_heading_rad;
                bool gap = step->turn_approach_cm >= 20.0f;
                if (gap) {
                    aim += (ESC_ENABLED ? 1.0f : 2.0f) * (aim - f->odometry.heading_rad);
                }
                if(!compute_heading_hold_steering(f,aim,cross_err_cm,next_spd,dt,&correction)) {
                    line_follow_stop(f,LINE_STOP_FAULT); return;
                }
                /* 跨 U 时按轴速加减半差，避免把直线加速时的轮速滞后当作转向误差。 */
                if (gap) straight_targets(f,pass,correction,dt);
                else outer_targets(f,pass,correction,dt);
            } else {
                straight_targets(f,pass,HEADING_KP_CM_S_PER_RAD*
                    wrap_angle_rad(f->route.entry_heading-f->odometry.heading_rad),dt);
            }
        } else if(arc_exec) {
            pid_reset(&f->pid);
            f->abnormal=false;
            f->have_reliable=true;
            f->last_reliable_ms=now_ms;
            float arc_r=route_arc_radius_cm(&f->route);
            float v_nom=entry_speed_limit;
            float axle=v_nom;
            if(f->route.arc_active && f->route.arc_radius_err_cm>0.5f) {
                axle=fmaxf(0.55f*v_nom,
                           v_nom/(1.0f+0.12f*(f->route.arc_radius_err_cm-0.5f)));
            }
            float yaw_scale=(ODOMETRY_HEADING_SCALE>0.1f) ? ODOMETRY_HEADING_SCALE : 1.0f;
            float exit_heading=f->route.arc_base_heading_rad+target;
            float rem_err=(exit_heading-f->odometry.heading_rad)*direction;
            float omega_nom=axle/arc_r;
            float settle_rad=route_corner_arc_settle_rad_r(target, axle, arc_r);
            /* 入格、出格和阶梯的收尾计入车身转向滞后。实际退出仍须陀螺到角。 */
            float settle_remaining=rem_err;
            if (f->route.arc_active) {
                float yaw = fmaxf(0.0f, direction * f->yaw_rate_rad_s);
                if (route_is_grid_entry(&f->route)) {
                    /* 预测不能吃掉全部余角，否则最后几度可能拖到首格横线之后。 */
                    settle_remaining -= fminf(GRID_ENTRY_MAX_YAW_LEAD_RATIO * rem_err,
                                              GRID_ENTRY_YAW_LEAD_S * yaw);
                }
#if GRAY_CHANNEL_COUNT == 16U
                else if (step->arc_radius_cm != CORNER_ARC_GRID_RADIUS_CM) {
                    settle_remaining -= (step->action == CUSTOM_TURN ? 0.025f : 0.022f) * yaw;
                }
#endif
            }
            bool in_settle=f->route.arc_active && settle_remaining<settle_rad;
            float blend=!f->route.arc_active ? 0.0f
                : (!in_settle ? 1.0f : sqrtf(fmaxf(0.0f,settle_remaining/settle_rad)));
            float omega_ref=f->route.arc_active ? direction*omega_nom*blend : 0.0f;
            float speed_ratio=v_nom>0.1f ? axle/v_nom : 1.0f;
            float ff=direction*f->route.arc_diff_cm_s*speed_ratio*blend;
            float err=wrap_angle_rad(f->route.arc_desired_heading_rad-f->odometry.heading_rad);
            if(in_settle && direction*err>0.0f && f->route.arc_radius_err_cm<=2.0f)
                err*=blend;
            float damping=in_settle ? CORNER_ARC_SETTLE_DAMPING : CORNER_ARC_EXIT_DAMPING;
            float differential=(ff+CORNER_ARC_HEADING_KP*err-
                damping*(f->yaw_rate_rad_s-omega_ref))/yaw_scale;
            if (f->route.arc_active && rem_err > 0.0f)
                differential = arc_min_steering(differential, direction, axle, f->yaw_rate_rad_s);
            float nom_ff=(axle*WHEEL_TRACK_CM)/(2.0f*arc_r*yaw_scale);
            float max_diff_ratio=(arc_r<CORNER_ARC_RADIUS_CM-0.05f)
                ? fmaxf(CORNER_ARC_MAX_DIFF_RATIO,
                        fminf(0.92f,(WHEEL_TRACK_CM/(2.0f*arc_r*yaw_scale))+0.12f))
                : CORNER_ARC_MAX_DIFF_RATIO;
            float max_pos_diff=fminf(max_diff_ratio*axle,
                                     nom_ff+CORNER_ARC_MAX_EXTRA_DIFF_CM_S);
#if GRAY_CHANNEL_COUNT == 16U
            /* KEEP 直角弯：节点和实测轮速均通过后立即建立差速。
             * 陀螺跟不上入弧角速度时借用内轮正转余量，跟上后回到原闭环。 */
            if (arc_r >= 14.0f && route_side_dash_keep_dir(&f->route) && !in_settle &&
                (f->route.arc_active || previous_route == ROUTE_CANDIDATE ||
                 previous_route == ROUTE_BRAKING) &&
                direction*f->yaw_rate_rad_s < 0.75f*omega_nom) {
                max_pos_diff = max_diff_ratio*axle;
                differential = direction*max_pos_diff;
            }
#endif
            float max_neg_diff=in_settle ? 0.45f*axle : max_pos_diff;
            float signed_diff=direction*differential;
            signed_diff=fmaxf(-max_neg_diff,fminf(max_pos_diff,signed_diff));
            differential=direction*signed_diff;
            arc_settle_decel=in_settle;
            axle_targets(f, axle, differential, dt);
        } else {
            /* 紧凑切点枢轴：使用 500 Hz 角度 PID 控制器（比例 + 收尾带抗饱和积分 + 零滞后角速度微分阻尼），
             * 大误差饱和定轴紧转，近目标角对称差速主动刹停外轮旋转惯性；使用未折叠航向差防 ±180° 反号。 */
            pid_reset(&f->pid);
            float target_heading=route_turn_exit_heading_rad(&f->route);
            float err=target_heading-f->odometry.heading_rad;
            float corr=0.0f;
            if(!steer_pivot_pid_update(&f->pivot_pid,err,f->yaw_rate_rad_s,dt,base,&corr)) {
                line_follow_stop(f,LINE_STOP_FAULT); return;
            }
            arc_settle_decel=(fabsf(corr)<0.98f*base);
            pivot_targets(f,outer,corr,dt);
        }
    } else if (f->route.state==ROUTE_CLEARING &&
               !f->route.passing_junction && active_is_turn && !rolled_corner &&
               step->action!=HEXAGON &&
               !(narrow && (stable || !f->abnormal) && !branch &&
                 (!f->route.pose_mode ||
                  (fabsf(f->yaw_rate_rad_s)<=PIVOT_CLEAR_MAX_YAW_RATE_RAD_S &&
                   fabsf(f->odometry.heading_rad -
                         (f->route.line_exit_confirmed ? f->route.line_exit_heading_rad
                                                       : route_turn_exit_heading_rad(&f->route))) <=
                       PIVOT_CLEAR_MAX_OVERSHOOT_RAD)))) {
        /* 枢轴离口去重期（ROUTE_CLEARING）：角速度已收敛且未超调时允许窄线即时跟线衔接短倒角下一点；
         * 一旦无线/宽线、角速度未收敛或超调超过 PIVOT_CLEAR_MAX_OVERSHOOT_RAD (~1.4°)，立即由枢轴角度 PID
         * 硬锁回精确目标航向 line_exit_heading_rad，兼顾 15 cm 短倒角衔接与零过转保护。 */
        f->state=LINE_JUNCTION;
        f->abnormal=false;
        pid_reset(&f->pid);
        float clear_outer=fminf(base_speed,fminf(step->turn_speed,JUNCTION_EXIT_SPEED_CM_S));
        float clear_base=0.5f*clear_outer;
        float ref_h=f->route.line_exit_confirmed
            ? f->route.line_exit_heading_rad
            : route_turn_exit_heading_rad(&f->route);
        f->hold_heading_rad=ref_h;
        float err=ref_h-f->odometry.heading_rad;
        float corr=0.0f;
        if(!steer_pivot_pid_update(&f->pivot_pid,err,f->yaw_rate_rad_s,dt,clear_base,&corr)) {
            line_follow_stop(f,LINE_STOP_FAULT); return;
        }
        arc_settle_decel=true;
        pivot_targets(f,clear_outer,corr,dt);
    } else if (f->route.state==ROUTE_CLEARING && route_current_action(&f->route)==STRAIGHT) {
        f->state=LINE_JUNCTION;
        f->abnormal=false;
        float pass=base_speed;
        if ((route_clear(&f->route,&obs) && stable &&
             f->route.exit_count>=LINE_CONFIRM_SAMPLES) ||
            ((f->route.passing_junction || f->route.ins_gap_samples>=LINE_CONFIRM_SAMPLES) &&
             narrow && stable &&
             obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
             !branch)) {
            /* Only a confirmed centered exit may resume position steering. */
            float line_corr=0.0f;
            if (!compute_tracking_steering(f, obs.position, pass, 0.5f*pass, dt, &line_corr)) {
                line_follow_stop(f, LINE_STOP_FAULT); return;
            }
            outer_targets(f, pass, line_corr, dt);
        } else {
            pid_reset(&f->pid);
            outer_targets(f, pass, HEADING_KP_CM_S_PER_RAD*
                wrap_angle_rad((f->route.passing_junction?passage_heading(f,f->route.entry_heading):
                  f->route.entry_heading)-f->odometry.heading_rad), dt);
        }
    } else
#endif
    if ((split_lane || (narrow && (stable || !f->abnormal)))
#if PRESET_ROUTE_ENABLED
        && f->route.state != ROUTE_CANDIDATE
#endif
    ) {
        if (f->abnormal) {
            pid_reset(&f->pid);
#if PRESET_ROUTE_ENABLED
            if (!((f->route.state == ROUTE_FOLLOW ||
                   (f->route.state == ROUTE_CLEARING && f->route.passing_junction)) &&
                  f->odometry.left_speed_cm_s > 20.0f &&
                  f->odometry.right_speed_cm_s > 20.0f))
#endif
                speed_control_reset(&f->speed);
            f->abnormal = false;
        }
        f->state = LINE_TRACKING;
        if (stable || split_lane) {
            f->have_reliable = true;
            f->last_reliable_ms = now_ms;
            f->reliable_position = tracking_position;
        }
#if !PRESET_ROUTE_ENABLED
        f->pure_corner_searching = false;
        if (f->gray_bus_healthy) {
            int8_t cue = steer_corner_cue_direction(obs.line_mask, obs.white_count);
            if (obs.position >= 3.5f || cue > 0) {
                f->pure_corner_dir = 1;
                f->pure_corner_armed_ms = now_ms;
                f->pure_corner_armed_cm = f->odometry.distance_cm;
            } else if (obs.position <= -3.5f || cue < 0) {
                f->pure_corner_dir = -1;
                f->pure_corner_armed_ms = now_ms;
                f->pure_corner_armed_cm = f->odometry.distance_cm;
            } else if (stable && fabsf(obs.position) <= 1.5f &&
                       obs.white_count <= GRAY_CENTER_CLEAR_MAX_WIDTH &&
                       fabsf(f->odometry.distance_cm - f->pure_corner_armed_cm) > PURE_CORNER_CLEAR_CM) {
                f->pure_corner_dir = 0;
            }
        }
        float pure_slow = 0.0f;
        if (fabsf(obs.position) > 3.5f) {
            pure_slow = PURE_CURVE_SLOWDOWN_MAX * (fabsf(obs.position) - 3.5f) / 3.5f;
        }
        float base = base_speed * (1.0f - POSITION_CURVE_SLOWDOWN * fabsf(obs.position) / 7.0f) *
                     (1.0f - pure_slow);
        /* 摩擦圆弯道限速（前瞻曲率 + 实测曲率）与急弯线索入弯限速 */
        base = steer_curve_speed_limit(
            obs.position, f->yaw_rate_rad_s,
            0.5f * (f->odometry.left_speed_cm_s + f->odometry.right_speed_cm_s),
            PROFILE_LAT_ACCEL_CM_S2, base);
        if (f->pure_corner_dir != 0) {
            base = fminf(base,
                         fmaxf(PURE_CORNER_MIN_SPEED_CM_S,
                               steer_friction_circle_speed(
                                   steer_corner_search_radius(0.0f),
                                   PROFILE_LAT_ACCEL_CM_S2)));
        }
#else
        f->pure_corner_searching = false;
        if (split_lane) base_speed = fminf(base_speed, AMBIGUOUS_SPEED_CM_S);
        float base = base_speed * (1.0f - POSITION_CURVE_SLOWDOWN * fabsf(tracking_position) / 7.0f);
#endif
        float next = next_outer(f,base,dt);
        float correction = 0.0f;
        if (!split_lane && obs.region_count == 1U && !branch)
            heading_history_push(f, now_ms, f->odometry.heading_rad);
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
        /* 第一条阶梯弯后车身仍在横滑，中心线一旦过探头就要回正。
         * 按出口轴加横偏纠正，避免沿当前航向累加并斜穿下一条实线。 */
        if (keep_dir) {
            float axis = f->route.line_exit_heading_rad;
            bool align = f->route.last_confirmed_kind == JUNCTION_EVIDENCE_INS &&
                         fabsf(tracking_position) <= 0.5f;
            float ref = (align ? axis : f->odometry.heading_rad) + DASH_TRACK_RAD_PER_UNIT * tracking_position;
            ref = fminf(axis + DASH_EXIT_MAX_RAD, fmaxf(axis - DASH_EXIT_MAX_RAD, ref));
            pid_reset(&f->pid);
            if (!compute_heading_hold_steering(f, ref, 0, next, dt, &correction)) {
                line_follow_stop(f, LINE_STOP_FAULT);
                return;
            }
        } else
#endif
        if (!compute_tracking_steering(f, tracking_position, base, 0.5f*next, dt, &correction)) {
            line_follow_stop(f, LINE_STOP_FAULT);
            return;
        }
#if !PRESET_ROUTE_ENABLED
        /* 差速转向保权：入弯减速期间若转向指令逼近饱和且角速度尚未跟上，避免双轮同时触及
         * 减速度上限导致偏航角加速度归零；角速度跟上后放回摩擦圆弯道限速。 */
        float wref_sign = f->outer_omega_ref_rad_s > 0.0f ? 1.0f : (f->outer_omega_ref_rad_s < 0.0f ? -1.0f : 0.0f);
        bool yaw_aligned = fabsf(f->outer_omega_ref_rad_s) > 0.5f &&
                           wref_sign * f->yaw_rate_rad_s >= 0.85f * fabsf(f->outer_omega_ref_rad_s);
        if (!yaw_aligned && fabsf(correction) >= 0.35f * fmaxf(next, 1.0f)) {
            float outer_measured = fastest_wheel(f);
            float outer_grip_cap = steer_friction_outer_wheel_cap(
                f->yaw_rate_rad_s, PROFILE_LAT_ACCEL_CM_S2);
            float lifted = fmaxf(base, fminf(base_speed, fminf(outer_measured, outer_grip_cap)));
            if (lifted > base) {
                if (fabsf(correction) >= 0.48f * fmaxf(next, 1.0f)) {
                    correction = (correction >= 0.0f ? 0.5f : -0.5f) * lifted;
                }
                base = lifted;
            }
        }
#endif
        outer_targets(f, base, correction, dt);
    } else {
        /* 全白(0x00)、全黑(0xFF)及多区域斑马线立即冻结外环 PD，锁定进入干扰前 20 ms 历史陀螺航向角。 */
        if (!f->abnormal) {
            f->abnormal = true;
            f->hold_heading_rad = heading_history_lookup(f, now_ms, f->odometry.heading_rad);
#if PRESET_ROUTE_ENABLED
            if (f->route.state == ROUTE_CLEARING && f->route.line_exit_confirmed && active_is_turn) {
                f->hold_heading_rad = f->route.line_exit_heading_rad;
            } else if (f->route.state == ROUTE_FOLLOW &&
                       (f->route.arc_just_exited || f->post_turn_aligning)) {
                f->hold_heading_rad = f->post_turn_heading_rad;
            }
#else
            f->pure_corner_searching = false;
#endif
            f->abnormal_origin_cm = f->odometry.distance_cm;
        }
#if !PRESET_ROUTE_ENABLED
        if (!f->gray_bus_healthy) {
            f->pure_corner_searching = false;
        } else if (!f->pure_corner_searching &&
                   obs.kind == GRAY_NONE &&
                   f->pure_corner_dir != 0 &&
                   (uint32_t)(now_ms - f->pure_corner_armed_ms) <= PURE_CORNER_MEMORY_MS &&
                   fabsf(f->odometry.distance_cm - f->pure_corner_armed_cm) <= PURE_CORNER_MEMORY_CM) {
            f->pure_corner_searching = true;
            f->pure_corner_start_ms = now_ms;
            f->pure_corner_start_cm = f->odometry.distance_cm;
            f->pure_corner_start_heading_rad = f->odometry.heading_rad;
            f->pure_corner_start_speed_cm_s = fastest_wheel(f);
            f->abnormal_origin_cm = f->odometry.distance_cm;
        }
#else
        f->pure_corner_searching = false;
#endif
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
        /* 实线与虚线合并时冻结位置环，按干净航向短时保速，恢复确认帧共用
         * 同一窗口。abnormal 保持置位，不刷新失线预算，不跟随宽带边缘。 */
        bool dash_bridge = keep_dir && f->route.state == ROUTE_FOLLOW &&
            f->state == LINE_TRACKING && f->heading_history_count &&
            (narrow || (obs.region_count == 1U && obs.white_count > GRAY_CENTER_CLEAR_MAX_WIDTH &&
                        obs.line_mask != GRAY_MASK_ACTIVE && (obs.line_mask & GRAY_CENTER_MASK))) &&
            (uint32_t)(now_ms - f->last_reliable_ms) <= DASH_BRIDGE_MS &&
            fabsf(f->odometry.distance_cm - f->abnormal_origin_cm) <= DASH_BRIDGE_CM;
        f->state = dash_bridge ? LINE_TRACKING : LINE_GAP_HOLD;
#else
        f->state = LINE_GAP_HOLD;
#endif
        /* S9 单独压线与真正无线不可区分。普通巡线保持原外轮目标，
         * 窄线恢复的确认帧也不额外限速。总线异常、急弯搜索仍走原策略。 */
        bool hold_speed = GRAY_MASK_DISABLED && f->gray_bus_healthy &&
                          (obs.kind == GRAY_NONE || narrow) && !f->pure_corner_searching;
        bool planned_speed = false;
#if PRESET_ROUTE_ENABLED
        planned_speed = route_is_stop_sprint(&f->route) || f->state == LINE_TRACKING ||
            (obs.kind == GRAY_NONE &&
             ((f->route.arc_just_exited && f->route.state == ROUTE_CLEARING) ||
              (f->route.state == ROUTE_CANDIDATE && step->action == STRAIGHT)));
        hold_speed = hold_speed && !planned_speed && f->route.state == ROUTE_FOLLOW;
#endif
        float base = base_speed;
        float gap_cap = 0.0f;
        if (hold_speed) {
            /* 在启动斜坡之后限速，避免逐帧重复乘启动比例。 */
            gap_cap = outer_target(f);
        } else if (!planned_speed) {
            base = fminf(base_speed, obs.kind == GRAY_NONE ? HOLD_SPEED_CM_S : AMBIGUOUS_SPEED_CM_S);
        }
        float cross_err_cm = 0.0f;
#if PRESET_ROUTE_ENABLED
        if (f->route.arc_just_exited && f->route.pose_mode && f->route.arc_anchor_valid &&
            ((f->route.state == ROUTE_CLEARING && f->route.line_exit_confirmed && active_is_turn) ||
             f->route.state == ROUTE_FOLLOW)) {
            float ref_h = (f->route.state == ROUTE_CLEARING)
                              ? f->route.line_exit_heading_rad
                              : f->post_turn_heading_rad;
#if GRAY_CHANNEL_COUNT == 16U
            /* 仅沿本次出弯的可靠偏差回线。相对出口轴限幅，不累加角度，
             * 不覆盖最后可靠时距。孤立的反侧观测只给较弱的转向提示。 */
            if (keep_dir && f->last_reliable_ms != f->route.last_arc_ms &&
                fabsf(f->reliable_position) > 1.0f) {
                float trim = DASH_GAP_RAD_PER_UNIT * f->reliable_position;
                f->hold_heading_rad = ref_h + limit_symmetric(trim, DASH_EXIT_MAX_RAD);
            } else if (keep_dir && dash_seeking && obs.region_count == 1U &&
                       obs.white_count >= 2U && obs.white_count <= GRAY_CENTER_CLEAR_MAX_WIDTH &&
                       obs.position * keep_dir < -JUNCTION_CENTER_LIMIT && dash_travel < 19.0f) {
                f->hold_heading_rad = ref_h + 0.04f * obs.position;
            } else
#endif
            {
                cross_err_cm = lateral_cross_err_cm(&f->route, ref_h,
                                                    f->route.arc_anchor_x_cm, f->route.arc_anchor_y_cm);
            }
        }
#endif
#if PRESET_ROUTE_ENABLED && GRAY_CHANNEL_COUNT == 16U
        if (keep_dir && f->gray_bus_healthy) {
            /* 刚扫过中心时会有约 0.23 rad 的回线角。短时失线也要收回这部分
             * 偏航，不把它当成接下来 30 cm 的直道航向。 */
            if (f->route.dash_ins_armed && !f->route.arc_just_exited) {
                float trim = f->reliable_position * keep_dir > JUNCTION_CENTER_LIMIT ?
                             DASH_GAP_RAD_PER_UNIT * f->reliable_position : 0;
                f->hold_heading_rad = f->route.line_exit_heading_rad +
                                      limit_symmetric(trim, DASH_EXIT_MAX_RAD);
            }
            bool tip = (obs.line_mask & (keep_dir < 0 ? 1U : 0x8000U)) && obs.white_count <= 5U;
            if (tip && (((!f->route.have_approach_center || obs.region_count == 2U) &&
                         dash_travel < DASH_TIP_WINDOW_CM) ||
                        f->reliable_position * keep_dir > JUNCTION_CENTER_LIMIT)) {
                f->hold_heading_rad = f->route.line_exit_heading_rad + keep_dir * DASH_EXIT_MAX_RAD;
                cross_err_cm = 0;
            } else if (dash_seeking && dash_fresh && dash_travel > 1.0f && dash_travel < 21.0f &&
                       step->angle_deg * keep_dir > 0 &&
                       (obs.kind == GRAY_NONE || (obs.position * keep_dir <= -4.1f && obs.white_count <= 2U))) {
                /* 到角后尚未捕获实线，只在短窗口内往另一侧扫回。 */
                f->hold_heading_rad = f->route.line_exit_heading_rad - keep_dir * DASH_EXIT_MAX_RAD;
                cross_err_cm = 0;
            }
        }
        /* 独立中心点或入口直线中间漏一路。只给有限方向提示，
         * 不续失线预算，不把它当成已确认实线或分叉。 */
        unsigned middle = obs.line_mask & GRAY_CENTER_MASK;
        if ((middle == 0x0100U || middle == 0x0080U) && f->route.state == ROUTE_FOLLOW &&
            (keep_dir || (fabsf(step->angle_deg) == 150.0f && obs.region_count == 2U))) {
            f->hold_heading_rad = f->route.line_exit_heading_rad + (middle == 0x0100U ? .10f : -.10f);
            cross_err_cm = 0;
        }
#endif
        float correction = 0.0f;
#if !PRESET_ROUTE_ENABLED
        if (f->pure_corner_searching) {
            float turned = f->odometry.heading_rad - f->pure_corner_start_heading_rad;
            float search_radius = steer_corner_search_radius(turned);
            float fwd_meas = 0.5f * (f->odometry.left_speed_cm_s + f->odometry.right_speed_cm_s);
            float search_yaw_cap = fminf(OUTER_MAX_YAW_RATE_RAD_S, 10.5f);
            float target_w_mag = fminf(
                search_yaw_cap,
                fmaxf(fwd_meas, PURE_CORNER_MIN_SPEED_CM_S) / search_radius);
            bool search_yaw_built =
                (float)f->pure_corner_dir * f->yaw_rate_rad_s >= 0.9f * target_w_mag;
            float outer_measured = fastest_wheel(f);
            float search_base_cap = search_yaw_built
                ? fminf(base, steer_friction_circle_speed(search_radius, PROFILE_LAT_ACCEL_CM_S2) * 1.35f)
                : fmaxf(base, fminf(outer_measured, f->pure_corner_start_speed_cm_s));
            base = fmaxf(PURE_CORNER_MIN_SPEED_CM_S,
                         fminf(search_base_cap,
                               steer_friction_outer_wheel_cap(f->yaw_rate_rad_s,
                                                              PROFILE_LAT_ACCEL_CM_S2)));
            float next = next_outer(f, base, dt);
            if (obs.kind == GRAY_VALID && !opposite_search_edge) {
                if (!compute_tracking_steering(f, obs.position, base, 0.5f * next, dt, &correction)) {
                    line_follow_stop(f, LINE_STOP_FAULT);
                    return;
                }
            } else {
                float omega_ref = (float)f->pure_corner_dir * target_w_mag;
                f->outer_omega_ref_rad_s = omega_ref;
                if (!steer_inner_update(&f->inner_yaw, omega_ref, f->yaw_rate_rad_s, fwd_meas,
                                        f->heading_source == HEADING_IMU, dt,
                                        0.5f * fmaxf(next, 1.0f), &correction)) {
                    line_follow_stop(f, LINE_STOP_FAULT);
                    return;
                }
            }
        } else
#endif
        if (!compute_heading_hold_steering(f, f->hold_heading_rad, cross_err_cm,
                                           base, dt, &correction)) {
            line_follow_stop(f, LINE_STOP_FAULT);
            return;
        }
        outer_targets(f, base, correction, dt);
        if (gap_cap > 0.0f) cap_wheel_targets(f, gap_cap);
    }
#if PRESET_ROUTE_ENABLED
    /* Apply approach/passage caps after every mixer, including GAP_HOLD's
     * additive heading correction. Scale both wheels to retain steering. */
    cap_wheel_targets(f, navigation_wheel_cap);
#if BLACKBOX_LOG_ENABLED
    if ((f->route.state == ROUTE_EXECUTING || f->route.state == ROUTE_CLEARING) &&
        (f->turn_trace.count == 0 || (uint32_t)(now_ms-f->turn_trace.last_ms) >= 20U)) {
        TurnTrace *trace = &f->turn_trace;
        trace->samples[trace->next] = (TurnTraceSample){
            .ms=now_ms, .distance_cm=f->odometry.distance_cm,
            .turn_rad=f->odometry.heading_rad-f->route.entry_heading,
            .position=obs.position, .left_target=f->left_target_cm_s,
            .right_target=f->right_target_cm_s, .left_speed=f->odometry.left_speed_cm_s,
            .right_speed=f->odometry.right_speed_cm_s, .mask=obs.line_mask,
            .kind=(uint8_t)obs.kind, .route_state=(uint8_t)f->route.state,
            .capturing=f->route.turn_capturing
        };
        trace->next=(uint8_t)((trace->next+1U)%TURN_TRACE_CAPACITY);
        if (trace->count<TURN_TRACE_CAPACITY) ++trace->count;
        trace->last_ms=now_ms;
    }
#endif
#endif
    if(f->state!=LINE_TRACKING ||
       fminf(f->odometry.left_speed_cm_s-f->left_target_cm_s,
             f->odometry.right_speed_cm_s-f->right_target_cm_s)<=REVERSE_BRAKE_MARGIN_CM_S)
        f->braking_reverse_active=false;
    if(f->braking_reverse_active)
        f->braking_reverse_ms+=(uint32_t)(dt*1000.0f+0.5f);
#if PRESET_ROUTE_ENABLED
    if((f->route.state==ROUTE_EXECUTING && route_uses_corner_arc(&f->route) && f->route.arc_active) ||
       f->route.arc_just_exited) {
        if(f->left_target_cm_s<f->odometry.left_speed_cm_s && f->speed.left.integral<0.0f)
            f->speed.left.integral=0.0f;
        if(f->right_target_cm_s<f->odometry.right_speed_cm_s && f->speed.right.integral<0.0f)
            f->speed.right.integral=0.0f;
    }
    float fast_measured=fastest_wheel(f);
    bool decel_engaged=arc_settle_decel ||
        (f->route.arc_just_exited && fast_measured>base_speed+2.0f) ||
        (planning_step->segment_length_cm>0.0f && planning_step->action!=STOP &&
         (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE ||
          (f->route.state==ROUTE_CLEARING && f->route.passing_junction)) &&
         envelope_cap<raw_cruise_speed-0.5f &&
         fast_measured+BRAKING_DECEL_ENGAGE_LEAD_CM_S>=envelope_cap);
#else
    bool decel_engaged=false;
#endif
#if PRESET_ROUTE_ENABLED
    f->speed.traction_accel_cm_s2 = 0.0f;
#else
    f->speed.traction_accel_cm_s2 = PROFILE_TRACTION_ACCEL_CM_S2;
#endif
    if (!speed_control_update_decel(&f->speed, f->left_target_cm_s, f->right_target_cm_s,
                              f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s,
                              dt,
#if PRESET_ROUTE_ENABLED
                              f->braking_reverse_active && f->state==LINE_TRACKING && narrow,
#else
                              false,
#endif
                              decel_engaged, &f->command)) line_follow_stop(f, LINE_STOP_ENCODER);
#if PRESET_ROUTE_ENABLED
#endif
#endif
}

void line_follow_update_heading(LineFollow *f, GrayObservation obs, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request,
                        bool imu_valid, float imu_heading_rad)
{
    /* 兼容旧夹具：false 表示“数据不可信”，沿用既有立即降级语义。 */
    line_follow_update_heading_sample(f,obs,counts,now_ms,dt,start_request,
        imu_valid ? HEADING_SAMPLE_OK : HEADING_SAMPLE_FAULT_DATA,imu_heading_rad);
}

void line_follow_update_heading_sample(LineFollow *f, GrayObservation obs, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request,
                        HeadingSample imu_sample, float imu_heading_rad)
{
#if PRESET_ROUTE_ENABLED && BLACKBOX_LOG_ENABLED
    LineState previous=f->state;
    RouteState before=f->route.state;
#endif
    line_follow_update_heading_impl(f,obs,counts,now_ms,dt,start_request,imu_sample,imu_heading_rad);
#if PRESET_ROUTE_ENABLED && BLACKBOX_LOG_ENABLED
    /* Include the stopping frame, then preserve evidence while stopped/idle.
     * START clears the ring only after the normal acceptance gates succeed. */
    if(previous==LINE_TRACKING || previous==LINE_GAP_HOLD || previous==LINE_JUNCTION ||
       f->state==LINE_TRACKING || f->state==LINE_GAP_HOLD || f->state==LINE_JUNCTION) {
        NavigationTrace *trace=&f->navigation_trace;
        trace->samples[trace->next]=(NavigationTraceSample){
            .ms=now_ms,.dt_s=dt,.heading_rad=f->odometry.heading_rad,
            .distance_cm=f->odometry.distance_cm,
            .left_speed_cm_s=f->odometry.left_speed_cm_s,.right_speed_cm_s=f->odometry.right_speed_cm_s,
            .route_index=(uint32_t)f->route.index,.junctions_seen=f->route.junctions_seen,
            .counts=counts,.raw_mask=obs.raw_mask,.line_mask=obs.line_mask,
            .prefilter_mask=obs.prefilter_mask,.observation=(uint8_t)obs.kind,
            .route_before=(uint8_t)before,.route_after=(uint8_t)f->route.state,
            .evidence=(uint8_t)f->route.candidate_kind,.sides=f->route.candidate_sides,
            .rejection=(uint8_t)f->route.candidate_reject,.heading_source=(uint8_t)f->heading_source,
            .candidate_samples=f->route.candidate_count,.stop_reason=(uint8_t)f->stop_reason
        };
        trace->next=(uint16_t)((trace->next+1U)%NAVIGATION_TRACE_CAPACITY);
        if(trace->count<NAVIGATION_TRACE_CAPACITY) ++trace->count;
    }
#endif
}

void line_follow_update(LineFollow *f, GrayObservation obs, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request)
{
    line_follow_update_heading(f, obs, counts, now_ms, dt, start_request, false, 0.0f);
}

static float clamp_esc_throttle(float throttle)
{
    float cap = (isfinite(ESC_MAX_THROTTLE) && ESC_MAX_THROTTLE > 0.0f)
                    ? fminf(ESC_HARD_LIMIT, ESC_MAX_THROTTLE)
                    : 0.0f;
    if (!isfinite(throttle) || throttle <= 0.0f) return 0.0f;
    return throttle >= cap ? cap : throttle;
}

float line_follow_recommended_esc_throttle(const LineFollow *f)
{
    if (!f || f->state == LINE_IDLE || f->state == LINE_STOPPED) return 0.0f;
    if (f->start_line_seeking) {
#if PRESET_ROUTE_ENABLED
        return clamp_esc_throttle(ESC_CRUISE_THROTTLE);
#else
        return clamp_esc_throttle(PROFILE_ESC_CRUISE_THROTTLE);
#endif
    }
#if PRESET_ROUTE_ENABLED
#if ESC_STOP_SPRINT_CUTOFF_ENABLED
    if (f->stop_sprint_esc_off && route_is_stop_sprint(&f->route))
        return 0.0f;
#endif
#if ESC_ENABLED
    /* 连续三段 KEEP 中，只有后两段的上一行也是 KEEP。 */
    size_t i = f->route.index;
    bool late_dash = i > 0 && i < f->route.count &&
                     f->route.steps[i].corner_arc_enabled == ROUTE_ARC_FROM_EXIT &&
                     f->route.steps[i - 1].corner_arc_enabled == ROUTE_ARC_FROM_EXIT;
    if (route_is_triangle_arc(&f->route) || late_dash)
        return clamp_esc_throttle(ESC_FAST_ARC_THROTTLE);
#endif
    if (f->route.state == ROUTE_BRAKING || f->braking_reverse_active)
        return clamp_esc_throttle(ESC_BRAKE_THROTTLE);
    if (f->route.state == ROUTE_EXECUTING || f->route.arc_active || f->route.arc_just_exited)
        return clamp_esc_throttle(ESC_CORNER_THROTTLE);
    /* 弯前重刹或临近角点提前增压，补偿无刷风扇转速建立时间；末段冲刺不触发。 */
    bool near_node = !route_is_stop_sprint(&f->route) &&
                     f->route.index < f->route.count &&
                     f->route.steps[f->route.index].segment_length_cm > 0.0f &&
                     (f->route.origin_cm + f->route.steps[f->route.index].segment_length_cm -
                      f->odometry.distance_cm) <= ESC_NEAR_NODE_LOOKAHEAD_CM;
    if ((f->braking_active && f->braking_required_cm_s2 > 150.0f) || near_node)
        return clamp_esc_throttle(fmaxf(ESC_BRAKE_THROTTLE, ESC_CORNER_THROTTLE));
#endif
    /* 纯巡线或普通弯道大偏差 / 高角速度时：切入 ESC_CORNER_THROTTLE 提升过弯抓地力。 */
    if ((f->state == LINE_TRACKING && !f->abnormal && fabsf(f->observation.position) >= 3.0f) ||
        fabsf(f->yaw_rate_rad_s) >= 2.5f)
#if PRESET_ROUTE_ENABLED
        return clamp_esc_throttle(ESC_CORNER_THROTTLE);
#else
        return clamp_esc_throttle(fmaxf(ESC_CORNER_THROTTLE, PROFILE_ESC_CRUISE_THROTTLE));
#endif
#if PRESET_ROUTE_ENABLED
    return clamp_esc_throttle(ESC_CRUISE_THROTTLE);
#else
    return clamp_esc_throttle(PROFILE_ESC_CRUISE_THROTTLE);
#endif
}
