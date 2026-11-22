#include "braking_planner.h"
#include "fast_math.h"
#include "line_follow.h"
#include "control_config.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

/**
 * @brief 判断停止原因是否属于必须复位才能解除的任务或编码器故障。
 */
#if ENCODER_CONTROL_ENABLED
static float wrap_angle_rad(float a)
{
    return atan2f(sinf(a), cosf(a));
}
#endif

#if PRESET_ROUTE_ENABLED
/* ROUTE owns gray loss across active maneuvers (including HEXAGON INS arc) and clearances. */
static bool route_owns_gray_loss(const RoutePlanner *p)
{
    return p->state==ROUTE_BRAKING || p->state==ROUTE_RECOVERING ||
        p->state==ROUTE_EXECUTING || p->state==ROUTE_CLEARING;
}

/* A front sensor may capture a perpendicular exit while the axle still yaws.
 * Only the adjacent non-target passage may borrow this bounded exit reference;
 * normal narrow-line steering continues to use position PID. */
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

void line_follow_acknowledge_tilt(LineFollow *f)
{
    if (f->state == LINE_STOPPED && f->stop_reason == LINE_STOP_TILT)
        f->stop_reason = LINE_STOP_NONE;
}

/* 速度自适应转向增益：高速直道按速度平滑降低离散灰度位置外环灵敏度，
 * 配合加强后的陀螺仪角速度内环阻尼（STRAIGHT_YAW_DAMPING），抑制轻量化车身高速画龙。 */
static float steer_speed_scale(float speed_cm_s)
{
    if (speed_cm_s <= STEER_SPEED_SCHED_REF_CM_S || STEER_SPEED_SCHED_REF_CM_S <= 1.0f)
        return 1.0f;
    float s = STEER_SPEED_SCHED_REF_CM_S / speed_cm_s;
    return s < STEER_SPEED_SCHED_MIN_GAIN ? STEER_SPEED_SCHED_MIN_GAIN : s;
}

/* 只记录请求结果，不排队、不放宽连续白线与故障门禁。 */
static bool start_allowed(LineFollow *f, bool stable)
{
    if (locked(f->stop_reason)) {
        f->start_result = LINE_START_REJECTED_FAULT;
        return false;
    }
    if (!stable) {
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
    pid_init(&f->pid, (PidConfig){POSITION_KP_CM_S, POSITION_KI_CM_S, POSITION_KD_CM_S,
                                  PID_INTEGRAL_LIMIT, PID_DERIVATIVE_TAU_S});
#else
    (void)calibration;
    pid_init(&f->pid, (PidConfig){OPEN_LOOP_POSITION_KP, OPEN_LOOP_POSITION_KI,
                                  OPEN_LOOP_POSITION_KD, PID_INTEGRAL_LIMIT, PID_DERIVATIVE_TAU_S});
#endif
}

/**
 * @brief 清空控制输出与 PID 历史，进入 STOPPED，并保留已锁定的故障原因。
 * 本函数仅更新软件状态，实际电机停车由调用者下发；非路径完成会取消待分派回调。
 */
void line_follow_stop(LineFollow *f, LineStopReason reason)
{
    if (!f->stop_snapshot.valid) {
        f->stop_snapshot = (LineStopSnapshot){
            .exit_recovery_active=f->exit_recovery_active,
            .exit_lateral_error_cm=f->exit_lateral_error_cm,
            .component_recovery_age_ms=f->route.component_recovery_used?
                (uint32_t)(f->sample_ms-f->route.component_recovery_ms):0U,
            .component_recovery_progress_cm=f->route.component_recovery_used?
                fabsf(f->odometry.distance_cm-f->route.component_recovery_cm):0.0f,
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
    f->state = LINE_STOPPED;
    if (!locked(f->stop_reason)) f->stop_reason = reason;
    f->command = (MotorCommand){0};
    f->left_target_cm_s = f->right_target_cm_s = f->base = f->correction = 0.0f;
    f->exit_accelerating = false;
    f->post_turn_aligning = false;
    f->post_turn_align_samples = 0;
    f->post_turn_heading_rad = 0.0f;
    f->held_pwm_correction = 0.0f;
    f->have_reliable = f->abnormal = false;
    f->valid_count = 0;
    f->single_line_count = 0;
    pid_reset(&f->pid);
#if ENCODER_CONTROL_ENABLED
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

/* 根据实际 dt 规划下一周期基础值；启动包络不阻塞采样，降速及停止不等待。 */
static float next_base(const LineFollow *f, float base, float rise, float dt)
{
    float fraction = fminf(1.0f, (f->startup_elapsed_s + dt) / STARTUP_RAMP_TIME_S);
    return fminf(base * fraction, f->base + rise * dt);
}

#if ENCODER_CONTROL_ENABLED
/* 完成低速离口后按对准状态决定提速斜率：未居中或航向有偏差时缓慢提速，
 * 同时满足居中且航向对齐后切回快速提速；START 保留原包络。 */
static float target_rise(const LineFollow *f)
{
#if PRESET_ROUTE_ENABLED && TURN_EXIT_ACCEL_ENABLED
    if (f->post_turn_aligning &&
        (f->route.state != ROUTE_CLEARING || f->route.passing_junction))
        return POST_TURN_SLOW_ACCEL_CM_S2;
    if (f->exit_accelerating && f->route.state != ROUTE_CLEARING)
        return TURN_EXIT_ACCEL_CM_S2;
#else
    (void)f;
#endif
    return TARGET_RISE_CM_S2;
}

#if PRESET_ROUTE_ENABLED
static float post_turn_expected_heading(const LineFollow *f, bool in_clearing)
{
    if (in_clearing) {
        size_t next_idx = f->route.lap_boundary ? 0U : f->route.index + 1U;
        if (f->route.pose_mode && f->route.pose_valid &&
            f->heading_source == HEADING_IMU &&
            next_idx < f->route.count &&
            f->route.steps[next_idx].segment_length_cm > 0.0f) {
            float px = next_idx > 0U ? f->route.waypoint_x_cm[next_idx - 1U]
                                     : f->route.start_x_cm;
            float py = next_idx > 0U ? f->route.waypoint_y_cm[next_idx - 1U]
                                     : f->route.start_y_cm;
            float dx = f->route.waypoint_x_cm[next_idx] - px;
            float dy = f->route.waypoint_y_cm[next_idx] - py;
            if (sqrtf(dx * dx + dy * dy) > 1e-3f)
                return atan2f(dy, dx) - f->route.start_heading_rad;
        }
        return f->post_turn_heading_rad;
    }
    if (f->route.pose_mode && f->route.pose_cross_valid &&
        f->heading_source == HEADING_IMU)
        return f->route.pose_seg_heading_rad;
    return f->post_turn_heading_rad;
}

static bool post_turn_line_centered(GrayObservation obs, bool dashed_row)
{
    return dashed_row ||
        (route_is_narrow_line(obs) &&
         obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
         !route_gray_shows_branch(obs) &&
         fabsf(obs.position) <= POST_TURN_CENTER_LIMIT);
}

static bool post_turn_frame_aligned(const LineFollow *f, GrayObservation obs,
                                    float ref_heading, bool dashed_row)
{
    bool heading_ok = fabsf(wrap_angle_rad(ref_heading - f->odometry.heading_rad)) <=
                          POST_TURN_ALIGNED_HEADING_RAD &&
                      fabsf(f->turn_yaw_rate_rad_s) <= POST_TURN_ALIGNED_YAW_RATE_RAD_S;
    return heading_ok && post_turn_line_centered(obs, dashed_row);
}
#endif

/**
 * @brief 在编码器模式混合左右目标速度，base/correction 单位均为 cm/s。
 * 按实际 dt 限制基础速度上升，并限制差值以保证两轮目标非负且不超上限。
 */
static void targets(LineFollow *f, float base, float correction, float dt)
{
    f->base = next_base(f, base, target_rise(f), dt);
    if (f->base >= base) f->exit_accelerating = false;
    f->startup_elapsed_s = fminf(STARTUP_RAMP_TIME_S, f->startup_elapsed_s + dt);
    if (!isfinite(correction)) correction = 0.0f;
    /* 逐轮 [0,MAX] 限幅：基准等于天花板时不再把差速钳成零，转向方向永远保留。 */
    f->left_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base + correction));
    f->right_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base - correction));
    f->correction = 0.5f * (f->left_target_cm_s - f->right_target_cm_s);
}

/* 正常巡线与非圆弧转弯保持外轮基准，内轮减速，满速仍有PID修正余量。 */
static float next_outer(const LineFollow *f, float outer, float dt)
{
    float previous=fmaxf(f->left_target_cm_s,f->right_target_cm_s);
    float fraction=fminf(1.0f,(f->startup_elapsed_s+dt)/STARTUP_RAMP_TIME_S);
    return fminf(WHEEL_TARGET_MAX_CM_S,fminf(outer*fraction,previous+target_rise(f)*dt));
}
static void outer_targets(LineFollow *f, float outer, float correction, float dt)
{
    float requested_outer = outer;
    outer=next_outer(f,outer,dt);
    if(f->state==LINE_TRACKING) {
        float measured=fmaxf(0.0f,fmaxf(f->odometry.left_speed_cm_s,
                                      f->odometry.right_speed_cm_s));
        outer=fminf(outer,measured+TRACKING_SPEED_LEAD_CM_S);
    }
    if (outer >= requested_outer) f->exit_accelerating = false;
    correction=fmaxf(-outer*.5f,fminf(outer*.5f,correction));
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
    f->base=.5f*(f->left_target_cm_s+f->right_target_cm_s);
    f->correction=.5f*(f->left_target_cm_s-f->right_target_cm_s);
    f->startup_elapsed_s=fminf(STARTUP_RAMP_TIME_S,f->startup_elapsed_s+dt);
}

#if PRESET_ROUTE_ENABLED
/* 转弯混合：外轮保持 outer（受表内 turn_speed 限制），内轮 = outer − 2|correction|。
 * correction=几何差速时内/外比恰为 (R−t/2)/(R+t/2)，与圆弧规划一致；
 * 航向修正可正向加强到内轮为零，不再被几何差速钳死（欠转打滑可补角）。 */
static void turn_targets(LineFollow *f, float outer, float correction, float dt)
{
    float requested = outer;
    outer = next_outer(f, outer, dt);
    if (outer >= requested) f->exit_accelerating = false;
    correction = fmaxf(-0.5f * outer, fminf(0.5f * outer, correction));
    float mean = outer - fabsf(correction);
    f->left_target_cm_s = mean + correction;
    f->right_target_cm_s = mean - correction;
    f->base = 0.5f * (f->left_target_cm_s + f->right_target_cm_s);
    f->correction = 0.5f * (f->left_target_cm_s - f->right_target_cm_s);
    f->startup_elapsed_s = fminf(STARTUP_RAMP_TIME_S, f->startup_elapsed_s + dt);
}
#endif

#if PRESET_ROUTE_ENABLED
/* STRAIGHT 按表速通过；满轮速时只钳外轮，仍允许内轮降速纠偏，避免航向半差被钳成零。 */
static void straight_targets(LineFollow *f, float base, float correction, float dt)
{
    targets(f, base, 0.0f, dt);
    f->left_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base + correction));
    f->right_target_cm_s = fmaxf(0.0f, fminf(WHEEL_TARGET_MAX_CM_S, f->base - correction));
    f->correction = 0.5f * (f->left_target_cm_s - f->right_target_cm_s);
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
    f->startup_elapsed_s = fminf(STARTUP_RAMP_TIME_S, f->startup_elapsed_s + dt);
    /* 满速基准保留转向余量：外轮维持基准，内轮降低两倍半差。
     * 交给 motor_mix 的均值随半差降低，避免基准 255 时差速被钳为零。 */
    bool keep_base = f->state == LINE_TRACKING ||
        (f->state == LINE_GAP_HOLD && f->observation.kind != GRAY_NONE);
    float limit = keep_base ?
        fminf(0.5f * f->base, OPEN_LOOP_CORRECTION_MAX_PWM) :
        fminf(f->base, MOTOR_PWM_LIMIT - f->base);
    correction = fmaxf(-limit, fminf(limit, correction));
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
    bool narrow = route_is_narrow_line(obs);
    if (!narrow) f->valid_count = 0;
    else if (f->valid_count < LINE_CONFIRM_SAMPLES) ++f->valid_count;
    if (route_is_narrow_line(obs)) {
        if (f->single_line_count < LINE_CONFIRM_SAMPLES) ++f->single_line_count;
    } else f->single_line_count = 0;
    bool stable = f->valid_count >= LINE_CONFIRM_SAMPLES;
    bool start_stable = f->single_line_count >= LINE_CONFIRM_SAMPLES;
    if (f->state == LINE_IDLE || f->state == LINE_STOPPED) {
        if (!start_request || !start_allowed(f, start_stable)) return;
        f->start_result = LINE_START_ACCEPTED;
        f->state = LINE_TRACKING;
        f->stop_reason = LINE_STOP_NONE;
        f->stop_snapshot = (LineStopSnapshot){0};
        f->base = 0.0f;
        f->startup_elapsed_s = 0.0f;
        f->braking_slew = (BrakingSlew){0};
        f->braking_active=false;
        pid_reset(&f->pid);
    }
    if ((LOST_LINE_STOP_ENABLED || PRESET_ROUTE_ENABLED) && f->abnormal &&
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
        if (!pid_update(&f->pid, obs.position, dt,
                        fminf(0.5f * next, OPEN_LOOP_CORRECTION_MAX_PWM), &correction)) {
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

/**
 * @brief 执行一个实际 dt 控制周期，更新巡线状态及最终 PWM 命令。
 * 编码器模式用 counts 更新里程和速度内环，仅开启路径时推进路口；PWM 模式忽略 counts。
 * 非法观测或时序进入故障停车；启动请求为一次性，超时判断先于恢复确认。
 */
/* Forward declaration: the controller body uses this before its definition. */
#if defined(__GNUC__)
#define LINE_FOLLOW_MAYBE_UNUSED __attribute__((unused))
#else
#define LINE_FOLLOW_MAYBE_UNUSED
#endif
static LINE_FOLLOW_MAYBE_UNUSED inline bool gray_plausible(LineFollow *f,GrayObservation obs);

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
    if (heading_primed) {
        float rate=(f->odometry.heading_rad-previous_heading)/dt;
        float alpha=dt/(JUNCTION_YAW_FILTER_TAU_S+dt);
        f->turn_yaw_rate_rad_s+=alpha*(rate-f->turn_yaw_rate_rad_s);
    }
    bool narrow = route_is_narrow_line(obs);
    if (narrow) {
        if (f->valid_count < LINE_CONFIRM_SAMPLES) ++f->valid_count;
    } else f->valid_count = 0;
    if (route_is_narrow_line(obs)) {
        if (f->single_line_count < LINE_CONFIRM_SAMPLES) ++f->single_line_count;
    } else f->single_line_count = 0;
    bool stable = f->valid_count >= LINE_CONFIRM_SAMPLES;
    bool start_stable = f->single_line_count >= LINE_CONFIRM_SAMPLES;
    if (f->state == LINE_IDLE || f->state == LINE_STOPPED) {
        if (!start_request || !start_allowed(f, start_stable)) return;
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
        route_start(&f->route, f->odometry.distance_cm, now_ms);
#endif
        f->auto_resume_count = f->auto_resume_last_ms = 0;
        f->auto_resume_snapshot = (LineStopSnapshot){0};
        f->straight_entry_aligned = f->straight_entry_handoff = (StraightEntrySnapshot){0};
        memset(f->turn_exit,0,sizeof(f->turn_exit));
        memset(&f->turn_trace,0,sizeof(f->turn_trace));
        memset(&f->navigation_trace,0,sizeof(f->navigation_trace));
        f->exit_anchor_valid=f->exit_recovery_active=false;
        f->exit_heading_pending=false;
        f->exit_lateral_error_cm=0;
        f->exit_accelerating=false;
        f->post_turn_aligning=false;
        f->post_turn_align_samples=0;
        f->post_turn_heading_rad=0.0f;
        f->start_result = LINE_START_ACCEPTED;
        f->state = LINE_TRACKING;
        f->stop_reason = LINE_STOP_NONE;
        f->stop_snapshot = (LineStopSnapshot){0};
        f->last_reliable_ms = now_ms;
        f->have_reliable = true;
        f->abnormal = false;
        f->component_cross_latched=false;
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
        pid_reset(&f->pid);
        speed_control_reset(&f->speed);
    }
    /* Printed component graphics (hollow resistors, transistor V, battery
     * plates) must be crossable. Latch the crossing window as soon as the
     * component signature appears; while latched, hold-and-cross is allowed
     * for a bounded distance/time. A real line loss or an unrelated ambiguity
     * that was never preceded by a component signature keeps 400 ms / 8 cm. */
    if(!f->abnormal) f->component_cross_latched=false;
    else if(!f->component_cross_latched && gray_is_component_pattern(obs)) {
        f->component_cross_latched=true;
        f->component_cross_ms=now_ms;
        f->component_cross_cm=f->odometry.distance_cm;
    }
    bool component_crossing=f->abnormal && f->component_cross_latched &&
        (uint32_t)(now_ms-f->component_cross_ms)<COMPONENT_CROSS_MS &&
        fabsf(f->odometry.distance_cm-f->component_cross_cm)<COMPONENT_CROSS_MAX_CM;
    /* Pose mode: a printed component hides the wire for up to ~10 cm along the
     * segment and the pose says the car is still on it, so reuse the bounded
     * component-crossing window instead of the plain 400 ms / 8 cm cut. */
#if PRESET_ROUTE_ENABLED
    bool bar_hold_loss=f->route.bar_hold_state!=ROUTE_BAR_HOLD_NONE &&
        f->route.bar_hold_index==f->route.index;
#else
    bool bar_hold_loss=false;
#endif
    bool pose_bounded_loss=(f->route.pose_mode || bar_hold_loss) &&
        (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE);
    /* 虚线行（用户 2026-11-12 实车）：24 cm 前伸杆常正好落在短划之间的空白上，
     * 那是虚线本身的结构，不是丢线。虚线行（含进入它的那一弯）按位姿航向
     * 直行，短划和空白都不接管位置 PID，直到末端路口授权转弯。 */
    bool dashed_hold=PRESET_ROUTE_ENABLED && route_dashed_hold(&f->route);
    bool after_hexagon=PRESET_ROUTE_ENABLED && f->route.pose_mode &&
        f->route.index>0 && f->route.steps[f->route.index-1].action==HEXAGON &&
        (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE);
    uint32_t lost_ms=dashed_hold?DASHED_HOLD_LOSS_MS:
        (pose_bounded_loss?POSE_BOUNDED_LOSS_MS:INTERFERENCE_TIMEOUT_MS);
    float lost_cm=dashed_hold?DASHED_HOLD_LOSS_CM:
        (pose_bounded_loss?POSE_BOUNDED_LOSS_CM:INTERFERENCE_MAX_DISTANCE_CM);
    if(dashed_hold || after_hexagon) {
        /* 虚线整行或环岛出环直行段允许覆盖本行段距并留有余量，避免未到下一路口即按 30 cm 判丢线。 */
        float row_len=f->route.index<f->route.count
            ?f->route.steps[f->route.index].segment_length_cm:0.0f;
        float extra=dashed_hold?DASHED_HOLD_EXTRA_CM:10.0f;
        lost_cm=fmaxf(lost_cm,row_len+ROUTE_WAYPOINT_MARGIN_CM+extra);
        uint32_t row_ms=(uint32_t)((lost_cm/10.0f)*1000.0f);
        if(row_ms>lost_ms) lost_ms=row_ms;
    }
    bool gray_loss_expired=(LOST_LINE_STOP_ENABLED || PRESET_ROUTE_ENABLED) && f->abnormal &&
        !component_crossing &&
        ((uint32_t)(now_ms-f->last_reliable_ms)>=lost_ms ||
         fabsf(f->odometry.distance_cm-f->abnormal_origin_cm)>=lost_cm);
#if !PRESET_ROUTE_ENABLED
    if(gray_loss_expired) {line_follow_stop(f,LINE_STOP_LOST);return;}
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
        !f->route.passing_junction && route_current_action(&f->route)!=STRAIGHT;
    float previous_turn=(f->odometry.heading_rad-f->route.entry_heading)*
        (route_current_action(&f->route)==LEFT?-1.0f:1.0f);
    if(previous_route==ROUTE_CLEARING && previous_index<2 && f->turn_exit[previous_index].valid)
        f->turn_exit[previous_index].minimum_turn_rad=fminf(
            f->turn_exit[previous_index].minimum_turn_rad,previous_turn);
    route_set_speed(&f->route, f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s);
    /* Odometry frame -> track frame. The odometry origin is the START point in
     * the car's initial heading (x forward, y right); the planner's anchored
     * start pose places it in track coordinates (production: P headong north). */
    {
        float start_h=f->route.start_heading_rad;
        float cos_h=cosf(start_h),sin_h=sinf(start_h);
        float axle_x=f->route.start_x_cm+f->odometry.x_cm*cos_h-f->odometry.y_cm*sin_h;
        float axle_y=f->route.start_y_cm+f->odometry.x_cm*sin_h+f->odometry.y_cm*cos_h;
        route_update_pose(&f->route, obs, f->odometry.distance_cm, f->odometry.heading_rad, now_ms,
                          axle_x, axle_y);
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
    if(previous_route==ROUTE_EXECUTING && f->route.state==ROUTE_CLEARING &&
       !f->route.passing_junction && route_current_action(&f->route)!=STRAIGHT) {
        f->post_turn_heading_rad=
            (f->route.steps[previous_index].action==HEXAGON ||
             (f->route.steps[previous_index].corner_arc_enabled && f->route.line_exit_confirmed))
                ? f->route.line_exit_heading_rad : previous_exit_axis;
        f->post_turn_align_samples=0;
        f->post_turn_aligning=false;
        f->exit_accelerating=false;
    }
    if(f->route.state==ROUTE_CLEARING && !f->route.passing_junction &&
       route_current_action(&f->route)!=STRAIGHT) {
        size_t next_idx=f->route.lap_boundary?0U:f->route.index+1U;
        bool next_dashed=next_idx<f->route.count &&
            route_scenario_dashed_row(&f->route.steps[next_idx]);
        float ref_h=post_turn_expected_heading(f,true);
        if(post_turn_frame_aligned(f,obs,ref_h,next_dashed)) {
            if(f->post_turn_align_samples<LINE_CONFIRM_SAMPLES)
                ++f->post_turn_align_samples;
        } else {
            f->post_turn_align_samples=0;
        }
    } else if(completing_turn && f->route.index!=previous_index &&
              f->route.state!=ROUTE_EXECUTING && f->route.state!=ROUTE_BRAKING &&
              f->route.state!=ROUTE_RECOVERING && f->route.state!=ROUTE_FAILED &&
              f->route.state!=ROUTE_FINISHED) {
        if(f->exit_heading_pending && f->route.pose_mode &&
           f->route.pose_cross_valid && f->heading_source==HEADING_IMU)
            f->exit_heading_rad=f->odometry.heading_rad+
                wrap_angle_rad(f->route.pose_seg_heading_rad-f->odometry.heading_rad);
        if(f->route.state==ROUTE_FOLLOW &&
           !route_bar_hold_active(&f->route,f->odometry.distance_cm)) {
            bool cur_dashed=route_scenario_dashed_row(&f->route.steps[f->route.index]);
            float ref_h=post_turn_expected_heading(f,false);
            if(post_turn_frame_aligned(f,obs,ref_h,cur_dashed)) {
                if(f->post_turn_align_samples<LINE_CONFIRM_SAMPLES)
                    ++f->post_turn_align_samples;
            } else {
                f->post_turn_align_samples=0;
            }
        } else {
            f->post_turn_align_samples=0;
        }
#if TURN_EXIT_ACCEL_ENABLED
        if(f->post_turn_align_samples>=LINE_CONFIRM_SAMPLES) {
            f->post_turn_aligning=false;
            f->route.post_turn_slow=false;
            f->route.arc_just_exited=false;
            f->exit_accelerating=true;
        } else {
            f->post_turn_aligning=true;
            f->exit_accelerating=false;
        }
#else
        f->post_turn_aligning=false;
        f->exit_accelerating=false;
#endif
    } else if(f->post_turn_aligning) {
        if(f->route.state==ROUTE_FOLLOW &&
           !route_bar_hold_active(&f->route,f->odometry.distance_cm) &&
           !f->component_cross_latched) {
            bool cur_dashed=route_scenario_dashed_row(&f->route.steps[f->route.index]);
            float ref_h=post_turn_expected_heading(f,false);
            if(post_turn_frame_aligned(f,obs,ref_h,cur_dashed)) {
                if(f->post_turn_align_samples<LINE_CONFIRM_SAMPLES)
                    ++f->post_turn_align_samples;
                if(f->post_turn_align_samples>=LINE_CONFIRM_SAMPLES) {
                    f->post_turn_aligning=false;
                    f->route.post_turn_slow=false;
                    f->route.arc_just_exited=false;
                    f->exit_accelerating=TURN_EXIT_ACCEL_ENABLED;
                }
            } else {
                f->post_turn_align_samples=0;
            }
        } else {
            f->post_turn_align_samples=0;
        }
    }
    if((f->route.state==ROUTE_EXECUTING && !f->route.passing_junction) ||
       f->route.state==ROUTE_BRAKING || f->route.state==ROUTE_RECOVERING) {
        f->post_turn_aligning=false;
        f->post_turn_align_samples=0;
    }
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
    f->exit_recovery_active=f->route.component_recovery_active;
    if(previous_route!=ROUTE_EXECUTING && f->route.state==ROUTE_EXECUTING) {
        f->exit_anchor_valid=false;
        f->exit_lateral_error_cm=0;
    }
    if(!f->exit_anchor_valid && (f->route.state==ROUTE_EXECUTING || f->route.state==ROUTE_CLEARING) &&
       !route_uses_corner_arc(&f->route) && f->route.steps[f->route.index].action!=CUSTOM_TURN &&
       f->route.steps[f->route.index].action!=HEXAGON &&
       f->route.capture_line_seen && narrow && fabsf(obs.position)<=JUNCTION_CENTER_LIMIT) {
        f->exit_anchor_valid=true;
        f->exit_anchor_x_cm=f->odometry.sensor_x_cm;
        f->exit_anchor_y_cm=f->odometry.sensor_y_cm;
        f->exit_axis_rad=f->route.entry_heading+route_turn_target_rad(&f->route);
    }
    if(previous_route!=ROUTE_EXECUTING && f->route.state==ROUTE_EXECUTING && f->route.index<2)
        f->turn_exit[f->route.index]=(TurnExitDiagnostics){0};
    if(previous_index<2 && previous_route==ROUTE_EXECUTING && f->route.state==ROUTE_CLEARING) {
        TurnExitDiagnostics *record=&f->turn_exit[previous_index];
        record->valid=true;
        record->line_confirmed_exit=f->route.line_confirmed_exit_used;
        record->clearing_ms=now_ms;
        record->clearing_turn_rad=record->minimum_turn_rad=previous_turn;
        record->clearing_mask=obs.line_mask;
    }
    if(previous_index<2 && previous_route==ROUTE_CLEARING && f->route.index!=previous_index &&
       f->turn_exit[previous_index].valid) {
        f->turn_exit[previous_index].handed_off=true;
        f->turn_exit[previous_index].handoff_ms=now_ms;
        f->turn_exit[previous_index].handoff_turn_rad=previous_turn;
        f->turn_exit[previous_index].handoff_mask=obs.line_mask;
    }
    if (f->route.state == ROUTE_FAILED &&
        !route_recover_navigation(&f->route,f->odometry.distance_cm,f->odometry.heading_rad,now_ms)) {
        line_follow_stop(f, LINE_STOP_ROUTE); return;
    }
    if(f->route.state==ROUTE_RECOVERING && previous_route!=ROUTE_RECOVERING) {
        pid_reset(&f->pid);f->abnormal=false;f->exit_heading_pending=false;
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
    RouteStep step = f->route.steps[f->route.index];
    float entry_speed_limit = route_entry_speed_limit(&f->route);
    float raw_cruise_speed = route_cruise_speed(&f->route);
    float base_speed = raw_cruise_speed;
    RouteStep planning_step=f->route.steps[route_planning_index(&f->route)];
    float planning_origin=route_planning_origin(&f->route);
    float planning_entry_speed=route_planning_entry_speed_limit(&f->route);
    float navigation_wheel_cap=WHEEL_TARGET_MAX_CM_S;
    bool fast_straight = step.junction_count >= ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS;
    float envelope_cap = raw_cruise_speed;
    /* No unconditional slow-down before known nodes. Distance-envelope
     * planning decelerates from measured speed; the node's 16 cm/s gate
     * prevents a turn until actually reached. */
    /* A graphic cannot authorize segment-speed blind passage on <3-junction rows.
     * On >=3-junction fast straights, intermediate components and passed junctions
     * keep segment cruise without dropping to COMPONENT_RECOVERY_SPEED_CM_S. */
    bool on_dashed_row=route_scenario_dashed_row(&f->route.steps[f->route.index]);
    bool entering_dashed=f->route.state==ROUTE_CLEARING &&
        route_entering_dashed_row(&f->route);
    bool passing_without_exit=!fast_straight && !on_dashed_row && ((f->route.passing_junction &&
        f->route.state==ROUTE_CLEARING &&
        (f->route.component_recovery_active || !stable ||
         !route_is_clear_line(&f->route,obs) || f->route.exit_count<LINE_CONFIRM_SAMPLES)) ||
        (f->route.state==ROUTE_CANDIDATE &&
         !route_target_ready(&f->route,f->odometry.distance_cm,true) &&
         (!narrow || fabsf(obs.position)>JUNCTION_CENTER_LIMIT)));
    if(passing_without_exit) {
        base_speed=fminf(base_speed,COMPONENT_RECOVERY_SPEED_CM_S);
        navigation_wheel_cap=fminf(navigation_wheel_cap,COMPONENT_RECOVERY_SPEED_CM_S);
    }
    /* Segment length selects cruise speed; every known length needs the same
     * entry-speed envelope, including short segments and clearance previews. */
    if (TURN_APPROACH_SLOWDOWN_ENABLED && planning_step.segment_length_cm>0 &&
        f->route.final_segment_active && (f->route.state==ROUTE_FOLLOW ||
        f->route.state==ROUTE_CANDIDATE || f->route.state==ROUTE_CLEARING)) {
        if(!f->braking_active || f->braking_origin_cm!=planning_origin) {
            f->braking_slew=(BrakingSlew){fmaxf(f->left_target_cm_s,f->right_target_cm_s),0};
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
        /* Generated lengths describe junction geometry. Account for the front
         * probe and the previous turn's axle advance once, identically in TS. */
        float exit_advance=route_planning_index(&f->route)>0?WHEEL_TRACK_CM:0;
        float target_distance=fmaxf(0,planning_step.segment_length_cm-
            GRAY_FORWARD_OFFSET_CM-exit_advance);
        BrakingPlan plan = braking_plan(base_speed, fminf(base_speed,planning_entry_speed),
            target_distance, f->odometry.distance_cm-planning_origin,
            fmaxf(fabsf(f->odometry.left_speed_cm_s),fabsf(f->odometry.right_speed_cm_s)),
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
            /* Distance is an arming threshold, not a physical stopping boundary.
             * Keep braking toward the entry cap; the next real junction still
             * requires measured entry-speed readiness before any turn. */
            f->route.navigation_warning=ROUTE_FAILURE_BRAKE_DISTANCE;
        }
#if BRAKING_REVERSE_HARDWARE_CONFIRMED && MOTOR_REVERSE_BRAKE_ENABLED
        if(decision.reverse_needed && !decision.distance_exhausted && narrow && stable &&
           step.cruise_speed>=REVERSE_BRAKE_MIN_CRUISE_CM_S &&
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
    if (f->route.search_pending && planning_step.segment_length_cm>0) {
        base_speed=fminf(base_speed,planning_entry_speed);
        envelope_cap=fminf(envelope_cap,planning_entry_speed);
    }
    /* Pose mode: keep exit speed until the outgoing line is re-centred, and
     * pre-slow before the known corner so the brake phase does not eat the
     * pivot approach distance. The window grows with v^2/(2*a_safe). */
    if(f->route.pose_mode) {
        /* 滚动转弯出弯后保持圆弧轮速：从 70 降到 20 的不对称减速会在圆弧
         * 自身回落之外再多转几度，而出弯切点本来就在出弯线上。 */
        bool rolled_corner=route_uses_corner_arc(&f->route) || f->route.arc_just_exited;
        /* 出弯低速保持“直到出口线连续居中+航向对齐”的证据条件在 route.c 与
         * post_turn_aligning 中共同维护；TURN_EXIT_ACCEL_ENABLED=1 时未对准
         * 期间放开到 POST_TURN_UNALIGNED_SPEED_CM_S 并按 POST_TURN_SLOW_ACCEL_CM_S2
         * 缓慢提速，旧开关关闭时保留 20 cm/s 封顶。 */
#if !TURN_EXIT_ACCEL_ENABLED
        if(f->route.post_turn_slow && !rolled_corner && !f->route.passing_junction)
            base_speed=fminf(base_speed,fminf(step.turn_speed,JUNCTION_EXIT_SPEED_CM_S));
#else
        (void)rolled_corner;
#endif
        /* 连续弯前减速包络：剩余 d 上只要求 v ≤ sqrt(vt²+2·a_safe·d)，不再
         * “一进窗口就把目标压到 vt 并保持”。d 用灰度杆到 waypoint 的距离：
         * 路由正是杆压到 waypoint 时切段/起转，所以它就是到弯还剩多远。
         * a_safe 已按实车 0.8×min 标定，这里只是把同一减速度用满，不再在弯前
         * 几十厘米匀速爬行；最后 BRAKING_ENVELOPE_MARGIN_CM 内仍硬压到 vt，
         * 保证实测轮速有滞后/超调时 entry_speed_ready() 仍能过门。 */
        if(isfinite(f->route.pose_gap_bar_cm)) {
            float envelope_travel=fmaxf(0.0f,f->route.pose_gap_bar_cm-
                BRAKING_ENVELOPE_MARGIN_CM);
            float envelope=sqrtf(entry_speed_limit*entry_speed_limit+
                2.0f*BRAKING_SAFE_DECEL_CM_S2*envelope_travel);
            base_speed=fminf(base_speed,envelope);
            if(envelope_travel<=0.0f) envelope=fminf(envelope,entry_speed_limit);
            if(f->route.index==route_planning_index(&f->route))
                envelope_cap=fminf(envelope_cap,envelope);
            if(envelope_travel<=0.0f) base_speed=fminf(base_speed,entry_speed_limit);
        }
    }
#if TURN_EXIT_ACCEL_ENABLED
    {
        bool rolled_corner=route_uses_corner_arc(&f->route) || f->route.arc_just_exited;
        if(f->post_turn_aligning &&
           (f->route.state!=ROUTE_CLEARING || f->route.passing_junction)) {
            float arc_cap=(f->route.arc_just_exited && f->route.arc_exit_speed_cm_s>0.0f)
                ? f->route.arc_exit_speed_cm_s
                : fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S);
            float unaligned_cap=rolled_corner
                ? fmaxf(POST_TURN_UNALIGNED_SPEED_CM_S,arc_cap)
                : POST_TURN_UNALIGNED_SPEED_CM_S;
            base_speed=fminf(base_speed,unaligned_cap);
        }
    }
#endif
    /* Exit handoff stays slow even while previewing the next distance envelope;
     * a rolling corner or INS entry into the dashed straight keeps turn_speed instead. */
    if(f->route.state==ROUTE_CLEARING && route_current_action(&f->route)!=STRAIGHT)
        base_speed=fminf(base_speed,(route_uses_corner_arc(&f->route)||f->route.arc_just_exited||entering_dashed)
            ? fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S)
            : fminf(step.turn_speed,JUNCTION_EXIT_SPEED_CM_S));
    if (f->route.state==ROUTE_CANDIDATE &&
        route_target_ready(&f->route,f->odometry.distance_cm,true))
        base_speed=fminf(base_speed,entry_speed_limit);
    if (f->route.state == ROUTE_BRAKING) {
        /* A confirmed node transferred loss ownership to the bounded entry
         * phase (zero targets, time/distance/yaw guards). Do not let a stale
         * CANDIDATE ambiguity preempt its abort into navigation recovery. */
        f->abnormal=false;
        pid_reset(&f->pid);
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
#if PRESET_ROUTE_ENABLED
    bool arc_settle_decel = false;
    /* Keep the outgoing axis through entry clearance and the whole dashed row.
     * FOLLOW-only suppression leaves clearance/candidate fallbacks free to steer
     * at dash edges, and cross-track pursuit bends an otherwise straight hold. */
    bool dashed_straight=entering_dashed || (on_dashed_row &&
        (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE ||
         (f->route.state==ROUTE_CLEARING && f->route.passing_junction)));
    if(dashed_straight) {
        f->state=LINE_GAP_HOLD;pid_reset(&f->pid);
        if(!f->abnormal) {
            f->abnormal=true;f->abnormal_origin_cm=f->odometry.distance_cm;
        }
        float heading=entering_dashed
            ?route_turn_exit_heading_rad(&f->route)
            :f->route.pose_seg_heading_rad;
        float correction=HEADING_KP_CM_S_PER_RAD*atan2f(
            sinf(heading-f->odometry.heading_rad),cosf(heading-f->odometry.heading_rad))-
            JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
        straight_targets(f,base_speed,correction,dt);
    } else if(route_bar_hold_active(&f->route,f->odometry.distance_cm)) {
        /* A transistor stroke must not regain the position PID merely because
         * a non-target node cleared after 2 cm or its candidate was cancelled.
         * On >=3-junction fast straights, mid-row pass/side bar holds freeze
         * steering without dropping cruise speed to step.turn_speed. */
        f->state=LINE_JUNCTION;pid_reset(&f->pid);
        if(!f->abnormal) {
            f->abnormal=true;f->abnormal_origin_cm=f->odometry.distance_cm;
        }
        bool cap_to_turn=f->route.state==ROUTE_EXECUTING ||
            route_bar_hold_caps_speed(&f->route,f->odometry.distance_cm);
        float cap=f->route.state==ROUTE_EXECUTING
            ? fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S)
            : (cap_to_turn ? fminf(base_speed,step.turn_speed) : base_speed);
        float correction=HEADING_KP_CM_S_PER_RAD*
            wrap_angle_rad(f->route.bar_hold_heading_rad-f->odometry.heading_rad)-
            JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
        straight_targets(f,cap,correction,dt);
        float peak=fmaxf(f->left_target_cm_s,f->right_target_cm_s);
        if(peak>cap) {
            float scale=cap/peak;
            f->left_target_cm_s*=scale;f->right_target_cm_s*=scale;
            f->base=.5f*(f->left_target_cm_s+f->right_target_cm_s);
            f->correction=.5f*(f->left_target_cm_s-f->right_target_cm_s);
        }
    } else if(f->route.pose_mode && f->route.pose_cross_valid &&
       f->route.state==ROUTE_FOLLOW) {
        /* 2026-11-08 现场修复：直行段的横向纠偏必须由灰度位置 PID 主导。
         * 旧实现把“位姿线段”当成控制对象，灰度仅以 POSE_GRAY_TRIM=25% 的权重
         * 微调横偏——position=3 只能产生约 0.16 cm/s 的轮速半差，等于不纠偏；
         * 车按 IMU 航向直行，线一弯或位姿一漂就整段走偏，最后丢线进 GAP_HOLD
         * 原地打转（现场 route_index=0、pose_cross≈-16.5 cm、mask=0x04）。
         * 现在：灰度可见（单条窄线）→ 正常位置 PID 转向；位姿/航向只在灰度
         * 不可用（丢线、宽线/多区域、印刷图形）时保持线段方向与横偏回线。
         * 陀螺仪只做横摆阻尼抑制抖动，不再作为直行转向指令。 */
        bool trusted=gray_plausible(f,obs);
        /* 2026-11-10 实车（方案 4 第 11 行）：x345 南下穿过环岛右侧顶点时，24 cm 前伸
         * 杆同时压住主线与环岛斜边，滤波后是“单区域但带中心+侧支”（现场 0x70、
         * position=+3）。旧实现把它当窄线交给位置 PID，单区域质心偏向支路一侧，车被
         * 带进环岛，之后位姿/路径对不上并丢线。分支并入时航向不该由灰度决定：保持
         * 本行线段方向（含横偏回线），等支路离开杆后再交回位置 PID。它是结构而不是
         * 丢线，因此不启动丢线窗口。 */
        bool branch=route_gray_shows_branch(obs);
        /* 虚线行（用户 2026-11-12）：短划不是可靠的控制目标，进入虚线后保持位姿
         * 航向直行，等末端整排实线（>=DASHED_NODE_MIN_WHITE 路）确认路口。 */
        bool usable=trusted && narrow && !branch && !dashed_hold;
        if(usable) {
            if(stable) {
                f->have_reliable=true;f->last_reliable_ms=now_ms;
                f->reliable_position=obs.position;
            }
            if(f->abnormal) {
                pid_reset(&f->pid);
                if(!(fast_straight && f->odometry.left_speed_cm_s>20.0f &&
                     f->odometry.right_speed_cm_s>20.0f))
                    speed_control_reset(&f->speed);
            }
            f->abnormal=false;
        } else if(!f->abnormal &&
                  (obs.line_mask==0U || fabsf(f->route.pose_cross_cm)>ROUTE_WAYPOINT_GATE_CM)) {
            /* The pose itself says the car is off the segment: from here the
             * grey loss is real, so arm the bounded loss window instead of
             * trusting the path follower.
             * A completely blank bar must arm the window on its own: a pose
             * can still believe it is on the segment (or its cross-track can
             * be invalid), and without this the car would hold heading at
             * cruise indefinitely with no line under the sensor. */
            f->abnormal=true;f->abnormal_origin_cm=f->odometry.distance_cm;
        }
        if(usable) {
            float base=base_speed*(1.0f-POSITION_CURVE_SLOWDOWN*fabsf(obs.position)/7.0f);
            float next=next_outer(f,base,dt);
            float correction;
            if(!pid_update(&f->pid,obs.position,dt,.5f*next,&correction)) {
                line_follow_stop(f,LINE_STOP_FAULT);return;
            }
            /* 速度自适应调度 + 陀螺仪角速度阻尼内环：高速柔和离散灰度跳变，强化角速度阻尼稳直道。 */
            correction *= steer_speed_scale(fmaxf(base, fmaxf(f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s)));
            correction -= (f->route.arc_just_exited || f->route.state == ROUTE_CLEARING)
                ? CORNER_ARC_EXIT_DAMPING * f->turn_yaw_rate_rad_s
                : STRAIGHT_YAW_DAMPING * f->turn_yaw_rate_rad_s;
            f->state=LINE_TRACKING;
            outer_targets(f,base,correction,dt);
        } else {
            /* 灰度不可用：按本段航向保持直行（不用全局 waypoint 链的 pose_cross_cm，
             * 避免长距离累积/门禁校准偏移在过电阻或短丢线时把车拉偏主线）。 */
            float corr=HEADING_KP_CM_S_PER_RAD*atan2f(
                sinf(f->route.pose_seg_heading_rad-f->odometry.heading_rad),
                cosf(f->route.pose_seg_heading_rad-f->odometry.heading_rad));
            /* 滚动转弯刚交出时差速仍在回落，按实测横摆角速度抑制漂移。 */
            corr-=(f->route.arc_just_exited || f->route.state==ROUTE_CLEARING)
                ?CORNER_ARC_EXIT_DAMPING*f->turn_yaw_rate_rad_s
                :STRAIGHT_YAW_DAMPING*f->turn_yaw_rate_rad_s;
            float cap=.5f*fmaxf(base_speed,1.0f);
            corr=fmaxf(-cap,fminf(cap,corr));
            f->state=LINE_GAP_HOLD;
            pid_reset(&f->pid);
            outer_targets(f,base_speed,corr,dt);
        }
    } else if(f->route.state==ROUTE_CANDIDATE &&
       !route_target_ready(&f->route,f->odometry.distance_cm,true)) {
        /* Intermediate graphics are nodes to pass, not a reason to slow down.
         * Candidate and clearance deadlines still bound missing exit evidence. */
        f->state=LINE_JUNCTION;f->abnormal=false;pid_reset(&f->pid);
        outer_targets(f,base_speed,HEADING_KP_CM_S_PER_RAD*
            wrap_angle_rad(passage_heading(f,f->route.entry_heading)-f->odometry.heading_rad),dt);
    } else if(f->route.state==ROUTE_RECOVERING) {
        f->state=LINE_JUNCTION;f->abnormal=false;
        if(narrow && stable) {
            float correction;
            if(!pid_update(&f->pid,obs.position,dt,NAVIGATION_RECOVERY_SPEED_CM_S*.5f,&correction)) {
                line_follow_stop(f,LINE_STOP_FAULT);return;
            }
            outer_targets(f,NAVIGATION_RECOVERY_SPEED_CM_S,correction,dt);
        } else {
            pid_reset(&f->pid);
            outer_targets(f,NAVIGATION_RECOVERY_SPEED_CM_S,
                HEADING_KP_CM_S_PER_RAD*wrap_angle_rad(f->route.entry_heading-f->odometry.heading_rad)-
                    JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s,dt);
        }
    } else if(f->route.turn_exit_search) {
        f->state=LINE_JUNCTION;f->abnormal=false;f->exit_accelerating=false;
        pid_reset(&f->pid);
        float cap=fminf(step.turn_speed,JUNCTION_EXIT_SEARCH_SPEED_CM_S);
        float correction=HEADING_KP_CM_S_PER_RAD*
            wrap_angle_rad(f->route.entry_heading+route_turn_target_rad(&f->route)-f->odometry.heading_rad)-
            JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
        /* Grey edges cannot steer this search; cap both wheels after mixing. */
        straight_targets(f,cap,correction,dt);
        float peak=fmaxf(f->left_target_cm_s,f->right_target_cm_s);
        if(peak>cap) {
            float scale=cap/peak;
            f->left_target_cm_s*=scale;f->right_target_cm_s*=scale;
            f->base=.5f*(f->left_target_cm_s+f->right_target_cm_s);
            f->correction=.5f*(f->left_target_cm_s-f->right_target_cm_s);
        }
    } else if(f->route.component_recovery_active) {
        f->state=LINE_JUNCTION;f->abnormal=false;f->exit_accelerating=false;
        pid_reset(&f->pid);
        outer_targets(f,f->route.passing_junction?base_speed:fminf(step.turn_speed,COMPONENT_RECOVERY_SPEED_CM_S),
            HEADING_KP_CM_S_PER_RAD*wrap_angle_rad((f->route.passing_junction?
                passage_heading(f,f->route.component_recovery_heading):
                f->route.component_recovery_heading)-f->odometry.heading_rad)-
                JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s,dt);
    } else if((f->route.state==ROUTE_EXECUTING ||
               (f->route.state==ROUTE_CLEARING && f->route.pose_mode && !f->route.passing_junction)) &&
              step.action==HEXAGON && !f->route.passing_junction) {
        HexagonNavigation *x=&f->route.hexagon;
        f->state=LINE_JUNCTION;
        f->abnormal=false;
        f->component_cross_latched=false;
        f->have_reliable=true;
        f->last_reliable_ms=now_ms;
        pid_reset(&f->pid);
        float requested=x->speed_cm_s>0.0f ? x->speed_cm_s :
            fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S);
        float axle=next_base(f,fminf(WHEEL_TARGET_MAX_CM_S,requested),target_rise(f),dt);
        float diff;
        if(f->route.state==ROUTE_EXECUTING && x->turning) {
            float dir=route_turn_target_rad(&f->route)>=0.0f?1.0f:-1.0f;
            float R=HEXAGON_ARC_RADIUS_CM;
            float yaw_scale=(f->heading_source==HEADING_ENCODER &&
                             ODOMETRY_HEADING_SCALE>0.1f)
                ? ODOMETRY_HEADING_SCALE : 1.0f;
            float ff=dir*axle*(WHEEL_TRACK_CM/(2.0f*R));
            float omega_ref=dir*(axle/R);
            float err=atan2f(sinf(x->target_heading-f->odometry.heading_rad),
                             cosf(x->target_heading-f->odometry.heading_rad));
            diff=(ff+HEXAGON_ARC_HEADING_KP*err-
                  HEXAGON_ARC_YAW_DAMPING*(f->turn_yaw_rate_rad_s-omega_ref))/yaw_scale;
            diff=fmaxf(-0.9f*axle,fminf(0.9f*axle,diff));
        } else if(!f->route.pose_mode && f->route.state==ROUTE_EXECUTING && x->use_line) {
            if(!pid_update(&f->pid,obs.position,dt,0.5f*axle,&diff)) {
                line_follow_stop(f,LINE_STOP_FAULT);return;
            }
            diff-=JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
            diff=fmaxf(-0.5f*axle,fminf(0.5f*axle,diff));
        } else {
            float ref_h=(f->route.state==ROUTE_CLEARING)
                ? f->route.line_exit_heading_rad : x->target_heading;
            float err=atan2f(sinf(ref_h-f->odometry.heading_rad),
                             cosf(ref_h-f->odometry.heading_rad));
            diff=HEADING_KP_CM_S_PER_RAD*err-JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
            diff=fmaxf(-0.5f*axle,fminf(0.5f*axle,diff));
        }
        float left=axle+diff, right=axle-diff;
        float peak=fmaxf(left,right);
        if(peak>WHEEL_TARGET_MAX_CM_S) {
            float sc=WHEEL_TARGET_MAX_CM_S/peak;
            left*=sc; right*=sc;
        }
        f->left_target_cm_s=fmaxf(0.0f,left);
        f->right_target_cm_s=fmaxf(0.0f,right);
        f->base=0.5f*(f->left_target_cm_s+f->right_target_cm_s);
        f->correction=0.5f*(f->left_target_cm_s-f->right_target_cm_s);
        f->startup_elapsed_s=fminf(STARTUP_RAMP_TIME_S,f->startup_elapsed_s+dt);
        f->exit_accelerating=(f->route.state==ROUTE_CLEARING);
    } else if (f->route.state == ROUTE_EXECUTING) {
        f->exit_accelerating=false;
        bool arc_exec=route_uses_corner_arc(&f->route);
        if(previous_route!=ROUTE_EXECUTING) {
            pid_reset(&f->pid);
            if(!(arc_exec && previous_route!=ROUTE_BRAKING &&
                 f->odometry.left_speed_cm_s>5.0f &&
                 f->odometry.right_speed_cm_s>5.0f))
                speed_control_reset(&f->speed);
        }
        f->abnormal=false; f->state=LINE_JUNCTION;
        float direction=route_current_action(&f->route)==LEFT?-1.0f:1.0f;
        float target=route_turn_target_rad(&f->route);
        float turn=direction*(f->odometry.heading_rad-f->route.entry_heading);

        /* 外轮目标直接按路径表 turn_speed 执行（受 WHEEL_TARGET_MAX_CM_S 天花板保护），
         * 不再用固定 settle 常量把高速转弯表值钳死。 */
        float outer=fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S);
        float remaining=fabsf(target)-turn;
        float band=fminf(JUNCTION_SETTLE_BAND_RAD,.4f*fabsf(target));
        bool settling=route_current_action(&f->route)!=STRAIGHT && band>0 && remaining<=band;
        float base=.5f*outer;
        float correction=direction*base;
        if(f->route.turn_approaching) {
            /* 横线确认后的直走段只保持入口航向；三极管的偏侧笔画不参与位置 PID。 */
            pid_reset(&f->pid);
            straight_targets(f,outer,HEADING_KP_CM_S_PER_RAD*
                wrap_angle_rad(f->route.action_start_heading-f->odometry.heading_rad),dt);
        } else if(route_current_action(&f->route)==STRAIGHT) {
            /* 直行过口按过路速度，不再强制降到转弯速度。 */
            float pass=fminf(base_speed,fmaxf(outer,JUNCTION_PASS_SPEED_CM_S));
            straight_targets(f,pass,HEADING_KP_CM_S_PER_RAD*
                wrap_angle_rad(f->route.entry_heading-f->odometry.heading_rad),dt);
        } else if(arc_exec) {
            /* 局部惯导滚动圆弧：统一按实车物理转向比例 ODOMETRY_HEADING_SCALE 缩放曲率前馈与反馈，
             * 外偏时按径向误差适度收轴速以收紧曲率、确保枢轴中点落回出弯线上，同时保持内轮正转不停止；
             * 末段按角速度平方包络平滑收尾，由陀螺仪达到设定角后进入 CLEARING 对准再快速加速。 */
            if(!(!f->route.pose_mode && f->route.corner_arc_complete && narrow))
                pid_reset(&f->pid);
            f->abnormal=false;
            f->component_cross_latched=false;
            f->have_reliable=true;
            f->last_reliable_ms=now_ms;
            float v_nom=fminf(step.turn_speed,WHEEL_TARGET_MAX_CM_S);
            float axle=v_nom;
            if(f->route.arc_active && f->route.arc_radius_err_cm>0.5f) {
                axle=fmaxf(0.55f*v_nom,
                           v_nom/(1.0f+0.12f*(f->route.arc_radius_err_cm-0.5f)));
            }
            float yaw_scale=(ODOMETRY_HEADING_SCALE>0.1f)
                ? ODOMETRY_HEADING_SCALE : 1.0f;
            float exit_heading=f->route.arc_base_heading_rad+target;
            float rem_err=(exit_heading-f->odometry.heading_rad)*direction;
            float omega_nom=axle/CORNER_ARC_RADIUS_CM;
            float settle_rad=fminf(0.70f*fabsf(target),
                fmaxf(CORNER_ARC_SETTLE_RAD,
                      (omega_nom*omega_nom)/(2.0f*CORNER_ARC_SETTLE_ACCEL_RAD_S2*yaw_scale)));
            bool in_settle=f->route.arc_active && rem_err<settle_rad;
            float blend=!f->route.arc_active ? 0.0f
                : (!in_settle ? 1.0f : sqrtf(fmaxf(0.0f,rem_err/settle_rad)));
            float omega_ref=f->route.arc_active
                ? direction*omega_nom*blend : 0.0f;
            float speed_ratio=v_nom>0.1f ? axle/v_nom : 1.0f;
            float ff=direction*f->route.arc_diff_cm_s*speed_ratio*blend;
            float err=wrap_angle_rad(f->route.arc_desired_heading_rad-f->odometry.heading_rad);
            if(in_settle && direction*err>0.0f && f->route.arc_radius_err_cm<=2.0f)
                err*=blend;
            float damping=in_settle ? CORNER_ARC_SETTLE_DAMPING : CORNER_ARC_EXIT_DAMPING;
            float differential=(ff+CORNER_ARC_HEADING_KP*err-
                damping*(f->turn_yaw_rate_rad_s-omega_ref))/yaw_scale;
            if(f->route.arc_active && rem_err>0.0f &&
               direction*f->turn_yaw_rate_rad_s<0.8f) {
                float min_diff=fminf(CORNER_ARC_SETTLE_MIN_DIFF_CM_S,0.4f*axle);
                if(direction*differential<min_diff)
                    differential=direction*min_diff;
            }
            float nom_ff=(axle*WHEEL_TRACK_CM)/(2.0f*CORNER_ARC_RADIUS_CM*yaw_scale);
            float max_pos_diff=fminf(CORNER_ARC_MAX_DIFF_RATIO*axle,
                                     nom_ff+CORNER_ARC_MAX_EXTRA_DIFF_CM_S);
            float max_neg_diff=in_settle ? 0.45f*axle : max_pos_diff;
            float signed_diff=direction*differential;
            signed_diff=fmaxf(-max_neg_diff,fminf(max_pos_diff,signed_diff));
            differential=direction*signed_diff;
            if(!f->route.pose_mode && f->route.corner_arc_complete && narrow) {
                float line_corr=0.0f;
                if(!pid_update(&f->pid,obs.position,dt,0.45f*axle,&line_corr)) {
                    line_follow_stop(f,LINE_STOP_FAULT);return;
                }
                differential=fmaxf(-0.5f*axle,fminf(0.5f*axle,differential+line_corr));
            }
            arc_settle_decel=in_settle;
            float left=axle+differential;
            float right=axle-differential;
            float peak=fmaxf(left,right);
            if(peak>WHEEL_TARGET_MAX_CM_S) {
                float scale=WHEEL_TARGET_MAX_CM_S/peak;
                left*=scale; right*=scale;
            }
            f->left_target_cm_s=fmaxf(0.0f,left);
            f->right_target_cm_s=fmaxf(0.0f,right);
            f->base=.5f*(f->left_target_cm_s+f->right_target_cm_s);
            f->correction=.5f*(f->left_target_cm_s-f->right_target_cm_s);
            f->startup_elapsed_s=fminf(STARTUP_RAMP_TIME_S,f->startup_elapsed_s+dt);
        } else {
            if(f->route.pose_mode) {
                /* Pose-mode pivot: saturated heading feedback towards the exact
                 * corner heading. The grey line is deliberately not used inside
                 * the turn, so a printed symbol cannot pull the pivot. */
                pid_reset(&f->pid);
                float target_heading=route_turn_exit_heading_rad(&f->route);
                float err=atan2f(sinf(target_heading-f->odometry.heading_rad),
                                 cosf(target_heading-f->odometry.heading_rad));
                float corr;
                if(fabsf(err)>JUNCTION_SETTLE_MAX_ERR_RAD) corr=err>0.0f?base:-base;
                else {
                    corr=JUNCTION_SETTLE_HEADING_KP*err-1.2f*f->turn_yaw_rate_rad_s;
                    /* 比例项在最后 1–2° 会趋零，混速器随即把两轮都拉到外轮速度，
                     * 车变成“边直行边拧”：尾段 940 ms 跑了 18 cm，转弯点被推过线。
                     * 保留最小轮速差，让最后几度在几厘米内转完。 */
                    if(fabsf(err)>0.01f && fabsf(corr)<JUNCTION_SETTLE_MIN_DIFF_CM_S)
                        corr=err>0.0f?JUNCTION_SETTLE_MIN_DIFF_CM_S:-JUNCTION_SETTLE_MIN_DIFF_CM_S;
                    corr=fmaxf(-base,fminf(base,corr));
                }
                (void)base;
                correction=corr; /* the shared turn_targets call below applies it */
            } else if(f->route.turn_capturing || f->route.capture_line_seen || settling) {
                float line=0;
                if(f->route.turn_capturing) {
                    if(!pid_update(&f->pid,obs.position,dt,base,&line)) {line_follow_stop(f,LINE_STOP_FAULT);return;}
                } else pid_reset(&f->pid);
                float heading_kp=settling?JUNCTION_SETTLE_HEADING_KP:JUNCTION_CAPTURE_HEADING_KP;
                correction=f->route.turn_capturing?line:heading_kp*
                    (f->route.entry_heading+target-f->odometry.heading_rad);
                if(f->route.turn_capturing && fabsf(obs.position)<0.01f &&
                   fabsf(line)<0.05f && turn<fabsf(target))
                    correction=direction*fminf(base,JUNCTION_CAPTURE_CENTER_BIAS_CM_S);
                if(!f->route.turn_capturing && turn<fabsf(target))
                    correction=direction*fmaxf(direction*correction,
                        fminf(base,JUNCTION_CAPTURE_MIN_TURN_CM_S));
                correction-=JUNCTION_YAW_DAMPING*f->turn_yaw_rate_rad_s;
            } else pid_reset(&f->pid);
            turn_targets(f,outer,correction,dt);
        }
    } else if(f->route.state==ROUTE_CLEARING && f->route.next_junction_samples>0) {
        /* Bounded new-graphic confirmation after a proven turn exit: freeze
         * position steering instead of starting the generic ambiguity timer. */
        f->state=LINE_JUNCTION;f->abnormal=false;pid_reset(&f->pid);
        outer_targets(f,fminf(base_speed,step.turn_speed),
            HEADING_KP_CM_S_PER_RAD*wrap_angle_rad(f->route.line_exit_heading_rad-f->odometry.heading_rad),dt);
    } else if (f->route.state==ROUTE_CLEARING && route_current_action(&f->route)==STRAIGHT) {
        f->state=LINE_JUNCTION;
        /* Side edges inside a component graphic are not a straight exit.
         * Route owns the separate no-exit deadline while counting is locked. */
        f->abnormal=false;
        float pass=base_speed;
        if (route_is_clear_line(&f->route,obs) && stable &&
            f->route.exit_count>=LINE_CONFIRM_SAMPLES) {
            /* Only a confirmed centered exit may resume position steering. */
            float line_corr;
            if (!pid_update(&f->pid, obs.position, dt, 0.5f*pass, &line_corr)) {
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
    if (narrow && (stable || !f->abnormal)
#if PRESET_ROUTE_ENABLED
        && f->route.state != ROUTE_CANDIDATE
#endif
    ) {
        if (f->abnormal) {
            pid_reset(&f->pid);
#if PRESET_ROUTE_ENABLED
            if (!(fast_straight &&
                  (f->route.state == ROUTE_FOLLOW ||
                   (f->route.state == ROUTE_CLEARING && f->route.passing_junction)) &&
                  f->odometry.left_speed_cm_s > 20.0f &&
                  f->odometry.right_speed_cm_s > 20.0f))
#endif
                speed_control_reset(&f->speed);
            f->abnormal = false;
            f->component_cross_latched=false;
        }
        f->state = LINE_TRACKING;
        if (stable) {
            f->have_reliable = true;
            f->last_reliable_ms = now_ms;
            f->reliable_position = obs.position;
        }
        float base = base_speed * (1.0f - POSITION_CURVE_SLOWDOWN * fabsf(obs.position) / 7.0f);
        float next = next_outer(f,base,dt);
        float correction;
        bool trusted=gray_plausible(f,obs);
        if (trusted) {
            if (!pid_update(&f->pid, obs.position, dt,
                            .5f*next, &correction)) {
                line_follow_stop(f, LINE_STOP_FAULT);
                return;
            }
            correction *= steer_speed_scale(fmaxf(base, fmaxf(f->odometry.left_speed_cm_s, f->odometry.right_speed_cm_s)));
            correction -= STRAIGHT_YAW_DAMPING * f->turn_yaw_rate_rad_s;
        } else {
            pid_reset(&f->pid);
            correction=HEADING_KP_CM_S_PER_RAD*
                wrap_angle_rad(f->route.pose_bearing_rad-f->odometry.heading_rad);
            f->state=LINE_GAP_HOLD;
        }
#if PRESET_ROUTE_ENABLED
        if(f->route.state==ROUTE_CLEARING && route_current_action(&f->route)!=STRAIGHT)
            correction-=(f->route.arc_just_exited
                ?CORNER_ARC_EXIT_DAMPING:JUNCTION_YAW_DAMPING)*f->turn_yaw_rate_rad_s;
#endif
        outer_targets(f, base, correction, dt);
    } else {
        /* Unconfirmed junctions, wide/multiple regions and no-line all hold heading.
         * Do not integrate graphics into the normal white-line position PID. */
        if (!f->abnormal) {
            f->abnormal = true;
            /* Hold along the known segment, not towards the corner: on a
             * zero-length row the corner is behind the car. */
            f->hold_heading_rad = (f->route.pose_mode && f->route.state==ROUTE_FOLLOW)
                ? (f->route.pose_cross_valid ? f->route.pose_seg_heading_rad
                                            : f->route.pose_bearing_rad)
                : f->odometry.heading_rad;
#if PRESET_ROUTE_ENABLED
            /* Do not lock the already overshot yaw as the new exit direction. */
            if(f->route.state==ROUTE_CLEARING && f->route.line_exit_confirmed &&
               route_current_action(&f->route)!=STRAIGHT) {
                float sign=route_turn_target_rad(&f->route)<0.0f?-1.0f:1.0f;
                f->hold_heading_rad=f->route.arc_just_exited
                    ? f->route.line_exit_heading_rad
                    : f->route.line_exit_heading_rad-sign*JUNCTION_EXIT_REWIND_RAD;
            }
#endif
            f->abnormal_origin_cm = f->odometry.distance_cm;
        }
        f->state = LINE_GAP_HOLD;
        /* 完全丢线按保持上限；宽线/多区域歧义按 AMBIGUOUS_SPEED_CM_S 限速盲行；
         * >=3 口竞速长直行经过中间元件图形时不压低基础速度。 */
#if PRESET_ROUTE_ENABLED
        bool arc_clearing_hold = f->route.arc_just_exited && f->route.state == ROUTE_CLEARING;
        float base = obs.kind == GRAY_NONE
            ? (arc_clearing_hold ? base_speed : fminf(base_speed, HOLD_SPEED_CM_S))
            : ((fast_straight &&
                (f->route.state == ROUTE_FOLLOW ||
                 (f->route.state == ROUTE_CLEARING && f->route.passing_junction)))
               ? base_speed : fminf(base_speed, AMBIGUOUS_SPEED_CM_S));
#else
        float base = obs.kind == GRAY_NONE ? fminf(base_speed, HOLD_SPEED_CM_S) :
            fminf(base_speed, AMBIGUOUS_SPEED_CM_S);
#endif
        float correction=HEADING_KP_CM_S_PER_RAD*wrap_angle_rad(f->hold_heading_rad-f->odometry.heading_rad);
#if PRESET_ROUTE_ENABLED
        /* Pose-mode cross-track hold: a heading-only hold drives parallel to the
         * segment and never comes back, so add the lateral term while the wire is
         * hidden by a printed component or rejected by the plausibility gate. */
        if(f->route.pose_mode && f->route.pose_cross_valid &&
           f->route.state==ROUTE_FOLLOW) {
            correction-=JUNCTION_CROSS_KP*f->route.pose_cross_cm;
            correction=fmaxf(-.5f*base,fminf(.5f*base,correction));
        }
#endif
#if PRESET_ROUTE_ENABLED
        if(f->route.state==ROUTE_CLEARING && f->route.line_exit_confirmed &&
           route_current_action(&f->route)!=STRAIGHT) {
            /* 圆弧出弯在 CLEARING 暂未看到白线时，叠加局部 INS 出弯轴横偏收敛，
             * 防止仅按出弯航向保持而与白线平行偏走。 */
            if(f->route.arc_just_exited && f->route.pose_mode && f->route.arc_anchor_valid) {
                float out_w=f->route.line_exit_heading_rad+f->route.start_heading_rad;
                float ox=cosf(out_w), oy=sinf(out_w);
                float across=(f->route.pose_axle_x_cm-f->route.arc_anchor_x_cm)*(-oy)+
                             (f->route.pose_axle_y_cm-f->route.arc_anchor_y_cm)*ox;
                correction-=JUNCTION_CROSS_KP*across;
                correction=fmaxf(-0.5f*base,fminf(0.5f*base,correction));
            }
            correction-=(f->route.arc_just_exited
                ?CORNER_ARC_EXIT_DAMPING:JUNCTION_YAW_DAMPING)*f->turn_yaw_rate_rad_s;
            outer_targets(f,base,correction,dt);
        } else
#endif
            targets(f,base,correction,dt);
    }
#if PRESET_ROUTE_ENABLED
    /* Apply approach/passage caps after every mixer, including GAP_HOLD's
     * additive heading correction. Scale both wheels to retain steering. */
    float peak_target=fmaxf(f->left_target_cm_s,f->right_target_cm_s);
    if(peak_target>navigation_wheel_cap) {
        float ratio=navigation_wheel_cap/peak_target;
        f->left_target_cm_s*=ratio;f->right_target_cm_s*=ratio;
        f->base=.5f*(f->left_target_cm_s+f->right_target_cm_s);
        f->correction=.5f*(f->left_target_cm_s-f->right_target_cm_s);
    }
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
    if(f->route.state==ROUTE_EXECUTING && f->route.index<2 &&
       f->route.turn_capturing && narrow) {
        TurnExitDiagnostics *record=&f->turn_exit[f->route.index];
        if(!record->capture_seen) {
            record->capture_seen=true;
            record->capture_ms=now_ms;
            record->capture_turn_rad=(f->odometry.heading_rad-f->route.entry_heading)*
                (route_current_action(&f->route)==LEFT?-1.0f:1.0f);
            record->capture_mask=obs.line_mask;
            record->capture_left_target_cm_s=f->left_target_cm_s;
            record->capture_right_target_cm_s=f->right_target_cm_s;
        }
    }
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
    float fast_measured=fmaxf(0.0f,fmaxf(f->odometry.left_speed_cm_s,
                                         f->odometry.right_speed_cm_s));
    bool decel_engaged=arc_settle_decel ||
        (f->route.arc_just_exited && fast_measured>base_speed+2.0f) ||
        (planning_step.segment_length_cm>0.0f && planning_step.action!=STOP &&
         (f->route.state==ROUTE_FOLLOW || f->route.state==ROUTE_CANDIDATE ||
          (f->route.state==ROUTE_CLEARING && f->route.passing_junction)) &&
         envelope_cap<raw_cruise_speed-0.5f &&
         fast_measured+BRAKING_DECEL_ENGAGE_LEAD_CM_S>=envelope_cap);
#else
    bool decel_engaged=false;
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
#if PRESET_ROUTE_ENABLED
    LineState previous=f->state;
    RouteState before=f->route.state;
#endif
    line_follow_update_heading_impl(f,obs,counts,now_ms,dt,start_request,imu_sample,imu_heading_rad);
#if PRESET_ROUTE_ENABLED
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

/* 灰度是否可信（决定直行段由位置 PID 纠偏还是按位姿保持）。
 * 2026-11-08 现场：位姿横偏已漂到 ≈-16.5 cm 时，旧实现仍用“位姿期望位置”否决
 * mask=0x04 的真实线，于是车按航向直行、对身边的线视而不见，越走越偏直到停车。
 * 2026-11-10：位姿对“单区域窄线”的否决权全部取消（换赛道审查的第 1 条）。
 * 表内没有动作的折线（非 90° 弯、圆弧）在 24 cm 前视探头上表现为“线滑到杆边沿”，
 * 旧实现用 `expected=-pose_cross/0.55` + 4 权重带宽把它判成不可信，于是按位姿航向
 * 直行；主机探针 position=+5 时差速 0.00，随后线离开探头，35.1 cm 后 LINE_STOP_LOST。
 * 现在只有“印刷图形/宽线/多区域”会被否决（它们本来就不是 route_is_narrow_line）：
 *  - 单区域窄线（含贴边 2~3 路）一律可信，横向位置交给位置 PID；
 *  - 宽线、多区域、空心图形、无线仍由位姿保持或按丢线处理。
 * 代价：印刷笔画若只露出 1~3 路，会被短暂当作线跟随（元件窗口的计数/恢复逻辑不变）。 */
static LINE_FOLLOW_MAYBE_UNUSED inline bool gray_plausible(LineFollow *f,GrayObservation obs)
{
#if PRESET_ROUTE_ENABLED
    /* Without a valid pose segment there is nothing to compare against. */
    if(!f->route.pose_mode || !f->route.pose_cross_valid) return true;
    return route_is_narrow_line(obs);
#else
    (void)f;(void)obs;return true;
#endif
}

void line_follow_update(LineFollow *f, GrayObservation obs, EncoderCounts counts,
                        uint32_t now_ms, float dt, bool start_request)
{
    line_follow_update_heading(f, obs, counts, now_ms, dt, start_request, false, 0.0f);
}

float line_follow_recommended_esc_throttle(const LineFollow *f)
{
    if (!f || f->state == LINE_IDLE || f->state == LINE_STOPPED) return 0.0f;
#if PRESET_ROUTE_ENABLED
    if (f->route.state == ROUTE_BRAKING || f->braking_reverse_active)
        return ESC_BRAKE_THROTTLE;
    if (f->route.state == ROUTE_EXECUTING || f->route.arc_active || f->route.arc_just_exited)
        return ESC_CORNER_THROTTLE;
    /* 弯前重刹或临近角点（前瞻 <= 25 cm）提前增压，补偿无刷风扇转速建立时间。 */
    if ((f->braking_active && f->braking_required_cm_s2 > 150.0f) ||
        (f->route.pose_mode && isfinite(f->route.pose_gap_bar_cm) && f->route.pose_gap_bar_cm <= 25.0f))
        return fmaxf(ESC_BRAKE_THROTTLE, ESC_CORNER_THROTTLE);
#endif
    return ESC_CRUISE_THROTTLE;
}
