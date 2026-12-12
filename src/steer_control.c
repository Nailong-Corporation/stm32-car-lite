#include "steer_control.h"
#include "fast_math.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

static float clamp_sym(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

float steer_line_preview_curvature(float position)
{
    if (!isfinite(position)) return 0.0f;
    float y = (fabsf(position) / 7.0f) * GRAY_SENSOR_HALF_SPAN_CM;
    float L = GRAY_FORWARD_OFFSET_CM;
    return (2.0f * y) / (L * L + y * y);
}

float steer_curve_speed_limit(float position, float yaw_rate_rad_s,
                              float forward_speed_cm_s, float lat_accel_cm_s2,
                              float base_speed)
{
    if (!isfinite(base_speed) || !isfinite(lat_accel_cm_s2) || lat_accel_cm_s2 <= 0.0f) {
        return base_speed;
    }
    float k_preview = steer_line_preview_curvature(position);
    float v = isfinite(forward_speed_cm_s) ? forward_speed_cm_s : 0.0f;
    float w = isfinite(yaw_rate_rad_s) ? fabsf(yaw_rate_rad_s) : 0.0f;
    float k_meas = w / fmaxf(v, CURVE_GOVERNOR_SPEED_FLOOR_CM_S);
    float kappa = fmaxf(k_preview, k_meas);
    if (kappa <= 1.0e-6f) return base_speed;
    float cap = fmaxf(CURVE_GOVERNOR_MIN_SPEED_CM_S, sqrtf(lat_accel_cm_s2 / kappa));
    return fminf(base_speed, cap);
}

float steer_corner_search_radius(float turned_rad)
{
    float t = isfinite(turned_rad) ? fabsf(turned_rad) : 0.0f;
    if (t <= PURE_CORNER_TIGHTEN_START_RAD) return PURE_CORNER_SEARCH_RADIUS_CM;
    if (t >= PURE_CORNER_TIGHTEN_END_RAD) return PURE_CORNER_PIVOT_RADIUS_CM;
    float k = (t - PURE_CORNER_TIGHTEN_START_RAD) /
              (PURE_CORNER_TIGHTEN_END_RAD - PURE_CORNER_TIGHTEN_START_RAD);
    return PURE_CORNER_SEARCH_RADIUS_CM +
           (PURE_CORNER_PIVOT_RADIUS_CM - PURE_CORNER_SEARCH_RADIUS_CM) * k;
}

float steer_friction_circle_speed(float radius_cm, float lat_accel_cm_s2)
{
    if (!isfinite(radius_cm) || radius_cm <= 0.0f || !(lat_accel_cm_s2 > 0.0f)) {
        return 0.0f;
    }
    return sqrtf(lat_accel_cm_s2 * radius_cm);
}

float steer_friction_outer_wheel_cap(float yaw_rate_rad_s, float lat_accel_cm_s2)
{
    float w = isfinite(yaw_rate_rad_s) ? fabsf(yaw_rate_rad_s) : 0.0f;
    if (!(lat_accel_cm_s2 > 0.0f)) return 0.0f;
    if (w < 0.05f) return WHEEL_TARGET_MAX_CM_S;
    return fminf(WHEEL_TARGET_MAX_CM_S, lat_accel_cm_s2 / w + 0.5f * WHEEL_TRACK_CM * w);
}

int8_t steer_corner_cue_direction(uint16_t line_mask, uint8_t white_count)
{
    if ((line_mask & GRAY_CENTER_MASK) == 0U || white_count < GRAY_CORNER_CUE_MIN_BITS) return 0;
    int lo = -1, hi = -1;
    for (int i = 0; i < (int)GRAY_CHANNEL_COUNT; ++i) {
        if ((line_mask >> i) & 1U) {
            if (lo < 0) lo = i;
            hi = i;
        }
    }
    float center = 0.5f * (float)(GRAY_CHANNEL_COUNT - 1U);
    float right_ext = (float)hi - center;
    float left_ext = center - (float)lo;
    if (right_ext - left_ext >= GRAY_CORNER_CUE_ASYM_CH) return 1;
    if (left_ext - right_ext >= GRAY_CORNER_CUE_ASYM_CH) return -1;
    return 0;
}

bool steer_outer_pd_update(Pid *pd, float kp1, float kp2, float kd, float derivative_tau,
                           float error, float quad_scale, float dt, float limit, float *output)
{
    if (!pd || !output) return false;
    *output = 0.0f;
    if (!isfinite(error) || !isfinite(quad_scale) || quad_scale < 0.0f ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.1f ||
        !isfinite(limit) || limit < 0.0f ||
        !isfinite(kp1) || kp1 < 0.0f || !isfinite(kp2) || kp2 < 0.0f ||
        !isfinite(kd) || kd < 0.0f ||
        !isfinite(derivative_tau) || derivative_tau < 0.0f) {
        pid_reset(pd);
        return false;
    }
    pd->integral = 0.0f; /* 外环严格禁用积分 I，防止过弯饱和导致出弯甩尾 */
    float slope = pd->primed ? (error - pd->previous_error) / dt : 0.0f;
    float alpha = dt / (derivative_tau + dt);
    pd->derivative += alpha * (slope - pd->derivative);
    float abs_e = fabsf(error);
    float edge_excess = abs_e > 3.0f ? (abs_e - 3.0f) : 0.0f;
    float edge_kp2 = (kp2 == OUTER_KP2_RAD_S) ? OUTER_EDGE_KP2_RAD_S : 0.0f;
    float edge_sign = error >= 0.0f ? 1.0f : -1.0f;
    float val = kp1 * error + kp2 * quad_scale * abs_e * error +
                edge_kp2 * quad_scale * edge_excess * edge_excess * edge_sign +
                kd * pd->derivative;
    if (!isfinite(val)) {
        pid_reset(pd);
        return false;
    }
    *output = clamp_sym(val, limit);
    pd->previous_error = error;
    pd->primed = true;
    return true;
}

void steer_inner_reset(SteerInnerLoop *loop)
{
    if (!loop) return;
    loop->z1 = 0.0f;
    loop->z2 = 0.0f;
    loop->u_prev = 0.0f;
    loop->primed = false;
    pid_reset(&loop->rate_pid);
}

void steer_inner_init(SteerInnerLoop *loop)
{
    if (!loop) return;
    memset(loop, 0, sizeof(*loop));
    pid_init(&loop->rate_pid, (PidConfig){
        YAW_RATE_PID_KP,
        YAW_RATE_PID_KI,
        YAW_RATE_PID_KD,
        YAW_RATE_PID_INTEGRAL_LIMIT,
        YAW_RATE_PID_DERIVATIVE_TAU_S
    });
    steer_inner_reset(loop);
}

bool steer_inner_update(SteerInnerLoop *loop, float omega_ref, float measured_yaw_rate,
                        float forward_speed_cm_s, bool imu_active, float dt,
                        float limit, float *output)
{
    if (!loop || !output) return false;
    *output = 0.0f;
    if (!isfinite(omega_ref) || !isfinite(measured_yaw_rate) ||
        !isfinite(forward_speed_cm_s) || !isfinite(dt) || dt <= 0.0f || dt > 0.1f ||
        !isfinite(limit) || limit < 0.0f) {
        steer_inner_reset(loop);
        return false;
    }
    float u_ff = STEER_YAW_FF_CM_S_PER_RAD_S * omega_ref;
    if (!imu_active) {
        steer_inner_reset(loop);
        *output = clamp_sym(u_ff - ENCODER_YAW_DAMPING_CM_S_PER_RAD_S * measured_yaw_rate, limit);
        return true;
    }
#if STEER_INNER_MODE == STEER_INNER_LADRC
    if (!loop->primed) {
        loop->z1 = measured_yaw_rate;
        loop->z2 = 0.0f;
        loop->u_prev = 0.0f;
        loop->primed = true;
    } else if (forward_speed_cm_s < STEERING_FEEDBACK_MIN_CM_S) {
        loop->z1 = measured_yaw_rate;
        loop->z2 /= (1.0f + LADRC_Z2_LEAK_PER_S * dt);
    } else {
        float a0 = LADRC_B0 * STEER_YAW_FF_CM_S_PER_RAD_S;
        float z1_pred = loop->z1 + dt * (-a0 * loop->z1 + loop->z2 + LADRC_B0 * loop->u_prev);
        float err_obs = z1_pred - measured_yaw_rate;
        float p = 1.0f / (1.0f + LADRC_WO_RAD_S * dt);
        float omp = 1.0f - p;
        float l1 = 1.0f - p * p;
        float l2 = (omp * omp) / dt;
        loop->z1 = z1_pred - l1 * err_obs;
        float z2_next = (loop->z2 - l2 * err_obs) / (1.0f + LADRC_Z2_LEAK_PER_S * dt);
        loop->z2 = clamp_sym(z2_next, LADRC_Z2_LIMIT);
    }
    float u0 = LADRC_WC_RAD_S * (omega_ref - loop->z1);
    float u = u_ff + (u0 - loop->z2) / LADRC_B0;
    if (!isfinite(u)) {
        steer_inner_reset(loop);
        return false;
    }
    u = clamp_sym(u, limit);
    loop->u_prev = u;
    *output = u;
    return true;
#else
    float err = omega_ref - measured_yaw_rate;
    bool ok = pid_update_bounded(&loop->rate_pid, err, dt, -limit, limit, u_ff, output);
    if (ok) loop->u_prev = *output;
    return ok;
#endif
}

void steer_pivot_pid_init(Pid *pid)
{
    if (!pid) return;
    pid_init(pid, (PidConfig){
        PIVOT_ANGLE_PID_KP,
        PIVOT_ANGLE_PID_KI,
        PIVOT_ANGLE_PID_KD,
        PIVOT_ANGLE_PID_INTEGRAL_LIMIT,
        0.0f
    });
}

bool steer_pivot_pid_update(Pid *pid, float angle_error_rad, float measured_yaw_rate,
                            float dt, float limit, float *output)
{
    if (!pid || !output) return false;
    *output = 0.0f;
    PidConfig c = pid->config;
    if (!isfinite(angle_error_rad) || !isfinite(measured_yaw_rate) ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.1f ||
        !isfinite(limit) || limit < 0.0f ||
        !isfinite(c.kp) || c.kp < 0.0f ||
        !isfinite(c.ki) || c.ki < 0.0f ||
        !isfinite(c.kd) || c.kd < 0.0f ||
        !isfinite(c.integral_limit) || c.integral_limit < 0.0f) {
        pid_reset(pid);
        return false;
    }
    float p_term = c.kp * angle_error_rad;
    float d_term = -c.kd * measured_yaw_rate;
    float next_i = 0.0f;
    if (c.ki > 0.0f && c.integral_limit > 0.0f &&
        fabsf(angle_error_rad) < PIVOT_ANGLE_PID_INTEGRAL_BAND_RAD) {
        float max_int = c.integral_limit / c.ki;
        next_i = clamp_sym(pid->integral + angle_error_rad * dt, max_int);
    }
    float candidate = p_term + c.ki * next_i + d_term;
    if (!((candidate > limit && angle_error_rad > 0.0f) ||
          (candidate < -limit && angle_error_rad < 0.0f))) {
        pid->integral = next_i;
    } else if (fabsf(angle_error_rad) >= PIVOT_ANGLE_PID_INTEGRAL_BAND_RAD) {
        pid->integral = 0.0f;
    }
    float val = p_term + c.ki * pid->integral + d_term;
    if (!isfinite(val)) {
        pid_reset(pid);
        return false;
    }
    *output = clamp_sym(val, limit);
    pid->previous_error = angle_error_rad;
    pid->primed = true;
    return true;
}
