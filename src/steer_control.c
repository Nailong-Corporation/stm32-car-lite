#include "steer_control.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

static float clamp_sym(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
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
