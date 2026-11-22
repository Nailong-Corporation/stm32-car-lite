#include "tilt_guard.h"
#include "fast_math.h"
#include "motion_config.h"
#include <math.h>

static float tilt_angle_deg(const TiltGuard *g, float ax, float ay, float az)
{
    if (g->baseline_valid) {
        float norm = sqrtf(ax * ax + ay * ay + az * az);
        if (!isfinite(norm) || norm < 0.1f) return NAN;
        float dot = (ax * g->base_x_g + ay * g->base_y_g + az * g->base_z_g) / norm;
        if (dot > 1.0f) dot = 1.0f;
        else if (dot < -1.0f) dot = -1.0f;
        /* 用项目已链接的 atan2f + sqrtf 替代 acosf，避免 newlib 引入额外数学库占用 Flash。 */
        float sin_mag = sqrtf(fmaxf(0.0f, 1.0f - dot * dot));
        return atan2f(sin_mag, dot) * 57.2957795131f;
    }
    return atan2f(fabsf(ax), sqrtf(ay * ay + az * az)) * 57.2957795131f;
}

bool tilt_guard_set_baseline(TiltGuard *g, float ax, float ay, float az)
{
    if (!g || !isfinite(ax) || !isfinite(ay) || !isfinite(az)) return false;
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm) || norm < MPU6050_PITCH_MIN_G || norm > MPU6050_PITCH_MAX_G) return false;
    g->base_x_g = ax / norm;
    g->base_y_g = ay / norm;
    g->base_z_g = az / norm;
    g->baseline_valid = true;
    return true;
}

bool tilt_guard_update(TiltGuard *g, float ax, float ay, float az, float dt)
{
    if (!g) return false;
    g->can_restart = false;
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.015f) return false;
    float magnitude = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(magnitude)) return false;
    /* Dynamic acceleration is not a reliable measure of gravity. Require a
     * near-1g interval; reject implausible frames without extending evidence. */
    if (magnitude < MPU6050_PITCH_MIN_G || magnitude > MPU6050_PITCH_MAX_G) {
        g->above_threshold_s = 0.0f;
        return true;
    }
    if (!g->primed) {
        g->x_g = ax;
        g->y_g = ay;
        g->z_g = az;
        g->primed = true;
    } else {
        float alpha = dt / (MPU6050_PITCH_FILTER_TAU_S + dt);
        g->x_g += alpha * (ax - g->x_g);
        g->y_g += alpha * (ay - g->y_g);
        g->z_g += alpha * (az - g->z_g);
    }
    g->pitch_deg = tilt_angle_deg(g, g->x_g, g->y_g, g->z_g);
    if (!isfinite(g->pitch_deg)) return false;
    float current_pitch = tilt_angle_deg(g, ax, ay, az);
    if (!isfinite(current_pitch)) return false;
    g->can_restart = current_pitch <= MPU6050_PITCH_STOP_DEG &&
                     g->pitch_deg <= MPU6050_PITCH_STOP_DEG;
    if (g->pitch_deg > MPU6050_PITCH_STOP_DEG) {
        g->above_threshold_s += dt;
        if (g->above_threshold_s >= MPU6050_PITCH_CONFIRM_MS / 1000.0f)
            g->tripped = true;
    } else {
        g->above_threshold_s = 0.0f;
    }
    return true;
}

bool tilt_guard_acknowledge(TiltGuard *g)
{
    if (!g || !g->primed || !g->can_restart) return false;
    g->tripped = false;
    g->above_threshold_s = 0;
    return true;
}
