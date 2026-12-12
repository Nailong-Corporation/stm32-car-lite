#include "tilt_guard.h"
#include "fast_math.h"
#include "motion_config.h"
#include <math.h>

/* cos(MPU6050_PITCH_STOP_DEG = 40°) 的阈值常数，用于免除第二次 atan2f。 */
#define PITCH_STOP_COS_THRESHOLD 0.7660444431f

static float tilt_angle_deg_with_inv_norm(const TiltGuard *g, float ax, float ay, float az, float inv_norm)
{
    if (g->baseline_valid) {
        if (!isfinite(inv_norm) || inv_norm > 10.0f) return NAN;
        float dot = (ax * g->base_x_g + ay * g->base_y_g + az * g->base_z_g) * inv_norm;
        if (dot >= 1.0f) return 0.0f;
        if (dot <= -1.0f) return 180.0f;
        /* 用项目已链接的 atan2f + sqrtf 替代 acosf，避免 newlib 引入额外数学库占用 Flash。 */
        float sin_mag = sqrtf(fmaxf(0.0f, 1.0f - dot * dot));
        return atan2f(sin_mag, dot) * 57.2957795131f;
    }
    return atan2f(fabsf(ax), sqrtf(ay * ay + az * az)) * 57.2957795131f;
}

static float tilt_angle_deg(const TiltGuard *g, float ax, float ay, float az)
{
    float inv_norm = g->baseline_valid ? fast_inv_sqrtf(ax * ax + ay * ay + az * az) : 1.0f;
    return tilt_angle_deg_with_inv_norm(g, ax, ay, az, inv_norm);
}

bool tilt_guard_set_baseline(TiltGuard *g, float ax, float ay, float az)
{
    if (!g || !isfinite(ax) || !isfinite(ay) || !isfinite(az)) return false;
    float mag_sq = ax * ax + ay * ay + az * az;
    if (!isfinite(mag_sq) || mag_sq < (MPU6050_PITCH_MIN_G * MPU6050_PITCH_MIN_G) ||
        mag_sq > (MPU6050_PITCH_MAX_G * MPU6050_PITCH_MAX_G)) return false;
    float inv_norm = fast_inv_sqrtf(mag_sq);
    g->base_x_g = ax * inv_norm;
    g->base_y_g = ay * inv_norm;
    g->base_z_g = az * inv_norm;
    g->baseline_valid = true;
    return true;
}

bool tilt_guard_update(TiltGuard *g, float ax, float ay, float az, float dt)
{
    if (!g) return false;
    g->can_restart = false;
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.015f) return false;
    float mag_sq = ax * ax + ay * ay + az * az;
    if (!isfinite(mag_sq)) return false;
    /* Dynamic acceleration is not a reliable measure of gravity. Require a
     * near-1g interval; reject implausible frames without extending evidence. */
    if (mag_sq < (MPU6050_PITCH_MIN_G * MPU6050_PITCH_MIN_G) ||
        mag_sq > (MPU6050_PITCH_MAX_G * MPU6050_PITCH_MAX_G)) {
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
    float next_pitch = tilt_angle_deg(g, g->x_g, g->y_g, g->z_g);
    if (!isfinite(next_pitch)) {
        /* 剧烈转向/颠簸时低通加速度矢量可能短暂穿越零点 (inv_norm > 10)，
         * 属于动态过零瞬态而非 IMU 硬件/数据故障，保留上一次有效倾角且不返回 false 踢掉 IMU。 */
        g->above_threshold_s = 0.0f;
        return true;
    }
    g->pitch_deg = next_pitch;
    bool current_ok;
    if (g->baseline_valid) {
        /* raw_dot / sqrt(mag_sq) >= cos(40°) 等价于 raw_dot >= 0 且 raw_dot^2 >= cos^2(40°) * mag_sq，
         * 免除每 2 ms 一次冗余 fast_inv_sqrtf。 */
        float raw_dot = ax * g->base_x_g + ay * g->base_y_g + az * g->base_z_g;
        current_ok = (raw_dot >= 0.0f) &&
                     (raw_dot * raw_dot >= (PITCH_STOP_COS_THRESHOLD * PITCH_STOP_COS_THRESHOLD) * mag_sq);
    } else {
        float inv_mag = fast_inv_sqrtf(mag_sq);
        float current_pitch = tilt_angle_deg_with_inv_norm(g, ax, ay, az, inv_mag);
        if (!isfinite(current_pitch)) return false;
        current_ok = current_pitch <= MPU6050_PITCH_STOP_DEG;
    }
    g->can_restart = current_ok && g->pitch_deg <= MPU6050_PITCH_STOP_DEG;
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
