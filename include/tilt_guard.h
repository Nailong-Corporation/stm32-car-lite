#ifndef TILT_GUARD_H
#define TILT_GUARD_H

#include <stdbool.h>

typedef struct {
    bool primed, tripped, can_restart;
    bool baseline_valid;
    float base_x_g, base_y_g, base_z_g; /* 静止 1g 单位重力基准（适配任意 3D 安装方向） */
    float x_g, y_g, z_g;
    float pitch_deg; /* 相对静止基准的倾角（有基准时 0..180°；无基准时退回 X 轴俯仰 0..90°） */
    float above_threshold_s;
} TiltGuard;

/* 设置静止水平状态下的重力基准向量（任意平装/倒装/竖装自动适配）。 */
bool tilt_guard_set_baseline(TiltGuard *guard, float ax_g, float ay_g, float az_g);
/* Returns false for invalid dt or nonfinite data. Does not clear a latched trip. */
bool tilt_guard_update(TiltGuard *guard, float ax_g, float ay_g, float az_g, float dt);
/* Explicit button acknowledgement only; rejects current tilt/invalid gravity. */
bool tilt_guard_acknowledge(TiltGuard *guard);

#endif
