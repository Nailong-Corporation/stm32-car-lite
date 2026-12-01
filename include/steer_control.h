#ifndef STEER_CONTROL_H
#define STEER_CONTROL_H

#include "pid.h"
#include <stdbool.h>

typedef struct {
    float z1;       /* 扩张状态观测器估计偏航角速度 (rad/s) */
    float z2;       /* 扩张状态观测器估计总扰动加速度 (rad/s^2) */
    float u_prev;   /* 上一周期实际限幅后的差速指令 (cm/s)，用于抗饱和观测 */
    bool primed;
    Pid rate_pid;   /* 备选高速角速度位置式 PID */
} SteerInnerLoop;

/**
 * @brief 外环二次项非线性 PD（无积分 I=0）：小偏差丝滑、大偏差平方级暴增拉回。
 */
bool steer_outer_pd_update(Pid *pd, float kp1, float kp2, float kd, float derivative_tau,
                           float error, float quad_scale, float dt, float limit, float *output);

/**
 * @brief 初始化转向角速度内环（LADRC + 备选高速 PID）。
 */
void steer_inner_init(SteerInnerLoop *loop);

/**
 * @brief 清空内环观测器/积分历史，防止过弯切换产生瞬态冲击。
 */
void steer_inner_reset(SteerInnerLoop *loop);

/**
 * @brief 500 Hz 转向角速度内环更新，输出两轮目标速度半差 (cm/s，右转为正)。
 */
bool steer_inner_update(SteerInnerLoop *loop, float omega_ref, float measured_yaw_rate,
                        float forward_speed_cm_s, bool imu_active, float dt,
                        float limit, float *output);

#endif
