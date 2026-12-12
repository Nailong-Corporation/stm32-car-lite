#ifndef STEER_CONTROL_H
#define STEER_CONTROL_H

#include "pid.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 前瞻纯追踪曲率 (1/cm)：由前伸灰度杆位置偏差计算到达目标线点的几何曲率。
 */
float steer_line_preview_curvature(float position);

/**
 * @brief 摩擦圆弯道限速：v <= sqrt(a_lat / kappa)，kappa 取前瞻曲率与实测曲率 |w|/v 较大者。
 */
float steer_curve_speed_limit(float position, float yaw_rate_rad_s,
                              float forward_speed_cm_s, float lat_accel_cm_s2,
                              float base_speed);

/**
 * @brief 纯巡线锐角搜线半径计划：前段按 R0 扫线，超阈值后线性收紧至枢轴半径。
 */
float steer_corner_search_radius(float turned_rad);

/**
 * @brief 给定半径与侧向加速度预算下的摩擦圆速度上限 (cm/s)。
 */
float steer_friction_circle_speed(float radius_cm, float lat_accel_cm_s2);

/**
 * @brief 由实测偏航角速度与侧向加速度预算推导的外轮速度上限 (cm/s)。
 */
float steer_friction_outer_wheel_cap(float yaw_rate_rad_s, float lat_accel_cm_s2);

/**
 * @brief 单区域宽图形急弯方向线索（含中心区且向单侧显著延伸）：+1 右，-1 左，0 无。
 */
int8_t steer_corner_cue_direction(uint16_t line_mask, uint8_t white_count);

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

/**
 * @brief 初始化紧凑切点枢轴角度 PID 控制器。
 */
void steer_pivot_pid_init(Pid *pid);

/**
 * @brief 紧凑切点枢轴 500 Hz 角度 PID 更新（测量微分直连零滞后角速度 + 收尾带条件抗饱和积分），
 *        输出围绕常值轴速 base=0.5*outer 的两轮目标半差 (cm/s，右转为正)。
 */
bool steer_pivot_pid_update(Pid *pid, float angle_error_rad, float measured_yaw_rate,
                            float dt, float limit, float *output);

#endif
