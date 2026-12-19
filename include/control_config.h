#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* 原始 GPIO 白色=0、黑色=1：1 巡白线（反相），0 巡黑线（不反相）。
 * 转换后统一以 1 表示目标线；修改后须重新编译，可通过 -D 覆盖。 */
#ifndef GRAY_INVERT_ENABLED
#define GRAY_INVERT_ENABLED         1
#endif
#if GRAY_INVERT_ENABLED != 0 && GRAY_INVERT_ENABLED != 1
#error "GRAY_INVERT_ENABLED must be 0 or 1"
#endif

/* 关闭运行期自动停车后，惯导阶段禁止低速接管。短暂输入异常撤输出，无法恢复的路径故障停车。
 * 其他阶段在有效反馈下继续巡线或进入低速接管。
 * 末圈冲刺全丢线和堵转仍锁存，人工 STOP 仍可停车。上电与硬件无法运行时继续撤输出。 */
#ifndef AUTO_STOP_ENABLED
#define AUTO_STOP_ENABLED 1
#endif
#if AUTO_STOP_ENABLED != 0 && AUTO_STOP_ENABLED != 1
#error "AUTO_STOP_ENABLED must be 0 or 1"
#endif

/* 自动停车开启时，可单独关闭普通失线、路径出口失线和恢复超限。 */
#ifndef LOST_LINE_STOP_ENABLED
#define LOST_LINE_STOP_ENABLED 1
#endif
#if LOST_LINE_STOP_ENABLED != 0 && LOST_LINE_STOP_ENABLED != 1
#error "LOST_LINE_STOP_ENABLED must be 0 or 1"
#endif
#define LINE_LOSS_STOP_ACTIVE (AUTO_STOP_ENABLED && LOST_LINE_STOP_ENABLED)

/* 地板练习：细瓷砖缝常只覆盖一路，启用后在多数滤波后剔除独立单路区域。
 * 1：目标胶带需连续至少两路；0：正式比赛恢复原始 1 路边缘线响应。
 * 这是宽度启发式，不能区分覆盖两路或与胶带连通的瓷砖缝。 */
#ifndef FLOOR_SEAM_FILTER_ENABLED
#define FLOOR_SEAM_FILTER_ENABLED   0
#endif
#if FLOOR_SEAM_FILTER_ENABLED != 0 && FLOOR_SEAM_FILTER_ENABLED != 1
#error "FLOOR_SEAM_FILTER_ENABLED must be 0 or 1"
#endif

/* 黑匣子运行日志开关：修改后须重新编译，可通过 -DBLACKBOX_LOG_ENABLED=0/1 覆盖。
 * 1：启用黑匣子数据记录（navigation_trace 64 帧控制周期环缓冲、turn_trace 32 帧转弯环缓冲、
 *    follow.turn_exit[0..31] 离口诊断与 stop_snapshot 停车快照），供停稳后通过 SWD/DAP 事后分析；
 * 0：关闭黑匣子数据记录，运行时不再写入/拷贝上述黑匣子缓冲并释放对应 RAM 与 Flash。 */
#ifndef BLACKBOX_LOG_ENABLED
#define BLACKBOX_LOG_ENABLED        1
#endif
#if BLACKBOX_LOG_ENABLED != 0 && BLACKBOX_LOG_ENABLED != 1
#error "BLACKBOX_LOG_ENABLED must be 0 or 1"
#endif

/* 控制时基：500 Hz (2 ms) 控制周期（64 MHz 无 FPU 下实测 LINE_TRACKING 约 1.2~1.5 ms，
 * 1 ms 周期会触发 timing_guard 超时锁存 LINE_STOP_FAULT；2 ms 与 500 Hz 陀螺角速度内环配合，
 * 直连 MPU6050 1 kHz 零滞后输出并留足计算余量）。
 * 允许主机旧夹具通过 -D 覆盖 CONTROL_PERIOD_MS / CONTROL_MAX_INTERVAL_MS。 */
#ifndef CONTROL_PERIOD_MS
#define CONTROL_PERIOD_MS           2U
#endif
#ifndef CONTROL_MAX_INTERVAL_MS
#define CONTROL_MAX_INTERVAL_MS     6U
#endif
#ifndef SENSOR_FILTER_SAMPLES
#define SENSOR_FILTER_SAMPLES       3U /* 3 帧 2-of-3 多数表决抗单帧毛刺 */
#endif
#ifndef GRAY_BUS_FAULT_CONFIRM_FRAMES
#define GRAY_BUS_FAULT_CONFIRM_FRAMES 3U   /* 连续 3 帧总线读取失败确认异常，屏蔽旧掩码 */
#endif
#ifndef GRAY_BUS_FAULT_TIMEOUT_MS
#define GRAY_BUS_FAULT_TIMEOUT_MS     200U /* 灰度总线持续失效超时锁存 LINE_STOP_FAULT */
#endif
#include "gray_bus_config.h"
#include "motion_config.h"
#ifndef SENSOR_MAX_REGION_WIDTH
#if GRAY_CHANNEL_COUNT == 16U
#if ENCODER_CONTROL_ENABLED
#define SENSOR_MAX_REGION_WIDTH     12U /* 16 路连续 1～12 路有效；13～16 路按超宽歧义处理。 */
#else
#define SENSOR_MAX_REGION_WIDTH     14U /* 16 路连续 1～14 路有效；15～16 路按超宽歧义处理。 */
#endif
#else
#if ENCODER_CONTROL_ENABLED
#define SENSOR_MAX_REGION_WIDTH     6U /* 连续 1～6 路有效；7～8 路按超宽歧义处理。 */
#else
#define SENSOR_MAX_REGION_WIDTH     7U /* 连续 1～7 路有效；8 路全目标缺少位置依据，保持歧义。 */
#endif
#endif
#endif
#define SENSOR_CONTINUITY_DISTANCE  3.0f
#define SENSOR_CONTINUITY_MARGIN    1.0f
/* Pose-mode bounded blind follow: after a pivot the axle can sit 3-7 cm off
 * the segment while the look-ahead bar cannot see the wire, so the
 * dead-reckoned pose carries the car through the gap for this long/distance
 * before the plain line-loss stop applies. */
#define POSE_BOUNDED_LOSS_MS        2000U
#define POSE_BOUNDED_LOSS_CM        30.0f
#define LINE_CONFIRM_SAMPLES        3U
#define MOTOR_COMMAND_MAX          255.0f
#define MOTOR_PWM_LIMIT            255.0f /* 255 标尺的满占空比；仍保留非负限幅。 */
#define MOTOR_LEFT_GAIN            1.0f
#define MOTOR_RIGHT_GAIN           1.0f
#define MOTOR_LEFT_DEADZONE         0.0f
#define MOTOR_RIGHT_DEADZONE        0.0f
#define PID_INTEGRAL_LIMIT         20.0f
#define PID_DERIVATIVE_TAU_S        0.010f
#define BUTTON_DEBOUNCE_MS          20U
/* 按下 START 后的延时启动时间（ms）；0 表示立即启动，可通过 -DSTART_DELAY_MS 覆盖。 */
#ifndef START_DELAY_MS
#define START_DELAY_MS              5000U
#endif

#endif
