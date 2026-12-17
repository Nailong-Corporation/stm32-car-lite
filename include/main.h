#ifndef MAIN_H
#define MAIN_H

#include "line_follow.h"
#include "stm32f1xx_hal.h"

typedef struct {
    uint32_t control_count, last_sample_ms, task_duration_ms, interval_ms;
    uint16_t raw_mask, line_mask, selected_mask;
    uint16_t prefilter_mask, seam_mask;
    GrayKind observation;
    LineState state;
    LineStopReason stop_reason;
    uint32_t button_press_count, start_request_count;
    LineStartResult start_result;
    uint8_t valid_line_samples;
    uint16_t start_raw_mask, start_line_mask;
    float position, left_command, right_command;
    uint16_t left_encoder, right_encoder;
    bool encoder_control_enabled, preset_route_enabled, odometry_ready;
    bool imu_enabled, imu_ready;
    int16_t imu_gyro_z_raw;
    float imu_gyro_z_bias_lsb;
    uint8_t imu_init_failure_stage, imu_address_7bit;
    bool pitch_stop_enabled, pitch_stop_latched;
    float pitch_deg, pitch_over_threshold_ms;
    float distance_cm, heading_rad, left_speed_cm_s, right_speed_cm_s;
    float left_target_cm_s, right_target_cm_s;
    /* 制动标定用（只读诊断，不参与控制）：当前滤波减速度与本轮 START 以来的
     * 最负实测减速度；单位 cm/s²，负值表示减速。用于标定 BRAKING_SAFE_DECEL_CM_S2。 */
    float braking_accel_cm_s2, braking_accel_min_cm_s2;
    RouteState route_state;
    RouteFailure route_failure;
    float route_progress_cm;
    uint32_t route_elapsed_ms; /* 仅诊断用，不参与路段停车判断。 */
    uint32_t route_repeat_count, route_completed_laps;
    bool route_turn_capturing, route_turn_forced;
    uint8_t route_candidate_samples;
    float route_turn_rad;
    uint32_t route_index, route_stop_events, route_stopped_step;
#if BLACKBOX_LOG_ENABLED
    LineStopSnapshot stop_snapshot; /* 当前停车快照；接受 START/自动恢复时清空。 */
    LineStopSnapshot auto_resume_snapshot; /* 最近一次自动恢复前的快照。 */
#endif
    uint32_t auto_resume_count, auto_resume_last_ms;
    uint16_t route_junctions_seen;
    bool route_final_segment_active;
    float route_final_segment_progress_cm;
#if BLACKBOX_LOG_ENABLED
    TurnExitDiagnostics turn_exit[2];
#endif
    float imu_yaw_rate_rad_s;
    float outer_omega_ref_rad_s;
    float ladrc_z1_rad_s;
    float ladrc_z2_rad_s2;
    float imu_gyro_z_calibration_span_lsb;
    float imu_gyro_z_calibration_central_span_lsb;
    uint32_t imu_calibration_attempts;
    uint32_t imu_init_attempts;
    HeadingSource heading_source;
    HeadingFallbackReason heading_fallback_reason;
    uint32_t heading_fallback_ms;
    bool pitch_monitor_available;
    uint32_t imu_bus_recovery_count, imu_last_i2c_status, imu_last_i2c_error;
    uint8_t imu_last_who_am_i;
    uint8_t imu_bus_line_mask;
    JunctionEvidence route_candidate_kind, route_last_confirmed_kind;
    JunctionReject route_candidate_reject;
    uint8_t route_candidate_sides;
    uint32_t route_candidate_restarts, route_smooth_edge_rejections;
    /* 2026-11-08：控制周期耗时改用 DWT 周期计数器精确测量（task_duration_ms 仍保留
     * 兼容，但可能被 1 ms 量化；诊断以 task_duration_us 为准）。
     * task_overrun_peak_us/task_timing_fault_us 只在复位或接受 START 时清零。 */
    uint32_t task_duration_us;
    uint32_t task_overrun_peak_us;
    uint32_t task_timing_fault_us;
    /* 最近一次 START 请求帧的观测快照：拒绝 START 不产生 stop_snapshot，
     * 没有这份快照就无法事后区分“超宽/两区/无线/单线但故障锁存”。 */
    GrayObservation start_observation;
    uint8_t start_valid_count;
    /* issue #9 运行期 IMU 采样诊断：区分无新样本 / I2C 故障 / 数据非法。
     * imu_ready 仅表示“本周期拿到并使用了新样本”；STALE 时仍保持 HEADING_IMU。 */
    uint8_t imu_sample_state; /* Mpu6050Sample：0 OK / 1 STALE / 2 FAULT_I2C / 3 FAULT_DATA */
    uint8_t imu_fault_streak;
    uint32_t imu_ok_count, imu_stale_count, imu_fault_count, imu_retry_count;
    /* stm32-car-lite 新增硬件诊断：三轴原始陀螺（便于 10 秒核对竖装轴向）、灰度总线与负压风扇状态。 */
    int16_t imu_gyro_raw[3]; /* [0]=X, [1]=Y, [2]=Z */
    uint8_t gray_bus_mode;   /* 0=GPIO, 1=I2C, 2=UART, 3=ADC */
    uint8_t gray_channel_count; /* 16 (GPIO/ADC mux) or 8 (I2C/UART) */
    bool gray_bus_healthy;
    uint8_t gray_fault_streak;
    uint32_t gray_fault_count;
    uint16_t gray_adc_raw[16]; /* ADC 模式下最近一帧 16 路原始 12-bit 采样值（左->右 0..15） */
    uint16_t gray_adc_threshold; /* 当前生效的 ADC 二值化阈值 */
    uint8_t route_arc_disabled_reason;
    bool esc_enabled, esc_precharging;
    float esc_throttle;
    bool start_delay_active;
    uint32_t start_delay_remaining_ms;
    bool start_line_seeking;
    bool blackbox_log_enabled;
    uint16_t phase_gray_us, phase_imu_us, phase_follow_us, phase_tail_us;
    uint16_t phase_gray_peak_us, phase_imu_peak_us, phase_follow_peak_us, phase_tail_peak_us;
    LineStopReason bypassed_stop_reason;
} ControlDiagnostics;

/* Debugger access only. 0 = none, 1 = one-shot start, 2 = stop. No ISR writes. */
extern volatile uint32_t g_control_request;
extern volatile ControlDiagnostics g_diagnostics;
void Error_Handler(void);
void route_stop_callback(size_t step_index, void *context);

#endif
