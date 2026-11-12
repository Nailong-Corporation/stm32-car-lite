#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "tilt_guard.h"

/* 运行期采样结果（issue #9）。旧 bool 接口把“本轮没有新样本”和“数据不可信”
 * 混成同一个 false，导致 1 kHz/200 Hz 的正常采样相位竞争也触发永久编码器降级。
 * 这里区分：STALE 保持上一帧航向；I2C 故障可重试并需连续多帧确认；
 * 数据非法（NaN/越界角速度/俯仰保护）才是不可恢复的坏数据。 */
typedef enum {
    MPU6050_SAMPLE_OK = 0,        /* 新样本已积分进 heading_rad。 */
    MPU6050_SAMPLE_STALE = 1,     /* DATA_RDY 未置位：无新样本，heading_rad 为上一帧值。 */
    MPU6050_SAMPLE_FAULT_I2C = 2, /* 有界重试后 I2C 仍失败。 */
    MPU6050_SAMPLE_FAULT_DATA = 3 /* 角速度/航向非法或俯仰保护触发。 */
} Mpu6050Sample;

typedef struct {
    I2C_HandleTypeDef i2c;
    float gyro_z_bias_lsb;
    float gyro_z_calibration_span_lsb; /* Max-min during startup; retained on rejected calibration. */
    float heading_rad; /* Continuous relative yaw: clockwise/right is positive. */
    float accel_x_baseline_g, accel_x_cm_s2;
    bool accel_baseline_valid, accel_valid; /* Longitudinal dynamic acceleration. */
    int16_t gyro_z_raw;
    uint8_t address_7bit;
    uint8_t init_failure_stage;
    TiltGuard pitch_guard;
    bool ready;
    float gyro_z_calibration_central_span_lsb;
    uint32_t calibration_attempts;
    uint32_t init_attempts;
    uint32_t bus_recovery_count, last_i2c_status, last_i2c_error;
    uint8_t last_who_am_i;
    uint8_t bus_line_mask; /* bit0=SCL high, bit1=SDA high after recovery release. */
    uint8_t update_result; /* 最近一次 Mpu6050Sample（诊断）。 */
    uint8_t update_fail_streak; /* 自上次新样本(OK)以来的连续 FAULT 帧数，饱和到 255。 */
    uint32_t update_ok_count, update_stale_count, update_fault_count;
    uint32_t update_retry_count; /* 运行期 I2C 重试次数（诊断）。 */
    float update_stale_s; /* 连续无新样本累计时间，用于停摆检测。 */
    /* 2026-11-12 运行期健壮性：整帧全 0/全 FF（停摆/总线卡死）不再当成
     * “角速度≈0”积分；掉电复位后按每周期一个寄存器有界重配；降级后可探测恢复。 */
    uint8_t update_stall_frames; /* 连续没有可用新样本的帧数，饱和到 255。 */
    uint8_t update_reconfig_step; /* 0=空闲；N=下一次写第 N-1 个配置寄存器。 */
    uint8_t update_reconfig_cooldown;
    uint32_t update_bus_reset_count; /* HAL 超时后 I2C 外设软复位次数。 */
    uint32_t update_reconfig_count;  /* 完成的配置重写序列次数。 */
    uint32_t update_reject_count;    /* 全 0/全 FF 整帧拒绝次数。 */
    float temperature_c, calibration_temperature_c; /* 片上温度（诊断/漂移参考）。 */
    float gyro_z_rate_rad_s; /* 最近一次被接受、已去零偏的角速度。 */
} Mpu6050;

/* Must be called once with motors stopped; calibrates the stationary gyro bias. */
bool mpu6050_init(Mpu6050 *imu);
/* Called once per control period. Tri-state sample result; on STALE/FAULT_I2C
 * *heading_rad keeps the last integrated value so callers may hold it briefly. */
Mpu6050Sample mpu6050_update_sample(Mpu6050 *imu, float dt, float *heading_rad);
/* 降级后的低频探测：与 update_sample 相同的解析/健康检查，但本周期只尝试
 * 一次 I2C 事务（不重试），用于有界恢复而不长期占用 5 ms 控制预算。
 * 仅应在 heading_source==HEADING_ENCODER 时按探测间隔调用。 */
Mpu6050Sample mpu6050_recovery_probe(Mpu6050 *imu, float dt, float *heading_rad);
/* Compatibility wrapper: true only for a fresh sample (MPU6050_SAMPLE_OK). */
bool mpu6050_update(Mpu6050 *imu, float dt, float *heading_rad);


#endif
