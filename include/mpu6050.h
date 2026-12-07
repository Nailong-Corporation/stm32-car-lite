#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "tilt_guard.h"

/* 运行期采样结果：区分“本轮无新样本”与“I2C/数据故障”。 */
typedef enum {
    MPU6050_SAMPLE_OK = 0,        /* 新样本已积分进 heading_rad。 */
    MPU6050_SAMPLE_STALE = 1,     /* DATA_RDY 未置位：无新样本，heading_rad 为上一帧值。 */
    MPU6050_SAMPLE_FAULT_I2C = 2, /* 有界重试后 I2C 仍失败。 */
    MPU6050_SAMPLE_FAULT_DATA = 3 /* 角速度/航向非法或倾倒保护触发。 */
} Mpu6050Sample;

typedef struct {
    I2C_HandleTypeDef i2c;
    float gyro_z_bias_lsb; /* 实际为选定 MPU6050_YAW_AXIS 的静止零偏（保留字段名兼容诊断） */
    float gyro_z_calibration_span_lsb;
    float heading_rad; /* Continuous relative yaw: clockwise/right is positive. */
    float accel_x_baseline_g, accel_x_cm_s2; /* 选定 MPU6050_FWD_AXIS 的纵向加速度 */
    bool accel_baseline_valid, accel_valid;
    int16_t gyro_z_raw; /* 选定偏航轴的原始计数 */
    int16_t gyro_raw[3]; /* 原始三轴陀螺 [X, Y, Z]，供 SWD 10 秒核对竖装轴向 */
    uint8_t address_7bit;
    uint8_t init_failure_stage;
    TiltGuard pitch_guard;
    bool ready;
    float gyro_z_calibration_central_span_lsb;
    uint32_t calibration_attempts;
    uint32_t init_attempts;
    uint32_t bus_recovery_count, last_i2c_status, last_i2c_error;
    uint8_t last_who_am_i;
    uint8_t bus_line_mask;
    uint8_t update_result;
    uint8_t update_fail_streak;
    uint32_t update_ok_count, update_stale_count, update_fault_count;
    uint32_t update_retry_count;
    float update_stale_s;
    float gyro_z_rate_rad_s; /* 偏航角速度（rad/s，右转为正；启用 3D 重力投影时为三轴投影值） */
    float gyro_bias_lsb[3]; /* 三轴陀螺静止零偏 [X, Y, Z]（LSB） */
    float yaw_axis_vec[3]; /* 沿上电重力基线对齐 MPU6050_YAW_SIGN 的单位偏航投影轴 */
    bool yaw_axis_projected; /* true：已启用三轴重力投影补偿安装倾角；false：单轴回退 */
} Mpu6050;

/* Must be called once with motors & ESC stopped; calibrates yaw-axis gyro bias & 3D gravity baseline. */
bool mpu6050_init(Mpu6050 *imu);
/* Called once per control period. Tri-state sample result. */
Mpu6050Sample mpu6050_update_sample(Mpu6050 *imu, float dt, float *heading_rad);
/* Compatibility wrapper: true only for a fresh sample (MPU6050_SAMPLE_OK). */
bool mpu6050_update(Mpu6050 *imu, float dt, float *heading_rad);
#if !defined(HOST_UNIT_TEST) && defined(STM32F1)
/* 非阻塞 DMA 预启动与完成处理：与 16 路灰度 ADC 采样并行执行以隐藏 I2C 总线等待时间。 */
void mpu6050_start_sample_async(Mpu6050 *imu);
Mpu6050Sample mpu6050_finish_sample_async(Mpu6050 *imu, float dt, float *heading_rad);
void mpu6050_i2c_ev_irq(void);
void mpu6050_i2c_er_irq(void);
void mpu6050_dma_rx_irq(void);
#endif

#endif
