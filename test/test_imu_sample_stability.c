/* issue #9：区分“本轮没有新样本”和“IMU 数据不可信”。
 *
 * 1 kHz 陀螺输出 vs 200 Hz 控制周期：DATA_RDY 偶尔尚未置位属于正常采样相位，
 * 旧驱动把它与 I2C/数据故障都返回 false，控制器第一帧就永久锁定编码器估角。
 * 本夹具用脚本化 I2C 验证：
 *   - 无新样本 → STALE，保持上一帧航向，不降级；
 *   - 单次 I2C 失败 → 同周期有界重试可恢复，不产生故障帧；
 *   - 持续 I2C 失败 → 连续 MPU6050_HEADING_FAULT_FRAMES 帧才降级；
 *   - 数据非法（NaN/越界角速度/停摆）→ 立即降级；
 *   - 降级后不自动恢复（保持既有授权行为）。
 * 驱动与控制器在同一进程内用真实源码链接，航向状态机不 mock。 */
#include "mpu6050.h"
#include "line_follow.h"
#include "gray_sensor.h"
#include "motion_config.h"
#include "board_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef fake_gpio_a, fake_gpio_b, fake_gpio_c;

/* ---------------- 脚本化 I2C ---------------- */
static uint8_t int_status_byte = 0x01U;
static int16_t gyro_raw_value;
static unsigned fail_reads_remaining;
static unsigned mem_read_calls, mem_write_calls;

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio) { (void)port; (void)gpio; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    (void)port;
    if (state == GPIO_PIN_SET) port->output |= pins;
    else port->output &= (uint16_t)~pins;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port->output & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_Delay(uint32_t ms) { (void)ms; }
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *i2c) { (void)i2c; return 0U; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *i2c) { (void)i2c; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *i2c) { (void)i2c; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *i2c, uint16_t address, uint16_t reg,
        uint16_t size, uint8_t *data, uint16_t count, uint32_t timeout)
{
    (void)i2c; (void)address; (void)reg; (void)size; (void)data; (void)count; (void)timeout;
    ++mem_write_calls;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *i2c, uint16_t address, uint16_t reg,
        uint16_t size, uint8_t *data, uint16_t count, uint32_t timeout)
{
    (void)i2c; (void)address; (void)size;
    assert(timeout == MPU6050_I2C_TIMEOUT_MS);
    ++mem_read_calls;
    if (fail_reads_remaining) {
        --fail_reads_remaining;
        return HAL_ERROR;
    }
    /* issue #10：运行期只发一次 15 字节连读（0x3A..0x48），不再分两次读。 */
    assert(reg == 0x3AU && count == 15U);
    memset(data, 0, count);
    data[0] = int_status_byte;
    /* 静止 1 g 重力（Z 轴，0x3D/0x3E → 连读索引 5），陀螺 Z 在索引 13/14。 */
    data[5] = 0x40U;
    data[13] = (uint8_t)((uint16_t)gyro_raw_value >> 8U);
    data[14] = (uint8_t)gyro_raw_value;
    return HAL_OK;
}

/* ---------------- 驱动级 ---------------- */
static void reset_imu(Mpu6050 *imu)
{
    memset(imu, 0, sizeof(*imu));
    imu->ready = true; /* 初始化已在其他夹具覆盖；这里只验证运行期采样。 */
    imu->address_7bit = MPU6050_ADDRESS_7BIT;
    int_status_byte = 0x01U;
    gyro_raw_value = 0;
    fail_reads_remaining = 0U;
    mem_read_calls = 0U;
    mem_write_calls = 0U;
}

static void test_driver_tristate(void)
{
    Mpu6050 imu;
    float heading = 123.0f;

    /* 有 DRDY：正常积分，每周期只有一次 15 字节连读事务。 */
    reset_imu(&imu);
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_OK);
    assert(fabsf(heading) < .00001f);
    assert(mem_read_calls == 1U);
    assert(imu.update_ok_count == 1U && imu.update_fail_streak == 0U);
    assert(imu.update_result == MPU6050_SAMPLE_OK);

    /* 无 DRDY：不是故障，保持上一帧航向；仍只读一次（不再补发第二次事务）。 */
    imu.heading_rad = 0.5f;
    int_status_byte = 0U;
    heading = -1.0f;
    unsigned stale_before = mem_read_calls;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_STALE);
    assert(mem_read_calls - stale_before == 1U);
    assert(heading == 0.5f && imu.update_fail_streak == 0U);
    assert(imu.update_stale_count == 1U && imu.update_fault_count == 0U);
    assert(!mpu6050_update(&imu, .005f, &heading)); /* 旧 bool：无新样本 */

    /* 单次 I2C 失败：同周期重试恢复，不产生故障帧。 */
    reset_imu(&imu);
    fail_reads_remaining = 1U;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_OK);
    assert(imu.update_retry_count == 1U && imu.update_fail_streak == 0U);
    assert(mem_read_calls == 2U); /* 连读失败 + 同周期重试成功，共 2 次事务。 */

    /* 持续 I2C 失败：首帧重试一次，进入故障链后不再叠加阻塞。 */
    reset_imu(&imu);
    imu.heading_rad = 0.25f;
    fail_reads_remaining = 100000U;
    heading = 99.0f;
    unsigned before = mem_read_calls;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_FAULT_I2C);
    assert(mem_read_calls - before == 2U);
    assert(imu.update_fail_streak == 1U && heading == 0.25f);
    before = mem_read_calls;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_FAULT_I2C);
    assert(mem_read_calls - before == 1U);
    assert(imu.update_fail_streak == 2U && heading == 0.25f);
    fail_reads_remaining = 0U;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_OK);
    assert(imu.update_fail_streak == 0U);

    /* ±2000°/s 高速急弯不溢出：12000 (~732°/s) 与 20000 (~1220°/s) 必须正常通过。 */
    reset_imu(&imu);
    gyro_raw_value = 12000;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_OK);
    gyro_raw_value = 20000;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_OK);

    /* 数据非法：INT16 极值、越界角速度(>34 rad/s)、非有限 dt 都是立即故障。 */
    reset_imu(&imu);
    gyro_raw_value = INT16_MAX;
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_FAULT_DATA);
    reset_imu(&imu);
    gyro_raw_value = 32500; /* ≈34.6 rad/s，超过 MPU6050_MAX_YAW_RATE_RAD_S(34.0) */
    assert(mpu6050_update_sample(&imu, .005f, &heading) == MPU6050_SAMPLE_FAULT_DATA);
    reset_imu(&imu);
    assert(mpu6050_update_sample(&imu, NAN, &heading) == MPU6050_SAMPLE_FAULT_DATA);

    /* 长时间无新样本说明传感器停摆：有界时间内升级为数据失效。 */
    reset_imu(&imu);
    int_status_byte = 0U;
    imu.heading_rad = 0.75f;
    Mpu6050Sample result = MPU6050_SAMPLE_STALE;
    unsigned frames = 0U;
    while (result == MPU6050_SAMPLE_STALE && frames < 200U) {
        result = mpu6050_update_sample(&imu, .005f, &heading);
        assert(heading == 0.75f);
        ++frames;
    }
    assert(result == MPU6050_SAMPLE_FAULT_DATA);
    assert(frames >= MPU6050_STALE_TIMEOUT_MS / 5U &&
           frames <= MPU6050_STALE_TIMEOUT_MS / 5U + 2U);
    puts("PASS: driver tri-state (fresh/stale/retry/bounded I2C fault/invalid data/stale timeout)");
}

/* ---------------- 控制器级 ---------------- */
#define FOLLOW_STEPS 1U
static const RouteStep follow_steps[FOLLOW_STEPS] = {{0.0f, 1U, STOP, 40, 6.0f, 0.0f, false, 0.0f}};

static void start_follow(LineFollow *f, OdometryCalibration *geometry,
                         GrayObservation center, EncoderCounts counts, uint32_t *now)
{
    line_follow_init(f, *geometry, follow_steps, FOLLOW_STEPS, NULL, NULL);
    for (unsigned i = 0; i < LINE_CONFIRM_SAMPLES; ++i) {
        *now += 5U;
        line_follow_update_heading_sample(f, center, counts, *now, .005f,
            i == LINE_CONFIRM_SAMPLES - 1U, HEADING_SAMPLE_OK, 0.0f);
    }
    assert(f->state == LINE_TRACKING && f->start_result == LINE_START_ACCEPTED);
    assert(f->heading_source == HEADING_IMU);
}

static void test_controller_stale_and_i2c(void)
{
    OdometryCalibration geometry = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM, 1560, 1560,
                                    WHEEL_TRACK_CM, -1, 1, true};
    GrayObservation center = gray_classify(0x18, true, 0);
    EncoderCounts counts = {30000, 30000};
    LineFollow f;
    uint32_t now = 0;

    /* 无新样本连续多帧（未到停摆上限）仍保持 HEADING_IMU。 */
    start_follow(&f, &geometry, center, counts, &now);
    float held = f.odometry.heading_rad;
    for (unsigned i = 0; i < 10U; ++i) {
        now += 5U;
        line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
            HEADING_SAMPLE_STALE, 0.0f);
        assert(f.heading_source == HEADING_IMU && f.state != LINE_STOPPED);
        assert(fabsf(f.odometry.heading_rad - held) < .000001f);
    }
    assert(f.imu_sample_state == HEADING_SAMPLE_STALE && f.imu_fault_streak == 0U);

    /* 单帧 I2C 失败沿用上一帧航向，不降级。 */
    now += 5U;
    line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
        HEADING_SAMPLE_FAULT_I2C, 0.0f);
    assert(f.heading_source == HEADING_IMU && f.imu_fault_streak == 1U);
    assert(fabsf(f.odometry.heading_rad - held) < .000001f);

    /* OK 帧把连续失败清零。 */
    now += 5U;
    line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
        HEADING_SAMPLE_OK, 0.0f);
    assert(f.heading_source == HEADING_IMU && f.imu_fault_streak == 0U);

    /* 两帧 I2C 失败仍不降级；第三帧才锁定编码器。 */
    for (unsigned i = 0; i < MPU6050_HEADING_FAULT_FRAMES - 1U; ++i) {
        now += 5U;
        line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
            HEADING_SAMPLE_FAULT_I2C, 0.0f);
        assert(f.heading_source == HEADING_IMU);
    }
    assert(f.imu_fault_streak == MPU6050_HEADING_FAULT_FRAMES - 1U);
    now += 5U;
    line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
        HEADING_SAMPLE_FAULT_I2C, 0.0f);
    assert(f.heading_source == HEADING_ENCODER);
    assert(f.heading_fallback_reason == HEADING_FALLBACK_I2C);
    assert(f.heading_fallback_ms == now);
    uint32_t fallback_ms = now;

    /* 降级后不自动恢复。 */
    for (unsigned i = 0; i < 3U; ++i) {
        now += 5U;
        line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
            HEADING_SAMPLE_OK, 5.0f);
        assert(f.heading_source == HEADING_ENCODER && f.heading_fallback_ms == fallback_ms);
    }
    puts("PASS: controller stale hold, single I2C frame tolerated, N-frame fallback, sticky");
}

static void test_controller_data_fault_is_immediate(void)
{
    OdometryCalibration geometry = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM, 1560, 1560,
                                    WHEEL_TRACK_CM, -1, 1, true};
    GrayObservation center = gray_classify(0x18, true, 0);
    EncoderCounts counts = {30000, 30000};
    LineFollow f;
    uint32_t now = 0;

    /* 数据非法：单帧立即降级（既有授权行为）。 */
    start_follow(&f, &geometry, center, counts, &now);
    now += 5U;
    line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
        HEADING_SAMPLE_FAULT_DATA, 0.0f);
    assert(f.heading_source == HEADING_ENCODER &&
           f.heading_fallback_reason == HEADING_FALLBACK_DATA);

    /* OK 但航向非有限：同样立即降级。 */
    now = 0;
    start_follow(&f, &geometry, center, counts, &now);
    now += 5U;
    line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
        HEADING_SAMPLE_OK, NAN);
    assert(f.heading_source == HEADING_ENCODER &&
           f.heading_fallback_reason == HEADING_FALLBACK_DATA);

    /* 尚无可用航向时第一次 I2C 失败无法保持，立即降级且标记 STARTUP。 */
    now = 0;
    line_follow_init(&f, geometry, follow_steps, FOLLOW_STEPS, NULL, NULL);
    for (unsigned i = 0; i < LINE_CONFIRM_SAMPLES; ++i) {
        now += 5U;
        line_follow_update_heading_sample(&f, center, counts, now, .005f,
            i == LINE_CONFIRM_SAMPLES - 1U, HEADING_SAMPLE_FAULT_I2C, 0.0f);
    }
    assert(f.heading_source == HEADING_ENCODER &&
           f.heading_fallback_reason == HEADING_FALLBACK_STARTUP);
    puts("PASS: invalid data degrades immediately; no last heading cannot hold");
}

static void test_controller_fault_not_cleared_by_stale(void)
{
    OdometryCalibration geometry = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM, 1560, 1560,
                                    WHEEL_TRACK_CM, -1, 1, true};
    GrayObservation center = gray_classify(0x18, true, 0);
    EncoderCounts counts = {30000, 30000};
    LineFollow f;
    uint32_t now = 0;

    /* 失败与“无新样本”交替：STALE 不能把 I2C 失败链清零，否则永远不降级。 */
    start_follow(&f, &geometry, center, counts, &now);
    for (unsigned i = 0; i < MPU6050_HEADING_FAULT_FRAMES; ++i) {
        now += 5U;
        line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
            HEADING_SAMPLE_FAULT_I2C, 0.0f);
        if (i + 1U < MPU6050_HEADING_FAULT_FRAMES) {
            now += 5U;
            line_follow_update_heading_sample(&f, center, counts, now, .005f, false,
                HEADING_SAMPLE_STALE, 0.0f);
        }
    }
    assert(f.heading_source == HEADING_ENCODER &&
           f.heading_fallback_reason == HEADING_FALLBACK_I2C);
    puts("PASS: STALE does not clear the I2C failure chain");
}

int main(void)
{
    test_driver_tristate();
    test_controller_stale_and_i2c();
    test_controller_fault_not_cleared_by_stale();
    test_controller_data_fault_is_immediate();
    puts("PASS: IMU sample stability (issue #9)");
    return 0;
}
