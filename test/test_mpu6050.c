#include "mpu6050.h"
#include "motion_config.h"
#include "line_follow.h"
#include "board_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef fake_gpio_a, fake_gpio_b;
static uint8_t registers[128];
static unsigned samples, scenario;
static unsigned probe_reads, delayed_ms;
static unsigned deinit_count, write_failures;
static bool runtime_phase;
/* issue #10：运行期每个控制周期只允许一次 I2C 读事务（15 字节连读）。 */
static unsigned runtime_read_transactions;
static bool bus_unlocked;
static unsigned bus_sequence, recovery_clocks;
static int16_t stationary_raw = -5;
static int16_t mock_accel[3] = {0, 0, 16384};
static int16_t mock_gyro[3] = {0, 0, -5};
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio) { (void)port; (void)gpio; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
 if(state==GPIO_PIN_SET) port->output|=pins; else port->output&=(uint16_t)~pins;
 if(pins==IMU_I2C_SDA_PIN && state==GPIO_PIN_RESET) bus_sequence=1;
 if(pins==IMU_I2C_SCL_PIN && state==GPIO_PIN_RESET && bus_sequence==1) bus_sequence=2;
 if(pins==IMU_I2C_SCL_PIN && state==GPIO_PIN_SET) {
  ++recovery_clocks;
  if(bus_sequence==2) bus_sequence=3;
 }
 if(pins==IMU_I2C_SDA_PIN && state==GPIO_PIN_SET && bus_sequence==3) bus_unlocked=true;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
 if(scenario==19 && pin==IMU_I2C_SCL_PIN) return GPIO_PIN_RESET;
 if((scenario==21 || (scenario==20 && recovery_clocks<3)) && pin==IMU_I2C_SDA_PIN)
  return GPIO_PIN_RESET;
 return (port->output & pin)?GPIO_PIN_SET:GPIO_PIN_RESET;
}
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *i2c)
{ (void)i2c;return scenario==9 || scenario==17 || (scenario==18 && !bus_unlocked)?4U:0U; }
void HAL_Delay(uint32_t ms) { assert(ms > 0); delayed_ms += ms; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *i2c) { (void)i2c; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *i2c)
{ (void)i2c; ++deinit_count; return scenario == 17 ? HAL_ERROR : HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *i2c, uint16_t address, uint16_t reg,
        uint16_t size, uint8_t *data, uint16_t count, uint32_t timeout)
{
    (void)i2c; (void)size;
    assert(timeout == (runtime_phase ? MPU6050_I2C_TIMEOUT_MS : MPU6050_INIT_I2C_TIMEOUT_MS));
    assert(address == ((scenario == 8 ? 0x69U : 0x68U) << 1U) && count == 1);
    if (scenario == 16 && write_failures++ == 0) return HAL_ERROR;
    registers[reg] = *data;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *i2c, uint16_t address, uint16_t reg,
        uint16_t size, uint8_t *data, uint16_t count, uint32_t timeout)
{
    (void)i2c; (void)address; (void)size;
    assert(timeout == (runtime_phase ? MPU6050_I2C_TIMEOUT_MS : MPU6050_INIT_I2C_TIMEOUT_MS));
    memset(data, 0, count);
    if (runtime_phase) {
        /* issue #10：一个控制周期只允许一次读事务，且必须是
         * INT_STATUS(0x3A) 起的 15 字节连读，不能拆回多次读。 */
        assert(reg == 0x3AU && count == 15U);
        ++runtime_read_transactions;
        data[0] = scenario == 3 ? 0U : 1U;
        if (scenario == 22) {
            for (unsigned a = 0; a < 3U; ++a) {
                data[1U + 2U * a] = (uint8_t)((uint16_t)mock_accel[a] >> 8);
                data[2U + 2U * a] = (uint8_t)mock_accel[a];
                data[9U + 2U * a] = (uint8_t)((uint16_t)mock_gyro[a] >> 8);
                data[10U + 2U * a] = (uint8_t)mock_gyro[a];
            }
            return HAL_OK;
        }
        data[5] = 0x40U; /* ACCEL_ZOUT_H：1 g，供俯仰/纵向加速度使用。 */
        data[13] = (uint8_t)((uint16_t)stationary_raw >> 8);
        data[14] = (uint8_t)stationary_raw;
        return HAL_OK;
    }
    if (reg == 0x75U) {
        assert(delayed_ms >= MPU6050_POWER_SETTLE_MS);
        ++probe_reads;
        if(scenario==18 && !bus_unlocked) return HAL_ERROR;
        if (scenario == 9 || scenario == 17 || (scenario == 15 && probe_reads <= 2U * MPU6050_PROBE_ATTEMPTS) ||
            (scenario == 7 && probe_reads <= 2) ||
            (scenario == 8 && address != (0x69U << 1U))) return HAL_ERROR;
        *data = scenario == 10 ? 0x00U : 0x68U;
    }
    else if (reg == 0x1BU) *data = scenario == 4 ? 0 : registers[reg];
    else if (reg == 0x3AU) *data = scenario == 3 ? 0 : 1;
    else if (reg == 0x47U || reg == 0x43U || reg == 0x3BU) {
        if (scenario == 5 || (scenario == 14 && samples >= MPU6050_GYRO_BIAS_SAMPLES)) return HAL_ERROR;
        if (scenario == 22) {
            if (reg == 0x43U) {
                for (unsigned a = 0; a < 3U; ++a) {
                    data[2U * a] = (uint8_t)((uint16_t)mock_gyro[a] >> 8);
                    data[2U * a + 1U] = (uint8_t)mock_gyro[a];
                }
                ++samples;
            } else if (reg == 0x3BU) {
                for (unsigned a = 0; a < 3U; ++a) {
                    data[2U * a] = (uint8_t)((uint16_t)mock_accel[a] >> 8);
                    data[2U * a + 1U] = (uint8_t)mock_accel[a];
                }
            }
            return HAL_OK;
        }
        int16_t raw = stationary_raw;
        if (reg == 0x47U || reg == 0x43U) {
            if (scenario == 1) raw = 970; /* This board's bad boot calibration. */
            if (scenario == 2) raw = samples % 2 ? 100 : -100; /* Mean zero but moving. */
            if (scenario == 6) raw = -970;
            if (scenario == 11 && samples < MPU6050_GYRO_BIAS_SAMPLES)
                raw = samples == 0 ? -983 : -3; /* 980LSB startup span then quiet. */
            if (scenario == 12 && samples < 4U * MPU6050_GYRO_BIAS_SAMPLES)
                raw = samples % 2 ? 100 : -100;
            if (scenario == 13 || scenario == 14) raw = samples % 2 ? 100 : -100;
            ++samples;
        }
        unsigned offset = (reg == 0x47U) ? 0U : ((reg == 0x43U) ? (2U * MPU6050_YAW_AXIS) : 12U);
        data[offset] = (uint8_t)((uint16_t)raw >> 8);
        data[offset + 1] = (uint8_t)raw;
        if (reg == 0x3BU) data[4] = 0x40; /* 1g on Z. */
    }
    return HAL_OK;
}

/* issue #10：每个控制周期只允许一次 I2C 读事务（15 字节连读）。
 * 这里同时统计调用次数，末尾断言“事务数 == 周期数”，防止又拆回多次读。 */
static unsigned update_calls;
static bool update_one_burst(Mpu6050 *imu, float *heading)
{
    const unsigned before = runtime_read_transactions;
    const bool ok = mpu6050_update(imu, .005f, heading);
    ++update_calls;
    assert(runtime_read_transactions - before == 1U);
    return ok;
}

int main(void)
{
    Mpu6050 imu;
    scenario=18;bus_unlocked=false;bus_sequence=recovery_clocks=0;
    assert(mpu6050_init(&imu) && imu.ready && bus_unlocked);
    assert(imu.bus_recovery_count==1 && imu.last_i2c_status==HAL_OK && imu.last_who_am_i==0x68);
    assert(imu.bus_line_mask==3);
#if MPU6050_PITCH_STOP_ENABLED
    assert(imu.accel_baseline_valid && fabsf(imu.accel_x_baseline_g)<.001f);
    runtime_phase=true;
    float accel_heading=0;
    assert(update_one_burst(&imu,&accel_heading));
    assert(imu.accel_valid && fabsf(imu.accel_x_cm_s2)<.01f);
    runtime_phase=false;
#endif
    for(scenario=19;scenario<=21;++scenario) {
        recovery_clocks=0;bus_sequence=0;bus_unlocked=false;
        bool ok=mpu6050_init(&imu);
        if(scenario==20) assert(ok && imu.ready && recovery_clocks>=3);
        else {
            assert(!ok && !imu.ready && imu.init_failure_stage==9);
            assert(imu.bus_recovery_count==MPU6050_INIT_ATTEMPTS);
            assert(!(imu.bus_line_mask & (scenario==19?1U:2U)));
        }
    }
    for (scenario = 3; scenario <= 5; ++scenario) {
        samples = 0;
        assert(!mpu6050_init(&imu) && !imu.ready);
        assert(imu.init_failure_stage == (scenario == 4 ? 6 : 4));
        float heading = 123;
        assert(!mpu6050_update(&imu, .005f, &heading) && heading == 123);
    }
    for (scenario = 11; scenario <= 12; ++scenario) {
        samples = 0;
        bool calibrated=mpu6050_init(&imu);
        assert(calibrated && imu.ready);
        assert(samples == (scenario == 11 ? 1U : 5U) * MPU6050_GYRO_BIAS_SAMPLES);
        assert(imu.calibration_attempts == (scenario == 11 ? 1U : 5U));
        assert(imu.gyro_z_bias_lsb == (scenario == 11 ? -3 : -5));
        assert(imu.gyro_z_calibration_span_lsb == (scenario == 11 ? 980 : 0));
        assert(imu.gyro_z_calibration_central_span_lsb == 0);
    }
    scenario = 13; samples = 0;
    assert(!mpu6050_init(&imu) && !imu.ready && imu.init_failure_stage == 7);
    assert(imu.calibration_attempts == MPU6050_CALIBRATION_ATTEMPTS);
    assert(samples == MPU6050_CALIBRATION_ATTEMPTS * MPU6050_GYRO_BIAS_SAMPLES);
    assert(imu.gyro_z_calibration_central_span_lsb == 200);
    /* Failed real driver initialization is not a retry-only START trap. */
    LineFollow degraded;
    const RouteStep fallback_steps[]={{ 0, 1, STOP, 40, 6, 0, false, 0.0f }};
    OdometryCalibration fallback_geometry={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,1560,1560,WHEEL_TRACK_CM,-1,1,true};
    line_follow_init(&degraded,fallback_geometry,fallback_steps,1,NULL,NULL);
    for(unsigned i=0;i<LINE_CONFIRM_SAMPLES;++i) {
        float ignored=0;
        bool valid=mpu6050_update(&imu,.005f,&ignored);
        assert(!valid);
        line_follow_update_heading(&degraded,gray_classify(0x18,true,0),
            (EncoderCounts){30000,30000},(i+1U)*5U,.005f,i==LINE_CONFIRM_SAMPLES-1U,valid,ignored);
    }
    assert(degraded.command.enabled && degraded.start_result==LINE_START_ACCEPTED &&
           degraded.heading_source==HEADING_ENCODER);
    /* A new stopped initialization can recover after noisy readings become quiet. */
    scenario = 0; samples = delayed_ms = 0;
    assert(mpu6050_init(&imu) && imu.ready && imu.calibration_attempts == 1);
    assert(delayed_ms == MPU6050_POWER_SETTLE_MS + MPU6050_GYRO_SETTLE_MS +
           MPU6050_GYRO_BIAS_SAMPLES * MPU6050_GYRO_CALIBRATION_MS + 5U*MPU6050_BUS_EDGE_MS);
    scenario = 14; samples = 0;
    assert(!mpu6050_init(&imu) && !imu.ready && imu.init_failure_stage == 4);
    assert(imu.init_attempts == MPU6050_INIT_ATTEMPTS);
    for (scenario = 7; scenario <= 10; ++scenario) {
        probe_reads = delayed_ms = samples = 0;
        bool ok = mpu6050_init(&imu);
        if (scenario <= 8) {
            assert(ok && imu.ready);
            assert(probe_reads == (scenario == 7 ? 3U : 2U));
            assert(imu.address_7bit == (scenario == 8 ? 0x69U : 0x68U));
        } else {
            assert(!ok && !imu.ready && imu.init_failure_stage == 2);
            assert(imu.bus_recovery_count==MPU6050_PROBE_ATTEMPTS*MPU6050_INIT_ATTEMPTS);
            if(scenario==9) assert(imu.last_i2c_status==HAL_ERROR && imu.last_i2c_error==4U);
            assert(probe_reads == 2U * MPU6050_PROBE_ATTEMPTS * MPU6050_INIT_ATTEMPTS);
            assert(delayed_ms == MPU6050_INIT_ATTEMPTS * (MPU6050_POWER_SETTLE_MS +
                   (MPU6050_PROBE_ATTEMPTS - 1U) * MPU6050_PROBE_RETRY_MS +
                   5U*MPU6050_BUS_EDGE_MS*MPU6050_PROBE_ATTEMPTS) +
                   (MPU6050_INIT_ATTEMPTS - 1U) * MPU6050_INIT_RETRY_MS);
        }
    }
    scenario = 15; probe_reads = delayed_ms = samples = deinit_count = 0;
    assert(mpu6050_init(&imu) && imu.ready && imu.init_attempts == 2);
    assert(deinit_count == MPU6050_PROBE_ATTEMPTS && probe_reads == 2U * MPU6050_PROBE_ATTEMPTS + 1U);
    scenario = 16; probe_reads = delayed_ms = samples = deinit_count = write_failures = 0;
    assert(mpu6050_init(&imu) && imu.ready && imu.init_attempts == 2 && deinit_count == 1);
    scenario = 17; probe_reads = delayed_ms = samples = deinit_count = 0;
    assert(!mpu6050_init(&imu) && !imu.ready && imu.init_failure_stage == 8 && deinit_count == 1);
    const unsigned nonblocking_scenarios[] = {1, 2, 6};
    const float expected_bias[] = {970, 0, -970};
    for (unsigned i = 0; i < 3; ++i) {
        scenario = nonblocking_scenarios[i];
        samples = 0;
        assert(!mpu6050_init(&imu) && !imu.ready && imu.init_failure_stage == 7);
        assert(imu.gyro_z_bias_lsb == expected_bias[i]);
        assert(samples == MPU6050_CALIBRATION_ATTEMPTS * MPU6050_GYRO_BIAS_SAMPLES);
    }
    scenario = samples = 0;
    assert(mpu6050_init(&imu) && imu.ready && imu.init_failure_stage == 0);
    assert(samples == MPU6050_GYRO_BIAS_SAMPLES && fabsf(imu.gyro_z_bias_lsb + 5) < .001f);
    runtime_phase = true;
    float heading = 0;
    /* Full stationary-calibration driver-to-start path. */
    LineFollow follow;
    const RouteStep steps[] = {{ 0.0f, 1, STOP, 40, 6.0f, 0, false, 0.0f }};
    OdometryCalibration geometry = {LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,1560,1560,WHEEL_TRACK_CM,-1,1,true};
    line_follow_init(&follow,geometry,steps,1,NULL,NULL);
    for (unsigned i = 0; i < LINE_CONFIRM_SAMPLES; ++i) {
        assert(update_one_burst(&imu,&heading));
        line_follow_update_heading(&follow,gray_classify(0x18,true,0),
            (EncoderCounts){30000,30000},(i+1U)*5U,.005f,
            i == LINE_CONFIRM_SAMPLES-1U,true,heading);
    }
    assert(follow.state == LINE_TRACKING && follow.start_result == LINE_START_ACCEPTED);
    assert(follow.command.enabled);
    for (unsigned i = 0; i < 2000; ++i)
        assert(update_one_burst(&imu, &heading));
    assert(fabsf(heading) < .00001f); /* No phantom 59.5 deg/s while stationary. */
    stationary_raw = 1635; /* Bias -5 + 100 deg/s for 0.9 seconds. */
    for (unsigned i = 0; i < 180; ++i)
        assert(update_one_burst(&imu, &heading));
    assert(fabsf(heading - MPU6050_YAW_SIGN * 1.5707963f) < .0001f);
    float saved_heading = heading;
    stationary_raw = 20000; /* ~1220 deg/s (~21.3 rad/s) valid under +-2000 deg/s range */
    assert(update_one_burst(&imu, &heading) && heading != saved_heading);
    saved_heading = heading;
    stationary_raw = INT16_MAX;
    assert(!update_one_burst(&imu, &heading) && heading == saved_heading);
    stationary_raw = 32500; /* > 34 rad/s full-scale guard */
    assert(!update_one_burst(&imu, &heading) && heading == saved_heading);
    scenario = 3;
    assert(!update_one_burst(&imu, &heading));
    line_follow_update_heading(&follow,gray_classify(0x18,true,0),
        (EncoderCounts){30000,30000},20,.005f,false,false,heading);
    assert(follow.command.enabled && follow.heading_source==HEADING_ENCODER &&
           follow.heading_fallback_reason==HEADING_FALLBACK_DATA);
    assert(fabsf(follow.odometry.heading_rad)<.00001f);
    /* 每个运行期周期恰好一次读事务；本夹具没有 I2C 失败，因此不应有重试。 */
    assert(runtime_read_transactions == update_calls);
    assert(imu.update_retry_count == 0U);
#if MPU6050_PITCH_STOP_ENABLED
    /* 3D 重力投影补偿测试：模拟 15.25° 安装倾角 + 三轴不同零偏，验证 90° 偏航精确积分与俯仰串扰归零。 */
    {
        const unsigned yaw_ax = MPU6050_YAW_AXIS;
        const unsigned tilt_ax = (yaw_ax + 2U) % 3U;
        const float cos_t = 0.964758f;
        const float sin_t = 0.263137f;
        const int16_t bias[3] = { 49, 20, -15 };
        mock_accel[0] = mock_accel[1] = mock_accel[2] = 0;
        mock_accel[yaw_ax] = (int16_t)lroundf(cos_t * 16384.0f);
        mock_accel[tilt_ax] = (int16_t)lroundf(sin_t * 16384.0f);
        mock_gyro[0] = bias[0];
        mock_gyro[1] = bias[1];
        mock_gyro[2] = bias[2];
        scenario = 22;
        samples = 0;
        runtime_phase = false;
        assert(mpu6050_init(&imu) && imu.ready && imu.yaw_axis_projected);
        runtime_phase = true;
        heading = 0.0f;
        /* 静止 1 s 零漂移 */
        for (unsigned i = 0; i < 200U; ++i)
            assert(update_one_burst(&imu, &heading));
        assert(fabsf(heading) < 0.0001f);
        /* 绕真正竖直重力轴右转 100 deg/s × 0.9 s = 90°（+1.5708 rad） */
        const float yaw_lsb_100dps = (float)MPU6050_YAW_SIGN * 1640.0f;
        mock_gyro[0] = bias[0];
        mock_gyro[1] = bias[1];
        mock_gyro[2] = bias[2];
        mock_gyro[yaw_ax] = (int16_t)lroundf((float)bias[yaw_ax] + yaw_lsb_100dps * cos_t);
        mock_gyro[tilt_ax] = (int16_t)lroundf((float)bias[tilt_ax] + yaw_lsb_100dps * sin_t);
        for (unsigned i = 0; i < 180U; ++i)
            assert(update_one_burst(&imu, &heading));
        assert(fabsf(heading - 1.5707963f) < 0.003f);
        /* 纯俯仰/滚转角速度（垂直于重力向量）：不得串扰偏航角 */
        float before_pitch = heading;
        mock_gyro[0] = bias[0];
        mock_gyro[1] = bias[1];
        mock_gyro[2] = bias[2];
        mock_gyro[yaw_ax] = (int16_t)lroundf((float)bias[yaw_ax] - 2000.0f * sin_t);
        mock_gyro[tilt_ax] = (int16_t)lroundf((float)bias[tilt_ax] + 2000.0f * cos_t);
        for (unsigned i = 0; i < 40U; ++i)
            assert(update_one_burst(&imu, &heading));
        assert(fabsf(heading - before_pitch) < 0.002f);
    }
#endif
    puts("PASS: MPU stationary median calibration and movement rejection; centered-line button START accepted; spike rejection; probe/bus faults; stationary/90deg integration; 3D gravity yaw projection; one I2C burst per control cycle");
    return 0;
}
