#include "mpu6050.h"
#include "fast_math.h"
#include "board_config.h"
#include "control_config.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

#if MPU6050_ENABLED
/* MPU6050 gyro: ±2000 dps = 16.4 LSB/(degree/s). DLPF=MPU6050_DLPF_CFG (default 2 => ~98 Hz);
 * sample-rate divider 0 => 1 kHz gyro output. No magnetometer or absolute yaw. */
#if MPU6050_DLPF_CFG < 1U || MPU6050_DLPF_CFG > 6U
#error "MPU6050_DLPF_CFG must be in 1..6 for 1 kHz internal gyro output"
#endif
#define MPU_REG_SMPLRT_DIV    0x19U
#define MPU_REG_CONFIG        0x1AU
#define MPU_REG_ACCEL_CONFIG  0x1CU
#define MPU_REG_GYRO_CONFIG   0x1BU
#define MPU_REG_INT_STATUS    0x3AU
#define MPU_REG_ACCEL_XOUT_H  0x3BU
#define MPU_REG_GYRO_XOUT_H   0x43U
#define MPU_REG_GYRO_ZOUT_H   0x47U
#define MPU_REG_PWR_MGMT_1    0x6BU
#define MPU_REG_WHO_AM_I      0x75U
#define MPU_GYRO_LSB_PER_DPS  16.4f
#define MPU_ACCEL_LSB_PER_G   16384.0f
#define DEG_TO_RAD            0.017453292519943295f
/* 单次 15 字节连读（0x3A..0x48）同时覆盖 INT_STATUS + ACCEL_X/Y/Z + TEMP + GYRO_X/Y/Z，
 * 支持任意三轴映射（MPU6050_YAW_AXIS / MPU6050_FWD_AXIS）且每周期仅一次 I2C 事务。 */
#define MPU_BURST_ACCEL_OFFSET  (MPU_REG_ACCEL_XOUT_H - MPU_REG_INT_STATUS) /* 1 */
#define MPU_BURST_GYRO_X_OFFSET (MPU_REG_GYRO_XOUT_H - MPU_REG_INT_STATUS)  /* 9 */
#define MPU_BURST_GYRO_Z_OFFSET (MPU_REG_GYRO_ZOUT_H - MPU_REG_INT_STATUS)  /* 13 */
#define MPU_RUNTIME_BURST_LEN   (MPU_BURST_GYRO_Z_OFFSET + 2U)              /* 15 */
typedef char mpu_burst_layout_check[
    (MPU_RUNTIME_BURST_LEN == 15U && MPU_BURST_ACCEL_OFFSET == 1U &&
     MPU_BURST_GYRO_X_OFFSET == 9U && MPU_BURST_GYRO_Z_OFFSET == 13U) ? 1 : -1];

static int16_t signed_word(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)((uint16_t)bytes[0] << 8U) | bytes[1]);
}
static bool read_reg(Mpu6050 *imu, uint8_t reg, uint8_t *data, uint16_t count)
{
    HAL_StatusTypeDef status=HAL_I2C_Mem_Read(&imu->i2c, imu->address_7bit << 1U, reg,
                            I2C_MEMADD_SIZE_8BIT, data, count,
                            imu->ready ? MPU6050_I2C_TIMEOUT_MS : MPU6050_INIT_I2C_TIMEOUT_MS);
    imu->last_i2c_status=(uint32_t)status;
    imu->last_i2c_error=HAL_I2C_GetError(&imu->i2c);
    return status==HAL_OK;
}

static bool write_reg(Mpu6050 *imu, uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef status=HAL_I2C_Mem_Write(&imu->i2c, imu->address_7bit << 1U, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1,
                             imu->ready ? MPU6050_I2C_TIMEOUT_MS : MPU6050_INIT_I2C_TIMEOUT_MS);
    imu->last_i2c_status=(uint32_t)status;
    imu->last_i2c_error=HAL_I2C_GetError(&imu->i2c);
    return status==HAL_OK;
}

static bool bus_level(uint16_t pin, GPIO_PinState level)
{
    for(uint32_t wait=0;wait<MPU6050_BUS_WAIT_MS;++wait) {
        if(HAL_GPIO_ReadPin(IMU_I2C_PORT,pin)==level) return true;
        HAL_Delay(1);
    }
    return HAL_GPIO_ReadPin(IMU_I2C_PORT,pin)==level;
}
static bool bus_drive(uint16_t pin, GPIO_PinState level)
{
    HAL_GPIO_WritePin(IMU_I2C_PORT,pin,level);
    HAL_Delay(MPU6050_BUS_EDGE_MS);
    return bus_level(pin,level);
}
/* Startup only. ST ES096 2.8.7: APB reset alone cannot unlock the F1
 * analog filter. Generate SDA/SCL transitions before resetting I2C.
 * Also clock out an interrupted slave transaction, at most nine pulses. */
static bool recover_bus(Mpu6050 *imu)
{
    ++imu->bus_recovery_count;
    __HAL_I2C_DISABLE(&imu->i2c);
    HAL_GPIO_WritePin(IMU_I2C_PORT,IMU_I2C_SCL_PIN|IMU_I2C_SDA_PIN,GPIO_PIN_SET);
    GPIO_InitTypeDef gpio={0};
    gpio.Pin=IMU_I2C_SCL_PIN|IMU_I2C_SDA_PIN;
    gpio.Mode=GPIO_MODE_OUTPUT_OD;gpio.Pull=GPIO_NOPULL;gpio.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IMU_I2C_PORT,&gpio);
    HAL_Delay(MPU6050_BUS_EDGE_MS);
    bool ok=bus_level(IMU_I2C_SCL_PIN,GPIO_PIN_SET);
    for(unsigned pulse=0;ok && pulse<9 &&
        HAL_GPIO_ReadPin(IMU_I2C_PORT,IMU_I2C_SDA_PIN)==GPIO_PIN_RESET;++pulse)
        ok=bus_drive(IMU_I2C_SCL_PIN,GPIO_PIN_RESET) &&
           bus_drive(IMU_I2C_SCL_PIN,GPIO_PIN_SET);
    ok=ok && bus_level(IMU_I2C_SDA_PIN,GPIO_PIN_SET);
    if(ok) ok=bus_drive(IMU_I2C_SDA_PIN,GPIO_PIN_RESET) &&
              bus_drive(IMU_I2C_SCL_PIN,GPIO_PIN_RESET) &&
              bus_drive(IMU_I2C_SCL_PIN,GPIO_PIN_SET) &&
              bus_drive(IMU_I2C_SDA_PIN,GPIO_PIN_SET);
    /* Release even on failure; never drive the shared bus push-pull. */
    HAL_GPIO_WritePin(IMU_I2C_PORT,gpio.Pin,GPIO_PIN_SET);
    imu->bus_line_mask=(HAL_GPIO_ReadPin(IMU_I2C_PORT,IMU_I2C_SCL_PIN)==GPIO_PIN_SET?1U:0U) |
                       (HAL_GPIO_ReadPin(IMU_I2C_PORT,IMU_I2C_SDA_PIN)==GPIO_PIN_SET?2U:0U);
    gpio.Mode=GPIO_MODE_AF_OD;HAL_GPIO_Init(IMU_I2C_PORT,&gpio);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    return ok;
}

static bool read_gyro_yaw(Mpu6050 *imu, int16_t *raw)
{
    uint8_t bytes[6];
    if (!read_reg(imu, MPU_REG_GYRO_XOUT_H, bytes, sizeof(bytes))) return false;
    imu->gyro_raw[0] = signed_word(&bytes[0]);
    imu->gyro_raw[1] = signed_word(&bytes[2]);
    imu->gyro_raw[2] = signed_word(&bytes[4]);
    *raw = imu->gyro_raw[MPU6050_YAW_AXIS];
    return true;
}
/* 运行期有界重试：只在本轮之前没有失败链时多试一次，短暂 NACK 可在同一
 * 控制周期恢复；持续超时则退化为每周期一次 2 ms 尝试，不叠加阻塞。 */
static bool runtime_read(Mpu6050 *imu, uint8_t reg, uint8_t *data, uint16_t count)
{
    uint32_t attempts = 1U;
    if (imu->update_fail_streak == 0U) attempts += MPU6050_RUNTIME_READ_RETRIES;
    for (uint32_t attempt = 0; attempt < attempts; ++attempt) {
        if (read_reg(imu, reg, data, count)) return true;
        if (attempt + 1U < attempts) ++imu->update_retry_count;
    }
    return false;
}
static Mpu6050Sample record_sample(Mpu6050 *imu, Mpu6050Sample result)
{
    imu->update_result = (uint8_t)result;
    if (result == MPU6050_SAMPLE_FAULT_I2C || result == MPU6050_SAMPLE_FAULT_DATA) {
        if (imu->update_fail_streak < UINT8_MAX) ++imu->update_fail_streak;
        ++imu->update_fault_count;
    } else if (result == MPU6050_SAMPLE_OK) {
        imu->update_fail_streak = 0;
        ++imu->update_ok_count;
    } else {
        /* STALE 既不是故障也不是“健康证据”：不清零失败链，避免
         * “失败/无新样本”交替时永远得不到确认；正常采样相位下一帧就是 OK。 */
        ++imu->update_stale_count;
    }
    return result;
}
/* 2026-11-29 现场实测：本车芯片 WHO_AM_I 回 0x74（MPU-6515），不是 0x68。
 * 65xx 家族与 MPU6050 的寄存器映射和量程编码完全一致（SMPLRT_DIV/CONFIG/
 * GYRO_CONFIG/ACCEL_CONFIG/数据寄存器），±2000 dps = 0x18 且 16.4 LSB/(°/s)、
 * ±2 g = 0x00 且 16384 LSB/g，所以放行这些 ID 不需要改任何换算；
 * 未知 ID 仍然拒绝，避免拿错误的量程去做积分。 */
static bool who_am_i_supported(uint8_t who)
{
    return who == 0x68U || /* MPU6050 */
           who == 0x70U || /* MPU6500 */
           who == 0x71U || /* MPU9250 */
           who == 0x73U || /* MPU9255 */
           who == 0x74U;   /* MPU6515 —— 本车实测值 */
}
#endif

/* ================= 临时现场诊断：软件位翻转 I2C 总线扫描 =================
 * 目的：完全绕开 HAL 与外设，用最慢最鲁棒的方式确认 PB8/PB9 上到底有没有
 * 器件应答。结果写入全局 g_imu_scan（非 static，可用 SWD 按符号地址只读），
 * 不参与任何控制逻辑。
 * 排障结论确认后：把 MPU6050_BUS_SCAN 置 0，或整段删除。
 *
 * g_imu_scan 字段：
 *   bitmap[16]   bit N 置位 = 7-bit 地址 N 回了 ACK
 *   ack_count    本次扫到的 ACK 个数
 *   ack_addr[]/ack_who[]  前 8 个 ACK 地址及其 0x75 回读（读失败为 0xFF）
 *   scl_idle/sda_idle     空闲电平（1 = 3.3 V）
 *   done         扫描已执行
 */
#ifndef MPU6050_BUS_SCAN
#define MPU6050_BUS_SCAN 0 /* 2026-11-29 排障时置 1；现场已确认芯片为 WHO_AM_I=0x74 的 MPU-6515 */
#endif
#if MPU6050_ENABLED && MPU6050_BUS_SCAN
typedef struct {
    uint8_t bitmap[16];
    uint8_t ack_count;
    uint8_t ack_addr[8];
    uint8_t ack_who[8];
    uint8_t scl_idle, sda_idle;
    uint8_t done;
    /* 速度阶梯：同一颗 0x68 在不同位翻转速率下还能不能 ACK（0=fail, 1=ack）。 */
    uint8_t ack68_33k, ack68_100k, ack68_400k;
    uint8_t who68_100k, who68_400k;
} ImuBusScan;

ImuBusScan g_imu_scan;

static uint32_t bb_loops = 80U; /* 半周期忙等次数：80≈33 kHz，25≈100 kHz，8≈400 kHz */
static void bb_delay(void) { for (volatile uint32_t i = 0U; i < bb_loops; ++i) { } }
static void bb_scl(uint8_t v) { HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static void bb_sda(uint8_t v) { HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SDA_PIN, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static uint8_t bb_scl_read(void) { return HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SCL_PIN) == GPIO_PIN_SET; }
static uint8_t bb_sda_read(void) { return HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_SET; }

static void bb_start(void)
{
    bb_sda(1); bb_scl(1); bb_delay();
    bb_sda(0); bb_delay();
    bb_scl(0); bb_delay();
}
static void bb_stop(void)
{
    bb_sda(0); bb_delay();
    bb_scl(1); bb_delay();
    bb_sda(1); bb_delay();
}
/* 返回 1 = 从机回了 ACK。 */
static uint8_t bb_write(uint8_t byte)
{
    for (int i = 7; i >= 0; --i) {
        bb_sda((byte >> i) & 1U); bb_delay();
        bb_scl(1); bb_delay();
        bb_scl(0); bb_delay();
    }
    bb_sda(1); bb_delay();
    bb_scl(1); bb_delay();
    uint8_t ack = (uint8_t)!bb_sda_read();
    bb_scl(0); bb_delay();
    return ack;
}
static uint8_t bb_read(uint8_t ack)
{
    uint8_t value = 0U;
    bb_sda(1);
    for (int i = 7; i >= 0; --i) {
        bb_delay(); bb_scl(1); bb_delay();
        value = (uint8_t)((value << 1) | (bb_sda_read() ? 1U : 0U));
        bb_scl(0); bb_delay();
    }
    bb_sda(ack ? 0U : 1U); bb_delay();
    bb_scl(1); bb_delay();
    bb_scl(0); bb_delay();
    return value;
}
/* 最多 9 个时钟把可能被拉住的从机敲完，再补 STOP。 */
static void bb_recover(void)
{
    bb_sda(1);
    for (unsigned i = 0U; i < 9U && !bb_sda_read(); ++i) {
        bb_scl(1); bb_delay();
        bb_scl(0); bb_delay();
    }
    bb_stop();
}

/* 只探测一个地址能否 ACK，可选顺带回读 WHO_AM_I(0x75)。 */
static uint8_t bb_probe(uint8_t addr, uint8_t *who)
{
    uint8_t ack;
    bb_start();
    ack = bb_write((uint8_t)(addr << 1));
    if (ack && who != NULL) {
        uint8_t value = 0xFFU;
        if (bb_write(0x75U)) {
            bb_start();
            if (bb_write((uint8_t)((addr << 1) | 1U))) value = bb_read(0U);
        }
        *who = value;
    }
    bb_stop();
    return ack;
}

static void mpu6050_bus_scan(void)
{
    memset(&g_imu_scan, 0, sizeof(g_imu_scan));
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    I2C1->CR1 &= ~I2C_CR1_PE; /* 关掉外设，避免与位翻转抢引脚 */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(IMU_I2C_PORT, gpio.Pin, GPIO_PIN_SET);
    HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    HAL_Delay(5U); /* 让上拉把两条线拉稳再判空闲电平 */
    bb_recover();
    g_imu_scan.scl_idle = bb_scl_read();
    g_imu_scan.sda_idle = bb_sda_read();

    for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
        bb_start();
        if (!bb_write((uint8_t)(addr << 1))) {
            bb_stop();
            continue;
        }
        uint8_t who = 0xFFU;
        if (bb_write(0x75U)) { /* MPU6050 WHO_AM_I */
            bb_start();
            if (bb_write((uint8_t)((addr << 1) | 1U))) who = bb_read(0U);
        }
        bb_stop();
        if (g_imu_scan.ack_count < 8U) {
            g_imu_scan.ack_addr[g_imu_scan.ack_count] = addr;
            g_imu_scan.ack_who[g_imu_scan.ack_count] = who;
        }
        g_imu_scan.bitmap[addr >> 3] |= (uint8_t)(1U << (addr & 7U));
        ++g_imu_scan.ack_count;
    }
    /* 速度阶梯：0x68 在 ~33 kHz / ~100 kHz / ~400 kHz 下逐级试探，
     * 判断“谈不通”到底是总线上升沿余量不足，还是 F1 的 I2C 外设本身的问题。 */
    g_imu_scan.ack68_33k = (g_imu_scan.bitmap[0x68U >> 3] & (1U << (0x68U & 7U))) ? 1U : 0U;
    bb_loops = 25U;
    g_imu_scan.ack68_100k = bb_probe(0x68U, &g_imu_scan.who68_100k);
    bb_loops = 8U;
    g_imu_scan.ack68_400k = bb_probe(0x68U, &g_imu_scan.who68_400k);
    bb_loops = 80U;
    g_imu_scan.done = 1U;

    /* 释放总线并复位外设，交回正常初始化流程。 */
    HAL_GPIO_WritePin(IMU_I2C_PORT, gpio.Pin, GPIO_PIN_SET);
    gpio.Mode = GPIO_MODE_AF_OD;
    HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
}
#endif

static bool mpu6050_init_once(Mpu6050 *imu)
{
    memset(imu, 0, sizeof(*imu));
#if !MPU6050_ENABLED
    return false;
#else
    if ((MPU6050_YAW_SIGN != 1 && MPU6050_YAW_SIGN != -1) ||
        (MPU6050_ADDRESS_7BIT != 0x68U && MPU6050_ADDRESS_7BIT != 0x69U) ||
        MPU6050_PROBE_ATTEMPTS == 0U || MPU6050_CALIBRATION_ATTEMPTS == 0U ||
        MPU6050_GYRO_BIAS_SAMPLES < 2U || MPU6050_GYRO_CALIBRATION_MS == 0U) return false;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_AFIO_REMAP_I2C1_ENABLE();
    /* Reset the old peripheral state before bounded GPIO bus recovery below. */
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IMU_I2C_PORT, &gpio);

    imu->i2c.Instance = I2C1;
    imu->i2c.Init.ClockSpeed = MPU6050_I2C_CLOCK_HZ;
    imu->i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    imu->i2c.Init.OwnAddress1 = 0;
    imu->i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    imu->i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    imu->i2c.Init.OwnAddress2 = 0;
    imu->i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    imu->i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_Delay(MPU6050_POWER_SETTLE_MS);
    imu->init_failure_stage = 9;
    if(!recover_bus(imu)) return false;
    imu->init_failure_stage = 1;
    if (HAL_I2C_Init(&imu->i2c) != HAL_OK) return false;
#if !defined(HOST_UNIT_TEST) && defined(STM32F1)
    {
        static DMA_HandleTypeDef s_i2c_rx_dma;
        __HAL_RCC_DMA1_CLK_ENABLE();
        s_i2c_rx_dma.Instance = DMA1_Channel7;
        s_i2c_rx_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
        s_i2c_rx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
        s_i2c_rx_dma.Init.MemInc = DMA_MINC_ENABLE;
        s_i2c_rx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        s_i2c_rx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
        s_i2c_rx_dma.Init.Mode = DMA_NORMAL;
        s_i2c_rx_dma.Init.Priority = DMA_PRIORITY_HIGH;
        if (HAL_DMA_Init(&s_i2c_rx_dma) != HAL_OK) return false;
        __HAL_LINKDMA(&imu->i2c, hdmarx, s_i2c_rx_dma);
        HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1U, 0U);
        HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1U, 0U);
        HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
        HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 1U, 0U);
        HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
    }
#endif

    imu->init_failure_stage = 2;
    /* WHO_AM_I stays 0x68 regardless of AD0. Try both possible bus addresses. */
    bool found = false;
    for (uint32_t attempt = 0; attempt < MPU6050_PROBE_ATTEMPTS && !found; ++attempt) {
        for (unsigned alternate = 0; alternate < 2; ++alternate) {
            imu->address_7bit = alternate ? (MPU6050_ADDRESS_7BIT ^ 1U) : MPU6050_ADDRESS_7BIT;
            uint8_t who = 0;
            bool read_ok=read_reg(imu, MPU_REG_WHO_AM_I, &who, 1);
            imu->last_who_am_i=who;
            if (read_ok && who_am_i_supported(who)) {
                found = true;
                break;
            }
        }
        if (!found && attempt + 1U < MPU6050_PROBE_ATTEMPTS) {
            imu->init_failure_stage = 8;
            if (HAL_I2C_DeInit(&imu->i2c) != HAL_OK) return false;
            imu->init_failure_stage = 9;
            if(!recover_bus(imu)) return false;
            imu->init_failure_stage = 1;
            if (HAL_I2C_Init(&imu->i2c) != HAL_OK) return false;
            imu->init_failure_stage = 2;
            HAL_Delay(MPU6050_PROBE_RETRY_MS);
        }
    }
    if (!found) return false;
    imu->init_failure_stage = 3;
    if (!write_reg(imu, MPU_REG_PWR_MGMT_1, 0x01U) ||
        !write_reg(imu, MPU_REG_CONFIG, (uint8_t)MPU6050_DLPF_CFG) ||
        !write_reg(imu, MPU_REG_SMPLRT_DIV, 0x00U) ||
#if MPU6050_PITCH_STOP_ENABLED
        !write_reg(imu, MPU_REG_ACCEL_CONFIG, 0x00U) || /* ±2g */
#endif
        !write_reg(imu, MPU_REG_GYRO_CONFIG, MPU6050_GYRO_CONFIG_2000DPS)) return false;

    /* Only during startup, with motors already disabled. User must keep the car still.
     * HAL_Delay never runs inside the time-critical control task. */
    HAL_Delay(MPU6050_GYRO_SETTLE_MS);
    /* Never integrate with an assumed scale after a configuration mismatch. */
    imu->init_failure_stage = 6;
    uint8_t config;
    if (!read_reg(imu, MPU_REG_GYRO_CONFIG, &config, 1) || config != MPU6050_GYRO_CONFIG_2000DPS)
        return false;
    /* Discard the already-latched sample; each calibration read below must be fresh. */
    imu->init_failure_stage = 4;
    uint8_t status;
    if (!read_reg(imu, MPU_REG_INT_STATUS, &status, 1)) return false;
    /* Independent bounded windows while motors remain disabled. A rejected
     * window never supplies a bias; bus failures remain immediate failures. */
    int16_t samples[3][MPU6050_GYRO_BIAS_SAMPLES];
    for (uint32_t attempt = 0; attempt < MPU6050_CALIBRATION_ATTEMPTS; ++attempt) {
        imu->calibration_attempts = attempt + 1U;
        imu->init_failure_stage = 4;
        for (uint32_t i = 0; i < MPU6050_GYRO_BIAS_SAMPLES; ++i) {
            HAL_Delay(MPU6050_GYRO_CALIBRATION_MS);
            int16_t sample;
            if (!read_reg(imu, MPU_REG_INT_STATUS, &status, 1) || !(status & 0x01U) ||
                !read_gyro_yaw(imu, &sample)) return false;
            imu->gyro_z_raw = sample;
            for (unsigned axis = 0; axis < 3U; ++axis) {
                int16_t v = imu->gyro_raw[axis];
                uint32_t j = i;
                while (j > 0 && samples[axis][j - 1U] > v) {
                    samples[axis][j] = samples[axis][j - 1U];
                    --j;
                }
                samples[axis][j] = v;
            }
        }
        uint32_t middle = MPU6050_GYRO_BIAS_SAMPLES / 2U;
        for (unsigned axis = 0; axis < 3U; ++axis) {
            imu->gyro_bias_lsb[axis] = MPU6050_GYRO_BIAS_SAMPLES % 2U
                ? (float)samples[axis][middle]
                : 0.5f * ((float)samples[axis][middle - 1U] + (float)samples[axis][middle]);
        }
        const int16_t *yaw_samples = samples[MPU6050_YAW_AXIS];
        imu->gyro_z_bias_lsb = imu->gyro_bias_lsb[MPU6050_YAW_AXIS];
        imu->gyro_z_calibration_span_lsb =
            (float)((int32_t)yaw_samples[MPU6050_GYRO_BIAS_SAMPLES - 1U] - yaw_samples[0]);
        imu->init_failure_stage = 7;
        uint32_t trim = MPU6050_GYRO_BIAS_SAMPLES / 20U;
        imu->gyro_z_calibration_central_span_lsb =
            (float)yaw_samples[MPU6050_GYRO_BIAS_SAMPLES - 1U - trim] - yaw_samples[trim];
        if (fabsf(imu->gyro_z_bias_lsb) > MPU6050_CALIBRATION_MAX_BIAS_LSB ||
            imu->gyro_z_calibration_central_span_lsb > MPU6050_CALIBRATION_MAX_CENTRAL_SPAN_LSB) continue;
        imu->yaw_axis_projected = false;
#if MPU6050_PITCH_STOP_ENABLED
        /* Static 3D gravity baseline: auto-adapts to upright, inverted, or tilted vertical mounting. */
        uint8_t gravity[14];
        if (read_reg(imu, MPU_REG_ACCEL_XOUT_H, gravity, sizeof(gravity))) {
            float accel[3] = {
                signed_word(&gravity[0]) / MPU_ACCEL_LSB_PER_G,
                signed_word(&gravity[2]) / MPU_ACCEL_LSB_PER_G,
                signed_word(&gravity[4]) / MPU_ACCEL_LSB_PER_G
            };
            if (tilt_guard_set_baseline(&imu->pitch_guard, accel[0], accel[1], accel[2])) {
                imu->accel_x_baseline_g = (float)MPU6050_FWD_SIGN * accel[MPU6050_FWD_AXIS];
                imu->accel_baseline_valid = true;
                float g_unit[3] = {
                    imu->pitch_guard.base_x_g,
                    imu->pitch_guard.base_y_g,
                    imu->pitch_guard.base_z_g
                };
                /* 将三轴陀螺投影到上电重力单位向量，消除安装倾角引起的 cos(θ) 比例误差与俯仰串扰；
                 * 仅在重力主轴分量 >= 0.5（倾角 <= 60°）时启用，确保投影符号与 MPU6050_YAW_SIGN 严格一致。 */
                if (fabsf(g_unit[MPU6050_YAW_AXIS]) >= 0.5f) {
                    float align = (g_unit[MPU6050_YAW_AXIS] >= 0.0f)
                                      ? (float)MPU6050_YAW_SIGN
                                      : -(float)MPU6050_YAW_SIGN;
                    for (unsigned axis = 0; axis < 3U; ++axis)
                        imu->yaw_axis_vec[axis] = align * g_unit[axis];
                    imu->yaw_axis_projected = true;
                }
            }
        }
#endif
        imu->ready = true;
        imu->init_failure_stage = 0;
        return true;
    }
    return false;
#endif
}

bool mpu6050_init(Mpu6050 *imu)
{
#if !MPU6050_ENABLED
    return mpu6050_init_once(imu);
#else
#if MPU6050_BUS_SCAN
    /* 临时诊断：先确认 PB8/PB9 上有没有器件，再走正常 HAL 初始化。 */
    mpu6050_bus_scan();
#endif
    uint32_t recoveries=0;
    for (uint32_t attempt = 1; attempt <= MPU6050_INIT_ATTEMPTS; ++attempt) {
        bool ok = mpu6050_init_once(imu);
        recoveries+=imu->bus_recovery_count;
        imu->bus_recovery_count=recoveries;
        imu->init_attempts = attempt;
        if (ok) return true;
        /* Invalid configuration or exhausted stationary windows are not bus faults. */
        if (imu->init_failure_stage == 0 || imu->init_failure_stage == 7 || imu->init_failure_stage == 8 ||
            attempt == MPU6050_INIT_ATTEMPTS) return false;
        if (HAL_I2C_DeInit(&imu->i2c) != HAL_OK) {
            imu->init_failure_stage = 8;
            return false;
        }
        __HAL_RCC_I2C1_FORCE_RESET();
        __HAL_RCC_I2C1_RELEASE_RESET();
        HAL_Delay(MPU6050_INIT_RETRY_MS);
    }
    return false;
#endif
}

static Mpu6050Sample process_burst(Mpu6050 *imu, const uint8_t *burst, float dt, float *heading_rad)
{
    /* 1 kHz sensor samples vs control loop: DATA_RDY may not be set yet.
     * 这不是失效：保持上一帧航向与角速度，等下一个控制周期再取新样本。 */
    if (!(burst[0] & 0x01U)) {
        imu->update_stale_s += dt;
        if (imu->update_stale_s * 1000.0f >= (float)MPU6050_STALE_TIMEOUT_MS) {
            /* 长时间没有任何新样本说明传感器已停摆，按数据失效处理。 */
            imu->update_stale_s = 0.0f;
            imu->gyro_z_rate_rad_s = 0.0f;
            return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
        }
        return record_sample(imu, MPU6050_SAMPLE_STALE);
    }
    imu->update_stale_s = 0.0f;
    imu->gyro_raw[0] = signed_word(&burst[MPU_BURST_GYRO_X_OFFSET]);
    imu->gyro_raw[1] = signed_word(&burst[MPU_BURST_GYRO_X_OFFSET + 2U]);
    imu->gyro_raw[2] = signed_word(&burst[MPU_BURST_GYRO_X_OFFSET + 4U]);
    int16_t raw = imu->gyro_raw[MPU6050_YAW_AXIS];
#if MPU6050_PITCH_STOP_ENABLED
    float accel[3] = {
        signed_word(&burst[MPU_BURST_ACCEL_OFFSET]) / MPU_ACCEL_LSB_PER_G,
        signed_word(&burst[MPU_BURST_ACCEL_OFFSET + 2U]) / MPU_ACCEL_LSB_PER_G,
        signed_word(&burst[MPU_BURST_ACCEL_OFFSET + 4U]) / MPU_ACCEL_LSB_PER_G
    };
    if (!tilt_guard_update(&imu->pitch_guard, accel[0], accel[1], accel[2], dt)) {
        imu->gyro_z_rate_rad_s = 0.0f;
        return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
    }
    float norm_sq = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];
    if (imu->accel_baseline_valid &&
        norm_sq >= (MPU6050_PITCH_MIN_G * MPU6050_PITCH_MIN_G) &&
        norm_sq <= (MPU6050_PITCH_MAX_G * MPU6050_PITCH_MAX_G) &&
        imu->pitch_guard.pitch_deg <= BRAKING_IMU_TILT_LIMIT_DEG) {
        float fwd_g = (float)MPU6050_FWD_SIGN * accel[MPU6050_FWD_AXIS];
        imu->accel_x_cm_s2 = BRAKING_IMU_ACCEL_SIGN * (fwd_g - imu->accel_x_baseline_g) * 981.0f;
        imu->accel_valid = true;
    }
#endif
    bool saturated = (raw == INT16_MIN || raw == INT16_MAX);
    float yaw_lsb;
    if (imu->yaw_axis_projected) {
        yaw_lsb = 0.0f;
        for (unsigned axis = 0; axis < 3U; ++axis) {
            if (fabsf(imu->yaw_axis_vec[axis]) > 0.05f &&
                (imu->gyro_raw[axis] == INT16_MIN || imu->gyro_raw[axis] == INT16_MAX)) {
                saturated = true;
            }
            yaw_lsb += imu->yaw_axis_vec[axis] *
                       ((float)imu->gyro_raw[axis] - imu->gyro_bias_lsb[axis]);
        }
    } else {
        yaw_lsb = (float)MPU6050_YAW_SIGN * ((float)raw - imu->gyro_z_bias_lsb);
    }
    float rate = yaw_lsb / MPU_GYRO_LSB_PER_DPS * DEG_TO_RAD;
    if (!isfinite(rate) || fabsf(rate) > MPU6050_MAX_YAW_RATE_RAD_S || saturated) {
        imu->gyro_z_rate_rad_s = 0.0f;
        return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
    }
    float next = imu->heading_rad + rate * dt;
    if (!isfinite(next)) {
        imu->gyro_z_rate_rad_s = 0.0f;
        return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
    }
    imu->gyro_z_raw = raw;
    imu->gyro_z_rate_rad_s = rate;
    imu->heading_rad = next;
    *heading_rad = next;
    return record_sample(imu, MPU6050_SAMPLE_OK);
}

Mpu6050Sample mpu6050_update_sample(Mpu6050 *imu, float dt, float *heading_rad)
{
#if !MPU6050_ENABLED
    (void)imu;
    (void)dt;
    (void)heading_rad;
    return MPU6050_SAMPLE_FAULT_DATA;
#else
    if (imu == NULL || heading_rad == NULL) return MPU6050_SAMPLE_FAULT_DATA;
    imu->accel_valid = false;
    if (!imu->ready || !isfinite(dt) || dt <= 0.0f ||
        dt > (float)CONTROL_MAX_INTERVAL_MS / 1000.0f) {
        imu->gyro_z_rate_rad_s = 0.0f;
        return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
    }
    /* 从这一行起，任何非 OK 结果都让调用者继续持有上一帧航向；OK 在末尾覆盖。 */
    *heading_rad = imu->heading_rad;
    /* 单次事务：INT_STATUS + 14 字节载荷（加速度/温度/陀螺），地址自动递增。
     * 每周期最多一次阻塞读，最坏 1×MPU6050_I2C_TIMEOUT_MS。 */
    uint8_t burst[MPU_RUNTIME_BURST_LEN];
    if (!runtime_read(imu, MPU_REG_INT_STATUS, burst, sizeof(burst)))
        return record_sample(imu, MPU6050_SAMPLE_FAULT_I2C);
    return process_burst(imu, burst, dt, heading_rad);
#endif
}

#if !defined(HOST_UNIT_TEST) && defined(STM32F1)
enum { MPU_DMA_IDLE = 0, MPU_DMA_BUSY = 1, MPU_DMA_DONE = 2, MPU_DMA_ERR = 3 };
static Mpu6050 *s_dma_imu = NULL;
static uint8_t s_dma_burst[MPU_RUNTIME_BURST_LEN];
static volatile uint8_t s_dma_state = MPU_DMA_IDLE;

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (s_dma_imu && hi2c == &s_dma_imu->i2c) s_dma_state = MPU_DMA_DONE;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (s_dma_imu && hi2c == &s_dma_imu->i2c) s_dma_state = MPU_DMA_ERR;
}

void mpu6050_i2c_ev_irq(void)
{
    if (s_dma_imu) HAL_I2C_EV_IRQHandler(&s_dma_imu->i2c);
}

void mpu6050_i2c_er_irq(void)
{
    if (s_dma_imu) HAL_I2C_ER_IRQHandler(&s_dma_imu->i2c);
}

void mpu6050_dma_rx_irq(void)
{
    if (s_dma_imu && s_dma_imu->i2c.hdmarx) HAL_DMA_IRQHandler(s_dma_imu->i2c.hdmarx);
}

void mpu6050_start_sample_async(Mpu6050 *imu)
{
#if MPU6050_ENABLED
    if (!imu || !imu->ready) return;
    s_dma_imu = imu;
    s_dma_state = MPU_DMA_BUSY;
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read_DMA(
        &imu->i2c, (uint16_t)(imu->address_7bit << 1U), MPU_REG_INT_STATUS,
        I2C_MEMADD_SIZE_8BIT, s_dma_burst, sizeof(s_dma_burst));
    if (st != HAL_OK) {
        imu->last_i2c_status = (uint32_t)st;
        imu->last_i2c_error = HAL_I2C_GetError(&imu->i2c);
        s_dma_state = MPU_DMA_ERR;
    }
#else
    (void)imu;
#endif
}

Mpu6050Sample mpu6050_finish_sample_async(Mpu6050 *imu, float dt, float *heading_rad)
{
#if !MPU6050_ENABLED
    (void)imu;
    (void)dt;
    (void)heading_rad;
    return MPU6050_SAMPLE_FAULT_DATA;
#else
    if (imu == NULL || heading_rad == NULL) return MPU6050_SAMPLE_FAULT_DATA;
    imu->accel_valid = false;
    if (!imu->ready || !isfinite(dt) || dt <= 0.0f ||
        dt > (float)CONTROL_MAX_INTERVAL_MS / 1000.0f) {
        imu->gyro_z_rate_rad_s = 0.0f;
        return record_sample(imu, MPU6050_SAMPLE_FAULT_DATA);
    }
    *heading_rad = imu->heading_rad;
    uint32_t t0 = HAL_GetTick();
    while (s_dma_state == MPU_DMA_BUSY) {
        if ((uint32_t)(HAL_GetTick() - t0) >= MPU6050_I2C_TIMEOUT_MS) {
            (void)HAL_I2C_Master_Abort_IT(&imu->i2c, (uint16_t)(imu->address_7bit << 1U));
            s_dma_state = MPU_DMA_ERR;
            break;
        }
    }
    if (s_dma_state == MPU_DMA_DONE) {
        s_dma_state = MPU_DMA_IDLE;
        imu->last_i2c_status = HAL_OK;
        imu->last_i2c_error = HAL_I2C_ERROR_NONE;
        return process_burst(imu, s_dma_burst, dt, heading_rad);
    }
    s_dma_state = MPU_DMA_IDLE;
    /* DMA 异常时退回既有有界重试逻辑，保证故障链语义不变。 */
    uint8_t burst[MPU_RUNTIME_BURST_LEN];
    if (!runtime_read(imu, MPU_REG_INT_STATUS, burst, sizeof(burst)))
        return record_sample(imu, MPU6050_SAMPLE_FAULT_I2C);
    return process_burst(imu, burst, dt, heading_rad);
#endif
}
#endif

bool mpu6050_update(Mpu6050 *imu, float dt, float *heading_rad)
{
    return mpu6050_update_sample(imu, dt, heading_rad) == MPU6050_SAMPLE_OK;
}
