#include "gray_driver.h"
#include "board_config.h"

#if GRAY_BUS_MODE == GRAY_BUS_GPIO

bool gray_driver_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pins = {0};
    pins.Mode = GPIO_MODE_INPUT;
    pins.Pull = GRAY_INPUT_PULL;
    pins.Pin = GRAY_A_PINS;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GRAY_B_PINS;
    HAL_GPIO_Init(GPIOB, &pins);
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint8_t *raw_mask)
{
    (void)now_ms;
    if (!raw_mask) return false;
    uint32_t a = GPIOA->IDR;
    uint32_t b = GPIOB->IDR;
    *raw_mask = (uint8_t)((a & 0x3FU) | ((b & 0x03U) << 6U));
    return true;
}

bool gray_driver_healthy(void)
{
    return true;
}

#elif GRAY_BUS_MODE == GRAY_BUS_I2C

/* 独立高速软件 I2C（PA4=SCL, PA5=SDA）：
 * 仅在 GRAY_BUS_MODE == GRAY_BUS_I2C 时编译，与 MPU6050 硬件 I2C1(PB8/PB9) 物理隔离。 */
static bool s_gray_i2c_ok = false;
static uint8_t s_last_mask = 0xFFU;

static void sw_i2c_delay(void)
{
    /* 64 MHz 下约 ~1.2 us 半周期（~400 kHz 级），有界且不依赖 SysTick。 */
    for (volatile uint32_t i = 0; i < 12U; ++i) {
        __NOP();
    }
}

static inline void scl_high(void) { GRAY_I2C_PORT->BSRR = GRAY_I2C_SCL_PIN; }
static inline void scl_low(void)  { GRAY_I2C_PORT->BRR  = GRAY_I2C_SCL_PIN; }
static inline void sda_high(void) { GRAY_I2C_PORT->BSRR = GRAY_I2C_SDA_PIN; }
static inline void sda_low(void)  { GRAY_I2C_PORT->BRR  = GRAY_I2C_SDA_PIN; }
static inline bool sda_read(void) { return (GRAY_I2C_PORT->IDR & GRAY_I2C_SDA_PIN) != 0U; }

static void sw_i2c_start(void)
{
    sda_high();
    scl_high();
    sw_i2c_delay();
    sda_low();
    sw_i2c_delay();
    scl_low();
    sw_i2c_delay();
}

static void sw_i2c_stop(void)
{
    sda_low();
    sw_i2c_delay();
    scl_high();
    sw_i2c_delay();
    sda_high();
    sw_i2c_delay();
}

static bool sw_i2c_write_byte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8U; ++i) {
        if (byte & 0x80U) sda_high();
        else sda_low();
        byte <<= 1U;
        sw_i2c_delay();
        scl_high();
        sw_i2c_delay();
        scl_low();
    }
    sda_high(); /* 释放 SDA 读 ACK */
    sw_i2c_delay();
    scl_high();
    sw_i2c_delay();
    bool ack = !sda_read();
    scl_low();
    sw_i2c_delay();
    return ack;
}

static uint8_t sw_i2c_read_byte(bool send_ack)
{
    uint8_t val = 0U;
    sda_high();
    for (uint8_t i = 0; i < 8U; ++i) {
        sw_i2c_delay();
        scl_high();
        sw_i2c_delay();
        val = (uint8_t)((val << 1U) | (sda_read() ? 1U : 0U));
        scl_low();
    }
    if (send_ack) sda_low();
    else sda_high();
    sw_i2c_delay();
    scl_high();
    sw_i2c_delay();
    scl_low();
    sda_high();
    return val;
}

bool gray_driver_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    scl_high();
    sda_high();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GRAY_I2C_SCL_PIN | GRAY_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GRAY_I2C_PORT, &gpio);
    /* 发送停止条件释放可能卡住的从机总线 */
    sw_i2c_stop();
    uint8_t probe = 0xFFU;
    s_gray_i2c_ok = gray_driver_read(0U, &probe);
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint8_t *raw_mask)
{
    (void)now_ms;
    if (!raw_mask) return false;
    sw_i2c_start();
    bool ok = sw_i2c_write_byte((uint8_t)(GRAY_I2C_ADDR_7BIT << 1U)) &&
              sw_i2c_write_byte((uint8_t)GRAY_I2C_DIGITAL_REG);
    if (ok) {
        sw_i2c_start();
        ok = sw_i2c_write_byte((uint8_t)((GRAY_I2C_ADDR_7BIT << 1U) | 1U));
        if (ok) {
            s_last_mask = sw_i2c_read_byte(false);
        }
    }
    sw_i2c_stop();
    s_gray_i2c_ok = ok;
    *raw_mask = s_last_mask;
    return ok;
}

bool gray_driver_healthy(void)
{
    return s_gray_i2c_ok;
}

#elif GRAY_BUS_MODE == GRAY_BUS_UART

/* 硬件 USART2（PA2=TX, PA3=RX）非阻塞读取：
 * 仅在 GRAY_BUS_MODE == GRAY_BUS_UART 时编译。
 * 默认接受板载 MCU 持续下发的单字节 8 位掩码；若模块带固定帧头，可定义 GRAY_UART_FRAME_HEADER。 */
static UART_HandleTypeDef s_gray_uart;
static bool s_gray_uart_ready = false;
static bool s_gray_uart_ok = false;
static uint8_t s_last_mask = 0xFFU;
static uint32_t s_last_rx_ms = 0U;
#ifdef GRAY_UART_FRAME_HEADER
static bool s_header_seen = false;
#endif

bool gray_driver_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GRAY_UART_TX_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GRAY_UART_PORT, &gpio);

    gpio.Pin = GRAY_UART_RX_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GRAY_UART_PORT, &gpio);

    s_gray_uart.Instance = GRAY_UART_INSTANCE;
    s_gray_uart.Init.BaudRate = GRAY_UART_BAUDRATE;
    s_gray_uart.Init.WordLength = UART_WORDLENGTH_8B;
    s_gray_uart.Init.StopBits = UART_STOPBITS_1;
    s_gray_uart.Init.Parity = UART_PARITY_NONE;
    s_gray_uart.Init.Mode = UART_MODE_TX_RX;
    s_gray_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_gray_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&s_gray_uart) != HAL_OK) {
        s_gray_uart_ready = false;
        return false;
    }
    s_gray_uart_ready = true;
    s_gray_uart_ok = false;
    s_last_mask = 0xFFU;
    s_last_rx_ms = HAL_GetTick();
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint8_t *raw_mask)
{
    if (!raw_mask) return false;
    if (!s_gray_uart_ready) {
        *raw_mask = s_last_mask;
        s_gray_uart_ok = false;
        return false;
    }
    /* 清除可能的溢出/噪声/帧错误标志，避免 USART2 停止接收。 */
    uint32_t sr = GRAY_UART_INSTANCE->SR;
    if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        (void)GRAY_UART_INSTANCE->DR;
    }
    /* 排空当前 RX 寄存器（有界循环最多 8 字节，绝不阻塞 2 ms 控制周期）。 */
    bool got_new = false;
    for (uint8_t n = 0; n < 8U && (GRAY_UART_INSTANCE->SR & USART_SR_RXNE); ++n) {
        uint8_t byte = (uint8_t)(GRAY_UART_INSTANCE->DR & 0xFFU);
#ifdef GRAY_UART_FRAME_HEADER
        if (!s_header_seen) {
            if (byte == (uint8_t)GRAY_UART_FRAME_HEADER) s_header_seen = true;
            continue;
        }
        s_header_seen = false;
#endif
        s_last_mask = byte;
        s_last_rx_ms = now_ms;
        got_new = true;
    }
    if (got_new) {
        s_gray_uart_ok = true;
    } else if ((uint32_t)(now_ms - s_last_rx_ms) > GRAY_UART_STALE_TIMEOUT_MS) {
        s_gray_uart_ok = false;
    }
    *raw_mask = s_last_mask;
    return s_gray_uart_ok;
}

bool gray_driver_healthy(void)
{
    return s_gray_uart_ok;
}

#endif
