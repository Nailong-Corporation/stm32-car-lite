#include "gray_driver.h"
#include "board_config.h"

#if GRAY_BUS_MODE == GRAY_BUS_GPIO || GRAY_BUS_MODE == GRAY_BUS_ADC

static void gray_mux_select_channel(uint8_t ch)
{
    uint16_t set_mask = 0U;
    uint16_t reset_mask = 0U;
    if (ch & 0x01U) set_mask |= GRAY_MUX_S0_PIN; else reset_mask |= GRAY_MUX_S0_PIN;
    if (ch & 0x02U) set_mask |= GRAY_MUX_S1_PIN; else reset_mask |= GRAY_MUX_S1_PIN;
    if (ch & 0x04U) set_mask |= GRAY_MUX_S2_PIN; else reset_mask |= GRAY_MUX_S2_PIN;
    if (ch & 0x08U) set_mask |= GRAY_MUX_S3_PIN; else reset_mask |= GRAY_MUX_S3_PIN;
#if !defined(HOST_UNIT_TEST) && defined(STM32F1)
    GRAY_MUX_SEL_PORT->BSRR = ((uint32_t)reset_mask << 16U) | (uint32_t)set_mask;
#else
    if (reset_mask != 0U) {
        HAL_GPIO_WritePin(GRAY_MUX_SEL_PORT, reset_mask, GPIO_PIN_RESET);
    }
    if (set_mask != 0U) {
        HAL_GPIO_WritePin(GRAY_MUX_SEL_PORT, set_mask, GPIO_PIN_SET);
    }
#endif
}

static void gray_mux_settle_delay(void)
{
#if GRAY_MUX_SETTLE_US > 0U
#if defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk)
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) {
        uint32_t start = DWT->CYCCNT;
        uint32_t wait_cycles = (uint32_t)GRAY_MUX_SETTLE_US * (BOARD_SYSCLK_HZ / 1000000U);
        while ((uint32_t)(DWT->CYCCNT - start) < wait_cycles) {
#if defined(__NOP)
            __NOP();
#endif
        }
        return;
    }
#endif
    for (volatile uint32_t i = 0U; i < (uint32_t)GRAY_MUX_SETTLE_US * 12U; ++i) {
#if defined(__NOP)
        __NOP();
#endif
    }
#endif
}

#endif /* GRAY_BUS_GPIO || GRAY_BUS_ADC */

#if GRAY_BUS_MODE == GRAY_BUS_GPIO

bool gray_driver_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 预装选择线 S0~S3 为低电平后再切推挽输出，默认选中通道 0。 */
    HAL_GPIO_WritePin(GRAY_MUX_SEL_PORT, GRAY_MUX_SEL_PINS, GPIO_PIN_RESET);

    GPIO_InitTypeDef sel = {0};
    sel.Pin = GRAY_MUX_SEL_PINS;
    sel.Mode = GPIO_MODE_OUTPUT_PP;
    sel.Pull = GPIO_NOPULL;
    sel.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GRAY_MUX_SEL_PORT, &sel);

    GPIO_InitTypeDef sig = {0};
    sig.Pin = GRAY_MUX_SIG_PIN;
    sig.Mode = GPIO_MODE_INPUT;
    sig.Pull = GRAY_MUX_AS_PULL;
    HAL_GPIO_Init(GRAY_MUX_SIG_PORT, &sig);
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint16_t *raw_mask)
{
    (void)now_ms;
    if (!raw_mask) return false;
    uint16_t mask = 0U;
    for (uint8_t ch = 0U; ch < GRAY_CHANNEL_COUNT; ++ch) {
        gray_mux_select_channel(ch);
        gray_mux_settle_delay();
        if (HAL_GPIO_ReadPin(GRAY_MUX_SIG_PORT, GRAY_MUX_SIG_PIN) == GPIO_PIN_SET) {
            uint8_t bit_idx = GRAY_CHANNEL_REVERSE
                ? (uint8_t)(GRAY_CHANNEL_COUNT - 1U - ch)
                : ch;
            mask |= (uint16_t)(1U << bit_idx);
        }
    }
    *raw_mask = mask;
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
    /* 64 MHz 下约 ~0.5 us 半周期，缩短软件 I2C 占空时间以满足 1 kHz (1000 us) 控制周期预算。 */
    for (volatile uint32_t i = 0; i < 4U; ++i) {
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
    uint16_t probe = (uint16_t)GRAY_MASK_ALL;
    s_gray_i2c_ok = gray_driver_read(0U, &probe);
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint16_t *raw_mask)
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
    *raw_mask = (uint16_t)s_last_mask;
    return ok;
}

bool gray_driver_healthy(void)
{
    return s_gray_i2c_ok;
}

#elif GRAY_BUS_MODE == GRAY_BUS_UART

/* 硬件 USART2（PA2=TX, PA3=RX）非阻塞读取：
 * 仅在 GRAY_BUS_MODE == GRAY_BUS_UART 时编译。
 * 支持亚博智能 8 路巡线模块 ASCII 协议（"$0,0,1#" 启动流输出，接收 "$D,x1:0,...,x8:0#"），
 * 也可通过 -DGRAY_UART_PROTOCOL_YAHBOOM=0 切回原始单字节模式。 */
#ifndef GRAY_UART_PROTOCOL_YAHBOOM
#define GRAY_UART_PROTOCOL_YAHBOOM 1
#endif

static UART_HandleTypeDef s_gray_uart;
static bool s_gray_uart_ready = false;
static bool s_gray_uart_ok = false;
static uint8_t s_last_mask = 0xFFU;
static uint32_t s_last_rx_ms = 0U;
static volatile uint8_t s_rx_ring[128];
static volatile uint8_t s_rx_head = 0U;
static volatile uint8_t s_rx_tail = 0U;

void USART2_IRQHandler(void)
{
    uint32_t sr = GRAY_UART_INSTANCE->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        uint8_t byte = (uint8_t)(GRAY_UART_INSTANCE->DR & 0xFFU);
        if ((sr & (USART_SR_NE | USART_SR_FE | USART_SR_PE)) == 0U) {
            uint8_t next = (uint8_t)((s_rx_head + 1U) & 0x7FU);
            if (next != s_rx_tail) {
                s_rx_ring[s_rx_head] = byte;
                s_rx_head = next;
            }
        }
    }
}
#if GRAY_UART_PROTOCOL_YAHBOOM
static char s_uart_buf[64];
static uint8_t s_uart_len = 0U;
static bool s_uart_in_frame = false;
static uint32_t s_last_cmd_ms = 0U;
static volatile uint8_t s_uart_rx_seen[16];
static volatile uint32_t s_uart_rx_total = 0U;

static void gray_uart_send_cmd(const char *cmd)
{
    if (!s_gray_uart_ready || !cmd) return;
    while (*cmd) {
        uint32_t spin = 0U;
        while ((GRAY_UART_INSTANCE->SR & USART_SR_TXE) == 0U) {
            if (++spin > 20000U) return;
        }
        GRAY_UART_INSTANCE->DR = (uint8_t)(*cmd++);
    }
}

static bool gray_uart_parse_yahboom_frame(const char *buf, uint8_t len, uint8_t *out_mask)
{
    if (!buf || !out_mask || len < 3U || buf[0] != 'D') return false;
    uint8_t mask = 0U;
    uint8_t ch = 0U;
    uint8_t i = 1U;
    while (i < len && ch < 8U) {
        if (buf[i] == ',') {
            ++i;
            continue;
        }
        /* 兼容 "x1:0" 与直接 "0" 两种逗号分隔字段格式，取字段内最后一位数字。 */
        char val = '\0';
        while (i < len && buf[i] != ',') {
            if (buf[i] == '0' || buf[i] == '1') val = buf[i];
            ++i;
        }
        if (val != '0' && val != '1') return false;
        if (val == '1') mask |= (uint8_t)(1U << ch);
        ++ch;
    }
    if (ch != 8U) return false;
    *out_mask = mask;
    return true;
}
#elif defined(GRAY_UART_FRAME_HEADER)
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
    s_rx_head = 0U;
    s_rx_tail = 0U;
    (void)GRAY_UART_INSTANCE->SR;
    (void)GRAY_UART_INSTANCE->DR;
    GRAY_UART_INSTANCE->CR1 |= USART_CR1_RXNEIE;
    HAL_NVIC_SetPriority(USART2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
#if GRAY_UART_PROTOCOL_YAHBOOM
    s_uart_len = 0U;
    s_uart_in_frame = false;
    s_last_cmd_ms = s_last_rx_ms;
    s_uart_rx_total = 0U;
    gray_uart_send_cmd("$0,0,1#");
#endif
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint16_t *raw_mask)
{
    if (!raw_mask) return false;
    if (!s_gray_uart_ready) {
        *raw_mask = (uint16_t)s_last_mask;
        s_gray_uart_ok = false;
        return false;
    }
    /* 从 USART2 RXNE 中断环形缓冲排空全部已收字节（最多 128 字节，零阻塞）。 */
    bool got_new = false;
    for (uint8_t n = 0; n < 128U && s_rx_tail != s_rx_head; ++n) {
        uint8_t byte = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint8_t)((s_rx_tail + 1U) & 0x7FU);
#if GRAY_UART_PROTOCOL_YAHBOOM
        s_uart_rx_seen[s_uart_rx_total & 0x0FU] = byte;
        ++s_uart_rx_total;
        if (byte == '$') {
            s_uart_in_frame = true;
            s_uart_len = 0U;
        } else if (s_uart_in_frame) {
            if (byte == '#') {
                uint8_t parsed = s_last_mask;
                if (s_uart_len < sizeof(s_uart_buf)) s_uart_buf[s_uart_len] = '\0';
                if (gray_uart_parse_yahboom_frame(s_uart_buf, s_uart_len, &parsed)) {
                    s_last_mask = parsed;
                    s_last_rx_ms = now_ms;
                    got_new = true;
                }
                s_uart_in_frame = false;
                s_uart_len = 0U;
            } else if (s_uart_len < sizeof(s_uart_buf)) {
                s_uart_buf[s_uart_len++] = (char)byte;
            } else {
                s_uart_in_frame = false;
                s_uart_len = 0U;
            }
        }
#else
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
#endif
    }
    if (got_new) {
        s_gray_uart_ok = true;
    } else if ((uint32_t)(now_ms - s_last_rx_ms) > GRAY_UART_STALE_TIMEOUT_MS) {
        s_gray_uart_ok = false;
#if GRAY_UART_PROTOCOL_YAHBOOM
        /* 仅使用 GRAY_UART_BAUDRATE (115200)；若模块上电慢，每 500 ms 补发一次启动指令。 */
        if ((uint32_t)(now_ms - s_last_cmd_ms) >= 500U) {
            s_last_cmd_ms = now_ms;
            gray_uart_send_cmd("$0,0,1#");
        }
#endif
    }
    *raw_mask = (uint16_t)s_last_mask;
    return s_gray_uart_ok;
}

bool gray_driver_healthy(void)
{
    return s_gray_uart_ok;
}

#elif GRAY_BUS_MODE == GRAY_BUS_ADC

#if !defined(STM32F1)
static ADC_HandleTypeDef s_gray_adc;
#endif
static bool s_gray_adc_ready = false;
static bool s_gray_adc_ok = false;
static uint16_t s_adc_raw[16];
static uint16_t s_adc_prev_mask = 0xFFFFU;
static bool s_adc_have_prev = false;

bool gray_driver_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    /* APB2 = 64 MHz，STM32F103 ADC 时钟上限 14 MHz，选 DIV6 = 10.67 MHz。 */
#if defined(STM32F1)
    MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);
#else
    RCC_PeriphCLKInitTypeDef periph_clk = {0};
    periph_clk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    periph_clk.AdcClockSelection = RCC_ADCPCLK2_DIV6;
    if (HAL_RCCEx_PeriphCLKConfig(&periph_clk) != HAL_OK) {
        s_gray_adc_ready = false;
        return false;
    }
#endif

    /* 预装选择线 S0~S3 为低电平后再切推挽输出，默认选中通道 0。 */
    HAL_GPIO_WritePin(GRAY_MUX_SEL_PORT, GRAY_MUX_SEL_PINS, GPIO_PIN_RESET);

    GPIO_InitTypeDef sel = {0};
    sel.Pin = GRAY_MUX_SEL_PINS;
    sel.Mode = GPIO_MODE_OUTPUT_PP;
    sel.Pull = GPIO_NOPULL;
    sel.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GRAY_MUX_SEL_PORT, &sel);

    GPIO_InitTypeDef ain = {0};
    ain.Pin = GRAY_MUX_ADC_PIN;
    ain.Mode = GPIO_MODE_ANALOG;
    ain.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GRAY_MUX_ADC_PORT, &ain);

#if defined(STM32F1)
    ADC_TypeDef *adc = GRAY_MUX_ADC_INSTANCE;
    uint32_t ch = (uint32_t)(GRAY_MUX_ADC_CHANNEL & 0x1FU);
    adc->CR1 = 0U;
    /* 预使能 ADC1 并开启软件外部触发，运行期单通道只需直接写 SWSTART，避免每通道 HAL 开销。 */
    adc->CR2 = ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
    adc->SQR1 = 0U;
    adc->SQR2 = 0U;
    adc->SQR3 = ch;
    if (ch < 10U) {
        uint32_t shift = ch * 3U;
        MODIFY_REG(adc->SMPR2, 0x7UL << shift, 0x2UL << shift);
    } else {
        uint32_t shift = (ch - 10U) * 3U;
        MODIFY_REG(adc->SMPR1, 0x7UL << shift, 0x2UL << shift);
    }
    adc->CR2 |= ADC_CR2_ADON;
    for (volatile uint32_t delay = 0U; delay < 128U; ++delay) {
    }
    adc->CR2 |= ADC_CR2_RSTCAL;
    uint32_t spin = 0U;
    while ((adc->CR2 & ADC_CR2_RSTCAL) != 0U) {
        if (++spin > 50000U) {
            s_gray_adc_ready = false;
            return false;
        }
    }
    adc->CR2 |= ADC_CR2_CAL;
    spin = 0U;
    while ((adc->CR2 & ADC_CR2_CAL) != 0U) {
        if (++spin > 50000U) {
            s_gray_adc_ready = false;
            return false;
        }
    }
#else
    s_gray_adc.Instance = GRAY_MUX_ADC_INSTANCE;
    s_gray_adc.Init.ScanConvMode = ADC_SCAN_DISABLE;
    s_gray_adc.Init.ContinuousConvMode = DISABLE;
    s_gray_adc.Init.DiscontinuousConvMode = DISABLE;
    s_gray_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    s_gray_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    s_gray_adc.Init.NbrOfConversion = 1U;
    if (HAL_ADC_Init(&s_gray_adc) != HAL_OK) {
        s_gray_adc_ready = false;
        return false;
    }
    if (HAL_ADCEx_Calibration_Start(&s_gray_adc) != HAL_OK) {
        s_gray_adc_ready = false;
        return false;
    }

    ADC_ChannelConfTypeDef ch_cfg = {0};
    ch_cfg.Channel = GRAY_MUX_ADC_CHANNEL;
    ch_cfg.Rank = ADC_REGULAR_RANK_1;
    ch_cfg.SamplingTime = ADC_SAMPLETIME_13CYCLES_5;
    if (HAL_ADC_ConfigChannel(&s_gray_adc, &ch_cfg) != HAL_OK) {
        s_gray_adc_ready = false;
        return false;
    }
#if defined(ADC_CR2_ADON) && defined(ADC_CR2_EXTTRIG)
    /* 预使能 ADC1 并开启软件外部触发，运行期单通道只需直接写 SWSTART，避免每通道 HAL 开销。 */
    GRAY_MUX_ADC_INSTANCE->CR2 |= (ADC_CR2_ADON | ADC_CR2_EXTTRIG);
#endif
#endif

    for (uint8_t i = 0U; i < 16U; ++i) s_adc_raw[i] = 0U;
    s_adc_prev_mask = (uint16_t)GRAY_MASK_ALL;
    s_adc_have_prev = false;
    s_gray_adc_ready = true;
    s_gray_adc_ok = true;
    return true;
}

bool gray_driver_read(uint32_t now_ms, uint16_t *raw_mask)
{
    (void)now_ms;
    if (!raw_mask || !s_gray_adc_ready) {
        s_gray_adc_ok = false;
        return false;
    }
    const uint16_t th = (uint16_t)GRAY_ADC_THRESHOLD;
    const uint16_t hyst = (uint16_t)GRAY_ADC_HYSTERESIS;
    const uint16_t hi_th = (th + hyst <= 4095U) ? (uint16_t)(th + hyst) : 4095U;
    const uint16_t lo_th = (th > hyst) ? (uint16_t)(th - hyst) : 0U;

    uint16_t mask = 0U;
    gray_mux_select_channel(0U);
    gray_mux_settle_delay();
    for (uint8_t ch = 0U; ch < GRAY_CHANNEL_COUNT; ++ch) {
#if defined(ADC_SR_EOC) && defined(ADC_CR2_SWSTART) && defined(ADC_CR2_ADON)
        GRAY_MUX_ADC_INSTANCE->SR = ~(uint32_t)ADC_SR_EOC;
        GRAY_MUX_ADC_INSTANCE->CR2 |= (ADC_CR2_SWSTART | ADC_CR2_ADON);
        uint32_t spin = 0U;
        while ((GRAY_MUX_ADC_INSTANCE->SR & ADC_SR_EOC) == 0U) {
            if (++spin > 4000U) {
                s_gray_adc_ok = false;
                return false;
            }
        }
        uint16_t val = (uint16_t)(GRAY_MUX_ADC_INSTANCE->DR & 0x0FFFU);
#else
        if (HAL_ADC_Start(&s_gray_adc) != HAL_OK ||
            HAL_ADC_PollForConversion(&s_gray_adc, 1U) != HAL_OK) {
            s_gray_adc_ok = false;
            return false;
        }
        uint16_t val = (uint16_t)(HAL_ADC_GetValue(&s_gray_adc) & 0x0FFFU);
#endif
        /* 流水线切换下一路：利用当前通道的迟滞二值化计算重叠下一路模拟建立时间。 */
#if GRAY_MUX_SETTLE_US > 0U && defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk)
        uint32_t settle_start = 0U;
#endif
        bool has_next = (uint8_t)(ch + 1U) < GRAY_CHANNEL_COUNT;
        if (has_next) {
            gray_mux_select_channel((uint8_t)(ch + 1U));
#if GRAY_MUX_SETTLE_US > 0U && defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk)
            if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) {
                settle_start = DWT->CYCCNT;
            }
#endif
        }
        uint8_t bit_idx = GRAY_CHANNEL_REVERSE
            ? (uint8_t)(GRAY_CHANNEL_COUNT - 1U - ch)
            : ch;
        s_adc_raw[bit_idx] = val;

        bool prev_bit = s_adc_have_prev && (((s_adc_prev_mask >> bit_idx) & 1U) != 0U);
        bool bit_dark;
#if GRAY_ADC_DARK_HIGH
        if (val >= hi_th) bit_dark = true;
        else if (val <= lo_th) bit_dark = false;
        else bit_dark = s_adc_have_prev ? prev_bit : (val >= th);
#else
        if (val <= lo_th) bit_dark = true;
        else if (val >= hi_th) bit_dark = false;
        else bit_dark = s_adc_have_prev ? prev_bit : (val <= th);
#endif
        if (bit_dark) {
            mask |= (uint16_t)(1U << bit_idx);
        }
        if (has_next) {
#if GRAY_MUX_SETTLE_US > 0U && defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk)
            if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) {
                uint32_t wait_cycles = (uint32_t)GRAY_MUX_SETTLE_US * (BOARD_SYSCLK_HZ / 1000000U);
                while ((uint32_t)(DWT->CYCCNT - settle_start) < wait_cycles) {
#if defined(__NOP)
                    __NOP();
#endif
                }
            } else {
                gray_mux_settle_delay();
            }
#else
            gray_mux_settle_delay();
#endif
        }
    }
    s_adc_prev_mask = mask;
    s_adc_have_prev = true;
    s_gray_adc_ok = true;
    *raw_mask = mask;
    return true;
}

bool gray_driver_healthy(void)
{
    return s_gray_adc_ok;
}

#endif

const uint16_t *gray_driver_adc_values(void)
{
#if GRAY_BUS_MODE == GRAY_BUS_ADC
    return s_adc_raw;
#else
    return (const uint16_t *)0;
#endif
}

uint16_t gray_driver_adc_threshold(void)
{
#if GRAY_BUS_MODE == GRAY_BUS_ADC
    return (uint16_t)GRAY_ADC_THRESHOLD;
#else
    return 0U;
#endif
}
