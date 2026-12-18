#include "esc.h"
#include "fast_math.h"
#include "motion_config.h"
#include <math.h>
#include <string.h>

static float clamp01(float v)
{
    if (!isfinite(v) || v <= 0.0f) return 0.0f;
    return v >= 1.0f ? 1.0f : v;
}

static float clamp_throttle(float v)
{
    float cap = fminf(ESC_HARD_LIMIT, clamp01(ESC_MAX_THROTTLE));
    if (!isfinite(v) || v <= 0.0f) return 0.0f;
    return v >= cap ? cap : v;
}

void esc_ramp_init(EscRamp *ramp)
{
    if (!ramp) return;
    memset(ramp, 0, sizeof(*ramp));
}

void esc_ramp_stop(EscRamp *ramp)
{
    if (!ramp) return;
    ramp->throttle = 0.0f;
    ramp->precharge_s = 0.0f;
    ramp->active = false;
    ramp->precharge_done = false;
}

float esc_ramp_update(EscRamp *ramp, bool active, float target_throttle,
                      float precharge_throttle, float precharge_time_s,
                      float slew_per_s, float dt)
{
    if (!ramp || !active || !isfinite(dt) || dt <= 0.0f) {
        esc_ramp_stop(ramp);
        return 0.0f;
    }
    if (!ramp->active) {
        ramp->active = true;
        ramp->precharge_s = 0.0f;
        ramp->precharge_done = (precharge_time_s <= 0.0f);
    }
    float desired = clamp_throttle(target_throttle);
    if (!ramp->precharge_done) {
        ramp->precharge_s += dt;
        desired = clamp_throttle(precharge_throttle);
        if (ramp->precharge_s >= precharge_time_s) {
            ramp->precharge_done = true;
        }
    }
    float max_step = (isfinite(slew_per_s) && slew_per_s > 0.0f) ? slew_per_s * dt : 1.0f;
    if (desired > ramp->throttle) {
        ramp->throttle = fminf(desired, ramp->throttle + max_step);
    } else {
        ramp->throttle = fmaxf(desired, ramp->throttle - max_step);
    }
    ramp->throttle = clamp_throttle(ramp->throttle);
    return ramp->throttle;
}

uint16_t esc_throttle_to_pulse_us(float throttle, uint16_t idle_us, uint16_t max_us)
{
    if (max_us <= idle_us) return idle_us;
    float t = clamp01(throttle);
    return (uint16_t)((float)idle_us + t * (float)(max_us - idle_us) + 0.5f);
}

#ifndef HOST_UNIT_TEST
#include "board_config.h"

static TIM_HandleTypeDef s_esc_timer;
static bool s_esc_ready = false;

void esc_safe_gpio_init(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 释放 PA15 (JTDI) 为普通 I/O，保留 SWD (PA13/PA14)；先写低电平再切推挽输出防止毛刺。 */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    HAL_GPIO_WritePin(ESC_PWM_PORT, ESC_PWM_PIN, GPIO_PIN_RESET);
    GPIO_InitTypeDef pin = {0};
    pin.Pin = ESC_PWM_PIN;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ESC_PWM_PORT, &pin);
}

void esc_stop(void)
{
    if (s_esc_ready) {
        __HAL_TIM_SET_COMPARE(&s_esc_timer, ESC_PWM_CHANNEL, ESC_IDLE_US);
    } else {
        HAL_GPIO_WritePin(ESC_PWM_PORT, ESC_PWM_PIN, GPIO_PIN_RESET);
    }
}

bool esc_init(void)
{
    s_esc_ready = false;
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    /* TIM2 部分重映射 1：将 CH1 映射到 PA15（不触碰 PB10 按键与 PB11）；
     * 先配 TIM2 重映射、后执行 SWJ_NOJTAG，确保保留 I2C1/TIM2 重映射的同时精确写入 JTAGDISABLE 且保留 SWD。 */
    __HAL_AFIO_REMAP_TIM2_PARTIAL_1();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    uint32_t period_us = 1000000U / ESC_PWM_HZ;
    if (period_us <= ESC_MAX_US + 100U) return false;

    /* 64 MHz APB1 定时器时钟（PCLK1=32 MHz ×2 = 64 MHz）分频至 1 MHz（1 us/tick）。 */
    s_esc_timer.Instance = ESC_PWM_TIMER;
    s_esc_timer.Init.Prescaler = (uint32_t)(BOARD_SYSCLK_HZ / 1000000U - 1U);
    s_esc_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_esc_timer.Init.Period = period_us - 1U;
    s_esc_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_PWM_Init(&s_esc_timer) != HAL_OK) return false;

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = ESC_IDLE_US; /* 上电立即输出零油门脉宽解锁电调（BLHeli_S 单向默认 1000 us / 双向 1500 us） */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&s_esc_timer, &oc, ESC_PWM_CHANNEL) != HAL_OK ||
        HAL_TIM_PWM_Start(&s_esc_timer, ESC_PWM_CHANNEL) != HAL_OK) {
        return false;
    }

    /* 在 TIM2_CH1 已输出稳定 ESC_IDLE_US 后再将 PA15 从低电平输出切到复用推挽，避免切换瞬间毛刺。 */
    GPIO_InitTypeDef pin = {0};
    pin.Pin = ESC_PWM_PIN;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ESC_PWM_PORT, &pin);

    s_esc_ready = true;
    esc_stop();
    return true;
}

void esc_set_throttle(float throttle)
{
#if ESC_ENABLED
    if (!s_esc_ready || !isfinite(throttle) || throttle <= 0.0f) {
        esc_stop();
        return;
    }
    __HAL_TIM_SET_COMPARE(&s_esc_timer, ESC_PWM_CHANNEL,
                          esc_throttle_to_pulse_us(clamp_throttle(throttle),
                                                   ESC_IDLE_US, ESC_MAX_US));
#else
    (void)throttle;
    esc_stop();
#endif
}
#endif
