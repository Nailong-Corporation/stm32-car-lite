#include "esc.h"
#include <math.h>
#include <string.h>

static float clamp01(float v)
{
    if (!isfinite(v) || v <= 0.0f) return 0.0f;
    return v >= 1.0f ? 1.0f : v;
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
    float desired = clamp01(target_throttle);
    if (!ramp->precharge_done) {
        ramp->precharge_s += dt;
        desired = clamp01(precharge_throttle);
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
    ramp->throttle = clamp01(ramp->throttle);
    return ramp->throttle;
}

#ifndef HOST_UNIT_TEST
#include "board_config.h"

#if ESC_ENABLED
static TIM_HandleTypeDef s_esc_timer;
static bool s_esc_ready = false;

static uint16_t throttle_to_us(float throttle)
{
    float t = clamp01(throttle);
    return (uint16_t)((float)ESC_MIN_US + t * (float)(ESC_MAX_US - ESC_MIN_US) + 0.5f);
}

void esc_safe_gpio_init(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 释放 PA15 (JTDI)，完整保留 SWD (PA13/PA14)。 */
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
        __HAL_TIM_SET_COMPARE(&s_esc_timer, ESC_PWM_CHANNEL, ESC_MIN_US);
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
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    /* TIM2 部分重映射 1：仅重映射 CH1/CH2 到 PA15/PB3，不触碰 PB10 (按键)。 */
    __HAL_AFIO_REMAP_TIM2_PARTIAL_1();

    GPIO_InitTypeDef pin = {0};
    pin.Pin = ESC_PWM_PIN;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ESC_PWM_PORT, &pin);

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
    oc.Pulse = ESC_MIN_US; /* 上电立即输出 1000 us 零油门解锁电调 */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&s_esc_timer, &oc, ESC_PWM_CHANNEL) != HAL_OK ||
        HAL_TIM_PWM_Start(&s_esc_timer, ESC_PWM_CHANNEL) != HAL_OK) {
        return false;
    }
    s_esc_ready = true;
    esc_stop();
    return true;
}

void esc_set_throttle(float throttle)
{
    if (!s_esc_ready || !isfinite(throttle) || throttle <= 0.0f) {
        esc_stop();
        return;
    }
    __HAL_TIM_SET_COMPARE(&s_esc_timer, ESC_PWM_CHANNEL, throttle_to_us(throttle));
}
#else
void esc_safe_gpio_init(void) {}
bool esc_init(void) { return true; }
void esc_set_throttle(float throttle) { (void)throttle; }
void esc_stop(void) {}
#endif
#endif
