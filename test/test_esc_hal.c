#include "stm32f1xx_hal.h"

static unsigned g_afio_events[8];
static unsigned g_afio_count;
#define AFIO_EV_TIM2_PARTIAL_1 1U
#define AFIO_EV_SWJ_NOJTAG     2U

#undef __HAL_AFIO_REMAP_TIM2_PARTIAL_1
#undef __HAL_AFIO_REMAP_SWJ_NOJTAG
#define __HAL_AFIO_REMAP_TIM2_PARTIAL_1() \
    do { if (g_afio_count < 8U) g_afio_events[g_afio_count++] = AFIO_EV_TIM2_PARTIAL_1; } while (0)
#define __HAL_AFIO_REMAP_SWJ_NOJTAG() \
    do { if (g_afio_count < 8U) g_afio_events[g_afio_count++] = AFIO_EV_SWJ_NOJTAG; } while (0)

#include "board_config.h"
#include "motion_config.h"
#include "esc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

GPIO_TypeDef fake_gpio_a, fake_gpio_b;
TIM_TypeDef fake_tim2;

static unsigned g_hal_calls;
static unsigned g_fail_at;
static unsigned g_pwm_started;
static uint32_t g_last_gpio_mode;
static uint32_t g_gpio_init_count;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    if (state == GPIO_PIN_SET) port->output |= pins;
    else port->output &= (uint16_t)~pins;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *pins)
{
    assert(port == GPIOA);
    assert(pins->Pin == GPIO_PIN_15);
    if (pins->Mode == GPIO_MODE_OUTPUT_PP) {
        /* Safe preload: PA15 must be released from JTAG and driven low before output mode. */
        assert(g_afio_count >= 1U && g_afio_events[0] == AFIO_EV_SWJ_NOJTAG);
        assert((port->output & GPIO_PIN_15) == 0U);
    } else if (pins->Mode == GPIO_MODE_AF_PP) {
        /* TIM2_CH1 must already be started at ESC_IDLE_US before switching PA15 to AF_PP. */
        assert(g_pwm_started > 0U);
        assert(fake_tim2.compare[0] == ESC_IDLE_US);
    }
    g_last_gpio_mode = pins->Mode;
    ++g_gpio_init_count;
}

static HAL_StatusTypeDef next_hal_status(void)
{
    return (++g_hal_calls == g_fail_at) ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *timer)
{
    assert(timer->Instance == TIM2);
    assert(timer->Init.Prescaler == 63U);
    assert(timer->Init.Period == (1000000U / ESC_PWM_HZ) - 1U);
    return next_hal_status();
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer, TIM_OC_InitTypeDef *oc, uint32_t channel)
{
    assert(timer->Instance == TIM2);
    assert(channel == TIM_CHANNEL_1);
    assert(oc->OCMode == TIM_OCMODE_PWM1);
    assert(oc->OCPolarity == TIM_OCPOLARITY_HIGH);
    assert(oc->Pulse == ESC_IDLE_US);
    timer->Instance->compare[channel] = oc->Pulse;
    return next_hal_status();
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer->Instance == TIM2);
    assert(channel == TIM_CHANNEL_1);
    HAL_StatusTypeDef st = next_hal_status();
    if (st == HAL_OK) ++g_pwm_started;
    return st;
}

/* Pull in src/esc.c directly so AFIO macro hooks intercept esc_safe_gpio_init/esc_init. */
#include "../src/esc.c"

int main(void)
{
    assert(ESC_PWM_TIMER == TIM2);
    assert(ESC_PWM_PORT == GPIOA);
    assert(ESC_PWM_PIN == GPIO_PIN_15);
    assert(ESC_PWM_CHANNEL == TIM_CHANNEL_1);

    fake_gpio_a.output = 0xFFFFU;
    fake_tim2.compare[0] = 0U;
    g_afio_count = 0U;
    esc_safe_gpio_init();
    assert((fake_gpio_a.output & GPIO_PIN_15) == 0U);
    assert(g_last_gpio_mode == GPIO_MODE_OUTPUT_PP);
    assert(g_afio_count == 1U && g_afio_events[0] == AFIO_EV_SWJ_NOJTAG);

    /* Before esc_init(), esc_stop() must drive PA15 low as GPIO. */
    fake_gpio_a.output |= GPIO_PIN_15;
    esc_stop();
    assert((fake_gpio_a.output & GPIO_PIN_15) == 0U);

    /* Any HAL timer failure must keep PA15 in safe low OUTPUT_PP rather than AF_PP. */
    for (unsigned fail = 1U; fail <= 3U; ++fail) {
        g_hal_calls = 0U;
        g_fail_at = fail;
        g_pwm_started = 0U;
        g_gpio_init_count = 0U;
        g_afio_count = 0U;
        assert(!esc_init());
        assert(g_gpio_init_count == 0U);
        assert(g_afio_count == 2U);
        assert(g_afio_events[0] == AFIO_EV_TIM2_PARTIAL_1);
        assert(g_afio_events[1] == AFIO_EV_SWJ_NOJTAG);
        fake_gpio_a.output |= GPIO_PIN_15;
        esc_stop();
        assert((fake_gpio_a.output & GPIO_PIN_15) == 0U);
    }

    /* Full init success path */
    g_hal_calls = 0U;
    g_fail_at = 0U;
    g_pwm_started = 0U;
    g_gpio_init_count = 0U;
    g_afio_count = 0U;
    fake_tim2.compare[0] = 0U;
    assert(esc_init());
    assert(g_afio_count == 2U);
    assert(g_afio_events[0] == AFIO_EV_TIM2_PARTIAL_1);
    assert(g_afio_events[1] == AFIO_EV_SWJ_NOJTAG);
    assert(g_gpio_init_count == 1U && g_last_gpio_mode == GPIO_MODE_AF_PP);
    assert(fake_tim2.compare[0] == ESC_IDLE_US);

#if ESC_ENABLED && !ESC_BIDIRECTIONAL
    /* Check distinct CCR1 values from low bench-test and default route commands. */
    esc_set_throttle(0.05f);
    assert(fake_tim2.compare[0] == 1050U);
    esc_set_throttle(0.15f);
    assert(fake_tim2.compare[0] == 1150U);
    esc_set_throttle(ESC_PRECHARGE_THROTTLE);
    assert(fake_tim2.compare[0] == 1100U);
    esc_set_throttle(ESC_CRUISE_THROTTLE);
    assert(fake_tim2.compare[0] == 1200U);
    esc_set_throttle(ESC_CORNER_THROTTLE);
    assert(fake_tim2.compare[0] == 1300U);
#endif

    esc_set_throttle(0.5f);
#if ESC_ENABLED
    uint16_t expected_half = (uint16_t)(ESC_IDLE_US + (ESC_MAX_US - ESC_IDLE_US) / 2U);
    assert(fake_tim2.compare[0] == expected_half);
#else
    assert(fake_tim2.compare[0] == ESC_IDLE_US);
#endif
    esc_set_throttle(1.0f);
#if ESC_ENABLED
    /* 全局硬上限 ESC_MAX_THROTTLE (0.80f)：即使请求 1.0f 也必须截断至 80% 脉宽 */
    uint16_t expected_cap = esc_throttle_to_pulse_us(ESC_MAX_THROTTLE, ESC_IDLE_US, ESC_MAX_US);
    assert(fake_tim2.compare[0] == expected_cap);
#else
    assert(fake_tim2.compare[0] == ESC_IDLE_US);
#endif
    esc_set_throttle(-0.2f);
    assert(fake_tim2.compare[0] == ESC_IDLE_US);
    esc_set_throttle(NAN);
    assert(fake_tim2.compare[0] == ESC_IDLE_US);
    esc_set_throttle(0.8f);
    esc_stop();
    assert(fake_tim2.compare[0] == ESC_IDLE_US);

    printf("  [PASS] ESC HAL PA15/TIM2_CH1 (hz=%u, idle=%u us, enabled=%d)\n",
           (unsigned)ESC_PWM_HZ, (unsigned)ESC_IDLE_US, (int)ESC_ENABLED);
    return 0;
}
