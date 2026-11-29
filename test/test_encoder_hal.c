#include "encoder.h"
#include "board_config.h"
#include "motion_config.h"
#include <assert.h>
#include <stdio.h>

GPIO_TypeDef fake_gpio_a, fake_gpio_b;
TIM_TypeDef fake_tim1, fake_tim3, fake_tim4;
static unsigned calls, fail_at, gpio_calls, left_started, right_started, stops;
static GPIO_PinState left_dir_pin = GPIO_PIN_SET, right_dir_pin = GPIO_PIN_SET;
static HAL_StatusTypeDef result(void) { return ++calls == fail_at ? HAL_ERROR : HAL_OK; }

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *pins)
{
    assert(pins->Mode == GPIO_MODE_INPUT && pins->Pull == ENCODER_INPUT_PULL);
    assert((port == GPIOA && pins->Pin == (GPIO_PIN_8 | GPIO_PIN_9)) ||
           (port == GPIOB && pins->Pin == (GPIO_PIN_6 | GPIO_PIN_7)));
    ++gpio_calls;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == ENCODER_LEFT_PORT && pin == ENCODER_LEFT_B_PIN) return left_dir_pin;
    if (port == ENCODER_RIGHT_PORT && pin == ENCODER_RIGHT_B_PIN) return right_dir_pin;
    assert(0 && "unexpected DIR pin read");
    return GPIO_PIN_RESET;
}

HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *timer)
{
    assert(timer->Instance == TIM1 || timer->Instance == TIM4);
    assert(timer->Init.Period == 65535 && timer->Init.Prescaler == 0);
    assert(timer->Init.CounterMode == TIM_COUNTERMODE_UP);
    return result();
}

HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *timer, const TIM_ClockConfigTypeDef *clock)
{
    assert(timer->Instance == TIM1 || timer->Instance == TIM4);
    assert(clock->ClockSource == TIM_CLOCKSOURCE_TI1);
    assert(clock->ClockPolarity == TIM_CLOCKPOLARITY_RISING);
    assert(clock->ClockPrescaler == TIM_CLOCKPRESCALER_DIV1);
    assert(clock->ClockFilter == ENCODER_INPUT_FILTER);
    return result();
}

HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *timer)
{
    HAL_StatusTypeDef status = result();
    if (status == HAL_OK) {
        if (timer->Instance == TIM1) left_started = 1;
        else right_started = 1;
    }
    return status;
}

HAL_StatusTypeDef HAL_TIM_Base_Stop(TIM_HandleTypeDef *timer)
{
    assert(timer->Instance == TIM1);
    left_started = 0;
    ++stops;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Init(TIM_HandleTypeDef *timer, const TIM_Encoder_InitTypeDef *c)
{
    assert(timer->Instance == TIM1 || timer->Instance == TIM4);
    assert(timer->Init.Period == 65535 && timer->Init.Prescaler == 0);
    assert(c->EncoderMode == (ENCODER_INPUT_MODE == ENCODER_MODE_QUADRATURE_X2 ? TIM_ENCODERMODE_TI1 : TIM_ENCODERMODE_TI12));
    assert(c->IC1Filter == ENCODER_INPUT_FILTER && c->IC2Filter == ENCODER_INPUT_FILTER);
    assert(c->IC1Selection == TIM_ICSELECTION_DIRECTTI && c->IC2Selection == TIM_ICSELECTION_DIRECTTI);
    return result();
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(channel == TIM_CHANNEL_ALL);
    HAL_StatusTypeDef status = result();
    if (status == HAL_OK) {
        if (timer->Instance == TIM1) left_started = 1;
        else right_started = 1;
    }
    return status;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer->Instance == TIM1 && channel == TIM_CHANNEL_ALL);
    left_started = 0;
    ++stops;
    return HAL_OK;
}

int main(void)
{
    EncoderCounts counts;
    assert(!encoder_read(&counts));
#if ENCODER_INPUT_MODE == ENCODER_MODE_PULSE_DIR
    /* 6 HAL steps: left Base_Init, left ConfigClock, right Base_Init, right ConfigClock, left Start, right Start */
    for (unsigned failure = 1; failure <= 6; ++failure) {
        calls = 0; fail_at = failure;
        assert(!encoder_init());
        assert(!encoder_read(&counts) && !left_started && !right_started);
    }
    assert(stops == 1);
    calls = fail_at = 0;
    assert(encoder_init() && left_started && right_started && gpio_calls == 14);
    assert(!encoder_read(NULL));

    /* Forward pulses on left (DIR=SET) and reverse pulses on right (DIR=RESET). */
    left_dir_pin = GPIO_PIN_SET;
    right_dir_pin = GPIO_PIN_RESET;
    fake_tim1.counter = 100;
    fake_tim4.counter = 25;
    assert(encoder_read(&counts) && counts.left == 100 && counts.right == (uint16_t)(0 - 25));

    /* Standstill: zero delta even if DIR flips. */
    left_dir_pin = GPIO_PIN_RESET;
    right_dir_pin = GPIO_PIN_SET;
    assert(encoder_read(&counts) && counts.left == 100 && counts.right == (uint16_t)(0 - 25));

    /* Hardware 16-bit counter wraparound on both channels. */
    fake_tim1.counter = 65500;
    fake_tim4.counter = 65520;
    assert(encoder_read(&counts));
    uint16_t prev_l = counts.left, prev_r = counts.right;
    left_dir_pin = GPIO_PIN_SET;
    right_dir_pin = GPIO_PIN_RESET;
    fake_tim1.counter = 64;  /* +100 pulses across 65536 wrap */
    fake_tim4.counter = 30;  /* +46 pulses across 65536 wrap */
    assert(encoder_read(&counts));
    assert(counts.left == (uint16_t)(prev_l + 100U));
    assert(counts.right == (uint16_t)(prev_r - 46U));

    assert(fake_tim3.compare[0] == 0 && fake_tim3.compare[1] == 0);
    assert(fake_gpio_a.output == 0 && fake_gpio_b.output == 0);
    puts("PASS: encoder HAL Pulse+DIR (TI1 ext clock + DIR), 6 failure paths, cleanup and 16-bit wrap");
#else
    for (unsigned failure = 1; failure <= 4; ++failure) {
        calls = 0; fail_at = failure;
        assert(!encoder_init());
        assert(!encoder_read(&counts) && !left_started && !right_started);
    }
    assert(stops == 1);
    calls = fail_at = 0;
    assert(encoder_init() && left_started && right_started && gpio_calls == 10);
    assert(!encoder_read(NULL));
    fake_tim1.counter = 65535; fake_tim4.counter = 12;
    assert(encoder_read(&counts) && counts.left == 65535 && counts.right == 12);
    assert(fake_tim3.compare[0] == 0 && fake_tim3.compare[1] == 0);
    assert(fake_gpio_a.output == 0 && fake_gpio_b.output == 0);
    puts("PASS: encoder HAL quadrature, 4 init/start failure paths, cleanup and snapshots");
#endif
    return 0;
}
