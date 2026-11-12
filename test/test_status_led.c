#include "status_led.h"
#include "board_config.h"
#include <assert.h>
#include <stdio.h>

/* Host reproduction of the PC13 gyro indicator.
 * Behaviour under test:
 *  - dark while the MPU6050 calibration runs, then steady on if it succeeded;
 *  - if the init failed, or the controller later fell back to encoder heading,
 *    the LED blinks instead of going dark;
 *  - the runtime verdict is re-latched only once per second, so a single bad
 *    sample/frame must not start a blink;
 *  - a healthy verdict returns the LED to steady on. */

GPIO_TypeDef fake_gpio_c;
static unsigned output_mode_calls;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    if (state == GPIO_PIN_SET) port->output |= pins;
    else port->output &= (uint16_t)~pins;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *pins)
{
    if (port == STATUS_LED_PORT && (pins->Pin & STATUS_LED_PIN)) {
        assert(pins->Mode == GPIO_MODE_OUTPUT_PP);
        assert(pins->Speed == GPIO_SPEED_FREQ_LOW); /* PC13 GPIO speed is limited to 2 MHz. */
        /* OFF level must already be driven before the pin becomes an output. */
#if STATUS_LED_ACTIVE_LOW
        assert((port->output & STATUS_LED_PIN) != 0); /* active low: off = high */
#else
        assert((port->output & STATUS_LED_PIN) == 0);
#endif
        ++output_mode_calls;
    }
}

static bool led_on(void)
{
#if STATUS_LED_ACTIVE_LOW
    return (fake_gpio_c.output & STATUS_LED_PIN) == 0;
#else
    return (fake_gpio_c.output & STATUS_LED_PIN) != 0;
#endif
}

static void run_ticks(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; ++i) status_led_tick();
}

int main(void)
{
    /* Reset-state GPIO: the LED must not appear lit before software drives it. */
    fake_gpio_c.output = (uint16_t)STATUS_LED_PIN;
#if STATUS_LED_ACTIVE_LOW
    assert(!led_on());
#endif
    status_led_init();
    assert(output_mode_calls == 1);
    assert(!led_on()); /* still dark while the gyro is calibrating */

    /* --- power-on success: steady on --- */
    status_led_set_imu_init_result(true);
    assert(led_on());

    /* Just under one second: a bad frame must NOT start blinking yet. */
    run_ticks(STATUS_LED_HEALTH_PERIOD_MS - 1U);
    status_led_update(1000U, false);
    assert(led_on()); /* ticks alone never move the pin; verdict not latched yet */

    /* The 1000th tick closes the window: the defective verdict is latched now. */
    status_led_tick();
    status_led_update(1000U, false);
    assert(!led_on()); /* 1000 / 250 = 4 -> dark half of the blink */
    status_led_update(1250U, false);
    assert(led_on()); /* 5 -> lit half */
    status_led_update(1500U, false);
    assert(!led_on()); /* 6 -> dark half again: it really blinks */
    status_led_update(1750U, false);
    assert(led_on());

    /* Gyro healthy again at the next 1 s check -> steady on, no dark half. */
    run_ticks(STATUS_LED_HEALTH_PERIOD_MS);
    status_led_update(2000U, true);
    assert(led_on());
    status_led_update(2250U, true);
    assert(led_on());
    status_led_update(2500U, true);
    assert(led_on());

    /* --- power-on failure: blink, not dark-forever --- */
    fake_gpio_c.output = (uint16_t)STATUS_LED_PIN;
    status_led_init();
    assert(output_mode_calls == 2);
    assert(!led_on());
    status_led_set_imu_init_result(false); /* init failed == gyro abnormal */
    status_led_update(0U, false);
    assert(!led_on());
    status_led_update(250U, false);
    assert(led_on());

    /* A later healthy check on that same power cycle still returns to steady on. */
    run_ticks(STATUS_LED_HEALTH_PERIOD_MS);
    status_led_update(500U, true);
    assert(led_on());
    status_led_update(750U, true);
    assert(led_on());

    puts("PASS: PC13 dark during gyro init, steady on when healthy, blinks 250 ms on/off "
         "when the gyro failed or fell back to encoders, verdict re-latched once per second, "
         "and off is driven before output mode");
    return 0;
}
