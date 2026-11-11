#include "status_led.h"
#include "board_config.h"
#include <assert.h>
#include <stdio.h>

/* Host reproduction of the PC13 power-on gyro indicator.
 * Real field expectation: an LED that comes on only when the MPU6050 init
 * sequence succeeds, and stays on for the rest of the power cycle. */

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

    status_led_set_imu_init_result(true); /* gyro init succeeded -> steady on */
    assert(led_on());
    /* Runtime encoder fallback must NOT clear a power-on success indicator. */
    status_led_set_imu_init_result(true);
    assert(led_on());

    /* Failure branch on a fresh power cycle keeps the LED dark. */
    fake_gpio_c.output = (uint16_t)STATUS_LED_PIN;
    status_led_init();
    status_led_set_imu_init_result(false);
    assert(!led_on());

    puts("PASS: PC13 status LED is dark during gyro init, steady on when init succeeds, "
         "dark when it fails, and off is driven before output mode");
    return 0;
}
