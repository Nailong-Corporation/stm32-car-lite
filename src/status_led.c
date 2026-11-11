#include "status_led.h"
#include "board_config.h"

static GPIO_PinState led_level(bool on)
{
#if STATUS_LED_ACTIVE_LOW
    return on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#else
    return on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#endif
}

/**
 * @brief 先预置灭灯电平再切换输出模式，避免初始化瞬间闪一下。
 * 上电/复位后默认熄灭，等陀螺仪初始化结果出来才决定是否点亮。
 */
void status_led_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /* Preload the OFF level BEFORE switching the pin to output mode. */
    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, led_level(false));
    GPIO_InitTypeDef pins = {0};
    pins.Pin = STATUS_LED_PIN;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    /* PC13 灌/拉能力约 3 mA、GPIO 速度上限 2 MHz，只能直驱指示灯。
     * 默认低电平点亮是“灌电流”方向（LED 阳极经限流电阻接 3V3），
     * 不涉及 PC13 不能作为电流源的电气限制；不需要更快的边沿。 */
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(STATUS_LED_PORT, &pins);
    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, led_level(false));
}

void status_led_set_imu_init_result(bool imu_init_ok)
{
    /* 只反映上电/复位时的陀螺仪初始化结果：运行中降级到编码器航向不会熄灭它。
     * 调用者只在初始化阶段调用一次，之后引脚保持常亮。 */
    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, led_level(imu_init_ok));
}
