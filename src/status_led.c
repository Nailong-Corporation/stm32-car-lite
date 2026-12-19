#include "status_led.h"
#include "board_config.h"

/* 灯只表达陀螺仪健康状态，三种模式：
 * - UNKNOWN：首次判定前（初始化校准期间）熄灭；
 * - HEALTHY：常亮；
 * - FAULT：闪烁（半周期 250 ms）。 */
typedef enum {
    STATUS_LED_MODE_UNKNOWN = 0,
    STATUS_LED_MODE_HEALTHY,
    STATUS_LED_MODE_FAULT
} StatusLedMode;

static StatusLedMode led_mode = STATUS_LED_MODE_UNKNOWN;
/* 只在 SysTick 中断里写、主循环里读：1 ms 计数 + 每秒一次复查标志。
 * 对齐的单字/字节访问在 Cortex-M3 上是原子的，不需要关中断。 */
static volatile uint32_t led_tick_ms;
static volatile bool health_check_due;

static GPIO_PinState led_level(bool on)
{
#if STATUS_LED_ACTIVE_LOW
    return on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#else
    return on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#endif
}

static void led_write(bool on)
{
    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, led_level(on));
}

/**
 * @brief 先预置灭灯电平再切换输出模式，避免初始化瞬间闪一下。
 * 上电/复位后默认熄灭，等陀螺仪初始化结果出来才决定常亮还是闪烁。
 */
void status_led_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /* Preload the OFF level BEFORE switching the pin to output mode. */
    led_write(false);
    GPIO_InitTypeDef pins = {0};
    pins.Pin = STATUS_LED_PIN;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    /* PC13 灌/拉能力约 3 mA、GPIO 速度上限 2 MHz，只能直驱指示灯。
     * 默认低电平点亮是“灌电流”方向（LED 阳极经限流电阻接 3V3），
     * 不涉及 PC13 不能作为电流源的电气限制；不需要更快的边沿。 */
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(STATUS_LED_PORT, &pins);
    /* 上电/复位后从“未判定”开始：校准期间不亮，也不残留上一个模式。 */
    led_mode = STATUS_LED_MODE_UNKNOWN;
    led_tick_ms = 0U;
    health_check_due = false;
    led_write(false);
}

void status_led_set_imu_init_result(bool imu_init_ok)
{
    /* 初始化成功常亮，失败立即闪烁。 */
    led_mode = imu_init_ok ? STATUS_LED_MODE_HEALTHY : STATUS_LED_MODE_FAULT;
    health_check_due = false;
    if (led_mode == STATUS_LED_MODE_HEALTHY) led_write(true);
}

void status_led_tick(void)
{
    /* 中断上下文：只做计数/置标志。读 I2C 会在 5 ms 控制预算里阻塞，
     * 也会与主循环的采样事务互相打断，所以真正的健康判定留在主循环。 */
    if (++led_tick_ms < STATUS_LED_HEALTH_PERIOD_MS) return;
    led_tick_ms = 0U;
    health_check_due = true;
}

void status_led_update(uint32_t now_ms, bool gyro_ok)
{
    /* 每秒锁存一次航向来源，避免单帧抖动影响指示灯。 */
    if (health_check_due) {
        health_check_due = false;
        led_mode = gyro_ok ? STATUS_LED_MODE_HEALTHY : STATUS_LED_MODE_FAULT;
    }
    if (led_mode == STATUS_LED_MODE_FAULT) {
        /* 非阻塞闪烁：相位取自毫秒时基，调用间隔不要求精确。 */
        bool on = ((now_ms / STATUS_LED_BLINK_HALF_PERIOD_MS) & 1U) != 0U;
        led_write(on);
    } else {
        led_write(led_mode == STATUS_LED_MODE_HEALTHY);
    }
}
