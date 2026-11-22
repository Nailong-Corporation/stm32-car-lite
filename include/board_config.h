#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "gray_bus_config.h"
#include "stm32f1xx_hal.h"

/* 灰度传感器引脚映射由 gray_bus_config.h 的 GRAY_BUS_MODE 单选开关决定。 */

/* S0..S7 viewed from behind the car looking in its forward direction. */
#if GRAY_BUS_MODE == GRAY_BUS_GPIO
#define GRAY_A_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5)
#define GRAY_B_PINS (GPIO_PIN_0 | GPIO_PIN_1)
#define GRAY_INPUT_PULL GPIO_PULLUP
#elif GRAY_BUS_MODE == GRAY_BUS_I2C
#define GRAY_I2C_PORT GPIOA
#define GRAY_I2C_SCL_PIN GPIO_PIN_4
#define GRAY_I2C_SDA_PIN GPIO_PIN_5
#ifndef GRAY_I2C_ADDR_7BIT
#define GRAY_I2C_ADDR_7BIT 0x4CU /* 常见 8 路感为/数字灰度默认 7-bit I2C 地址，按实物核对 */
#endif
#ifndef GRAY_I2C_DIGITAL_REG
#define GRAY_I2C_DIGITAL_REG 0xDD /* 数字 8 位掩码寄存器，按灰度模块手册核对 */
#endif
#elif GRAY_BUS_MODE == GRAY_BUS_UART
#define GRAY_UART_INSTANCE USART2
#define GRAY_UART_PORT GPIOA
#define GRAY_UART_TX_PIN GPIO_PIN_2
#define GRAY_UART_RX_PIN GPIO_PIN_3
#ifndef GRAY_UART_BAUDRATE
#define GRAY_UART_BAUDRATE 115200U /* 高速巡线建议模块配置到 115200 或 460800 */
#endif
#ifndef GRAY_UART_STALE_TIMEOUT_MS
#define GRAY_UART_STALE_TIMEOUT_MS 20U /* 超过此时间无新字节则判定通信超时 */
#endif
#endif
#define MOTOR_DIRECTION_PORT GPIOB
#define MOTOR_LEFT_IN1 GPIO_PIN_12
#define MOTOR_LEFT_IN2 GPIO_PIN_13
#define MOTOR_RIGHT_IN1 GPIO_PIN_14
#define MOTOR_RIGHT_IN2 GPIO_PIN_15
#define MOTOR_STBY_PORT GPIOB
#define MOTOR_STBY_PIN GPIO_PIN_5
/* 2026-11-09 按用户要求两轮电机极性同时反转：左 +1（IN1 高）、右 -1（IN1 低），
 * 原左低/右高作废。编码器符号随轮向同步翻转，保持“正目标→正反馈”。 */
#define MOTOR_LEFT_FORWARD_IN1_HIGH 1
#define MOTOR_RIGHT_FORWARD_IN1_HIGH 0
#define MOTOR_PWM_PORT GPIOA
#define MOTOR_PWM_PINS (GPIO_PIN_6 | GPIO_PIN_7)
#define MOTOR_LEFT_CHANNEL TIM_CHANNEL_1
#define MOTOR_RIGHT_CHANNEL TIM_CHANNEL_2
#define MOTOR_PWM_HZ 10000U
#define BOARD_SYSCLK_HZ 64000000U
#define BOARD_PWM_PERIOD (BOARD_SYSCLK_HZ / MOTOR_PWM_HZ - 1U)
#define START_STOP_PORT GPIOB
#define START_STOP_PIN GPIO_PIN_10
/* PB10 button to GND; internal pull-up. SWD PA13/PA14 remains enabled. */

/* Hall quadrature inputs, default TIM1_CH1/2 and TIM4_CH1/2 in TI12 x4 mode. */
#define ENCODER_LEFT_PORT GPIOA
#define ENCODER_LEFT_A_PIN GPIO_PIN_8
#define ENCODER_LEFT_B_PIN GPIO_PIN_9
#define ENCODER_RIGHT_PORT GPIOB
#define ENCODER_RIGHT_A_PIN GPIO_PIN_6
#define ENCODER_RIGHT_B_PIN GPIO_PIN_7
/* PC13 状态灯（核心板蓝灯）：只报告 MPU6050 健康状态，不参与控制。
 * 上电/复位后先熄灭，初始化成功常亮、失败开始闪烁；运行期每秒复查一次，
 * 陀螺仪异常（初始化失败或已降级到编码器航向）时闪烁。 */
#define STATUS_LED_PORT GPIOC
#define STATUS_LED_PIN GPIO_PIN_13
/* 闪烁节奏：半周期 250 ms（约 2 Hz）；运行期健康复查周期 1000 ms。
 * 两者都只是指示灯参数，不进入任何控制律，可用 -D 覆盖。 */
#ifndef STATUS_LED_BLINK_HALF_PERIOD_MS
#define STATUS_LED_BLINK_HALF_PERIOD_MS 250U
#endif
#ifndef STATUS_LED_HEALTH_PERIOD_MS
#define STATUS_LED_HEALTH_PERIOD_MS 1000U
#endif
#if STATUS_LED_BLINK_HALF_PERIOD_MS < 1 || STATUS_LED_HEALTH_PERIOD_MS < 1
#error "STATUS_LED_BLINK_HALF_PERIOD_MS and STATUS_LED_HEALTH_PERIOD_MS must be >= 1"
#endif
/* 核心板 PC13 LED 一般经限流电阻接 3.3 V、低电平点亮，故默认低有效；
 * 若实物为高电平点亮，设为 0（也可用 -D STATUS_LED_ACTIVE_LOW=0 覆盖）。
 * PC13 驱动能力约 3 mA 且 GPIO 速度上限 2 MHz，仅可直驱指示灯。 */
#ifndef STATUS_LED_ACTIVE_LOW
#define STATUS_LED_ACTIVE_LOW 1
#endif
#if STATUS_LED_ACTIVE_LOW != 0 && STATUS_LED_ACTIVE_LOW != 1
#error "STATUS_LED_ACTIVE_LOW must be 0 or 1"
#endif

/* FT inputs: keep internal pulls disabled for signals above VDD + 0.3 V.
 * Open-drain outputs need a verified external pull-up, preferably to 3.3 V. */
#define ENCODER_INPUT_PULL GPIO_NOPULL

/* MPU6050 I2C1 remap: PB8=SCL, PB9=SDA; 3.3 V external pull-ups required. */
#define IMU_I2C_PORT GPIOB
#define IMU_I2C_SCL_PIN GPIO_PIN_8
#define IMU_I2C_SDA_PIN GPIO_PIN_9

/* 负压无刷风扇电调（1103 8500KV + 微型无刷电调）：使用尚未占用的 PA15 (TIM2_CH1) 输出 PWM。
 * 启用 PA15 前须配置 __HAL_AFIO_REMAP_SWJ_NOJTAG()（保留 SWD PA13/PA14）
 * 及 __HAL_AFIO_REMAP_TIM2_PARTIAL_1()（TIM2_CH1=PA15，不触碰 PB10 按键输入）。
 * 硬件 PA15 外接 10 kΩ 下拉电阻（R5），上电复位期间保持低电平防止电调误解锁。 */
#ifndef ESC_ENABLED
#define ESC_ENABLED 1
#endif
#if ESC_ENABLED != 0 && ESC_ENABLED != 1
#error "ESC_ENABLED must be 0 or 1"
#endif
#define ESC_PWM_TIMER TIM2
#define ESC_PWM_PORT GPIOA
#define ESC_PWM_PIN GPIO_PIN_15
#define ESC_PWM_CHANNEL TIM_CHANNEL_1
/* 50 Hz 兼容全部传统电调；若所用微电调支持 400 Hz PWM，可改为 400U 获得 8x 动态负压响应。 */
#ifndef ESC_PWM_HZ
#define ESC_PWM_HZ 50U
#endif
#define ESC_MIN_US 1000U
#define ESC_MAX_US 2000U

#endif
