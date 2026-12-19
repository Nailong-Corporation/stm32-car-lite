#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "gray_bus_config.h"
#include "stm32f1xx_hal.h"

/* 灰度传感器引脚映射由 gray_bus_config.h 的 GRAY_BUS_MODE 单选开关决定。 */

/* S0..S_{N-1} viewed from behind the car looking in its forward direction. */
#if GRAY_BUS_MODE == GRAY_BUS_GPIO
/* 16 路多路复用数字采集（方式二：5 个 GPIO，S0~S3 接 PA1..PA4，As 接 5V 耐压 FT 引脚 PA10）。 */
#define GRAY_MUX_SIG_PORT GPIOA
#define GRAY_MUX_SIG_PIN  GPIO_PIN_10 /* As (数字量输入；PA10 为 5V 耐压 FT 引脚，必须保持 GPIO_NOPULL 适配 5V 模块) */
#ifndef GRAY_MUX_AS_PULL
#define GRAY_MUX_AS_PULL  GPIO_NOPULL /* 浮空输入：既避免偏置光敏 threshold，也是 FT 引脚接入 5V 信号的硬要求 */
#endif
#define GRAY_MUX_SEL_PORT GPIOA
#define GRAY_MUX_S0_PIN   GPIO_PIN_1 /* S0 (bit 0) */
#define GRAY_MUX_S1_PIN   GPIO_PIN_2 /* S1 (bit 1) */
#define GRAY_MUX_S2_PIN   GPIO_PIN_3 /* S2 (bit 2) */
#define GRAY_MUX_S3_PIN   GPIO_PIN_4 /* S3 (bit 3) */
#define GRAY_MUX_SEL_PINS (GRAY_MUX_S0_PIN | GRAY_MUX_S1_PIN | GRAY_MUX_S2_PIN | GRAY_MUX_S3_PIN)
#ifndef GRAY_MUX_SETTLE_US
#define GRAY_MUX_SETTLE_US 4U /* CD74HC4067 切道后 RC 建立时间（16×4 = 64 us << 2000 us 控制周期） */
#endif
#elif GRAY_BUS_MODE == GRAY_BUS_I2C
#define GRAY_I2C_PORT GPIOA
#define GRAY_I2C_SCL_PIN GPIO_PIN_4
#define GRAY_I2C_SDA_PIN GPIO_PIN_5
#ifndef GRAY_I2C_ADDR_7BIT
#define GRAY_I2C_ADDR_7BIT 0x12U /* 亚博智能 8 路巡线模块默认 7-bit I2C 地址（原 0x4C） */
#endif
#ifndef GRAY_I2C_DIGITAL_REG
#define GRAY_I2C_DIGITAL_REG 0x30U /* 亚博智能 8 路数字状态寄存器（原 0xDD） */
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
#define GRAY_UART_STALE_TIMEOUT_MS 100U /* 超过此时间无完整新帧则判定通信超时 */
#endif
#elif GRAY_BUS_MODE == GRAY_BUS_ADC
/* 16 路多路复用模拟量采集（方式一：PA0/ADC1_IN0=As 模拟输入，PA1..PA4=S0..S3 切道）。
 * 警告：PA0 为 TTa 引脚（不耐 5V，上限 VDD+0.3V ≈ 3.6V），模块必须改接 3.3V 供电或外接分压！ */
#define GRAY_MUX_ADC_PORT     GPIOA
#define GRAY_MUX_ADC_PIN      GPIO_PIN_0 /* As -> PA0 (ADC1_IN0) */
#define GRAY_MUX_ADC_INSTANCE ADC1
#define GRAY_MUX_ADC_CHANNEL  ADC_CHANNEL_0
#define GRAY_MUX_SEL_PORT     GPIOA
#define GRAY_MUX_S0_PIN       GPIO_PIN_1 /* S0 (bit 0) */
#define GRAY_MUX_S1_PIN       GPIO_PIN_2 /* S1 (bit 1) */
#define GRAY_MUX_S2_PIN       GPIO_PIN_3 /* S2 (bit 2) */
#define GRAY_MUX_S3_PIN       GPIO_PIN_4 /* S3 (bit 3) */
#define GRAY_MUX_SEL_PINS (GRAY_MUX_S0_PIN | GRAY_MUX_S1_PIN | GRAY_MUX_S2_PIN | GRAY_MUX_S3_PIN)
#ifndef GRAY_MUX_SETTLE_US
#define GRAY_MUX_SETTLE_US 4U /* CD74HC4067 切道模拟建立时间（16 × ~6.5 us ≈ 105 us << 2000 us） */
#endif
/* 12-bit ADC 二值化阈值（0..4095），可通过 -DGRAY_ADC_THRESHOLD=... 覆盖或实测 DAP 后更新。 */
#ifndef GRAY_ADC_THRESHOLD
#define GRAY_ADC_THRESHOLD 2048U
#endif
/* 迟滞半带宽（LSB）：防止阈值边缘抖动（高过 th+hyst 置 1，低于 th-hyst 置 0）。 */
#ifndef GRAY_ADC_HYSTERESIS
#define GRAY_ADC_HYSTERESIS 80U
#endif
/* 模拟量极性：1 表示深色/蓝底 ADC 更高（>= 阈值判 raw=1，白线 < 阈值判 raw=0）；
 * 0 表示白线 ADC 更高（<= 阈值判 raw=1，白线 > 阈值判 raw=0）。 */
#ifndef GRAY_ADC_DARK_HIGH
#define GRAY_ADC_DARK_HIGH 1
#endif
#endif
#define MOTOR_DIRECTION_PORT GPIOB
#define MOTOR_LEFT_IN1 GPIO_PIN_12
#define MOTOR_LEFT_IN2 GPIO_PIN_13
#define MOTOR_RIGHT_IN1 GPIO_PIN_14
#define MOTOR_RIGHT_IN2 GPIO_PIN_15
#define MOTOR_STBY_PORT GPIOB
#define MOTOR_STBY_PIN GPIO_PIN_5
/* 2026-11-28 按实车两轮反转现象同步翻转电机极性：左（IN1 低）、右（IN1 高）。
 * 编码器符号（motion_config.h）随轮向同步翻转，保持“车头前进 → 正目标 → 正反馈”。 */
#define MOTOR_LEFT_FORWARD_IN1_HIGH 0
#define MOTOR_RIGHT_FORWARD_IN1_HIGH 1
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

/* Encoder inputs:
 * - Default PULSE+DIR mode: PA8/PB6 = Pulse A (TIM1/TIM4 TI1 external clock),
 *   PA9/PB7 = DIR level (GPIO input).
 * - Optional quadrature mode: PA8/PA9 (TIM1_CH1/2), PB6/PB7 (TIM4_CH1/2). */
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

/* 负压无刷风扇电调（1103 8500KV + 8 位 BLHeli_S 架构无刷电调，固定单向）：
 * 使用 PA15 (TIM2_CH1) 输出标准 PWM 信号（对应 A15 载板 J18 "PWM G" 焊盘与 R5 10 kΩ 下拉，亦引出至 J11.9）。
 * 接线（信号线）：
 * - 信号线（S，白/黄线）：接 PA15（因 PA15 复位默认呈 JTDI 内部弱上拉，必须保留 10 kΩ 下拉电阻到 GND [A15 载板 R5 已内置]，防止复位期间悬空误触发）；
 * - 地线（GND，黑/棕线）：必须接 STM32 GND 共地；
 * - 若电调带 BEC +5V 红线：不接（退针并热缩管/胶带绝缘），因 STM32 有独立电源，禁止并联反灌。
 * - 电机方向固定（单向运转）；若抽气方向反向，对调无刷电机任意两相线或使用 BLHeliSuite 改向。
 * 启用开关 ESC_ENABLED 在 include/motion_config.h 中配置（默认 1 启用动态油门；
 * 无论 0/1，上电均持续输出 ESC_IDLE_US 零油门脉宽防止已接电调无信号报警）。
 * 启用 PA15 须先配置 __HAL_AFIO_REMAP_TIM2_PARTIAL_1()（将 TIM2_CH1 映射到 PA15，不触碰 PB10 按键与 PB11），
 * 再配置 __HAL_AFIO_REMAP_SWJ_NOJTAG()（释放 PA15/JTDI 为普通 I/O 且保留 SWD PA13/PA14）。 */
#define ESC_PWM_TIMER TIM2
#define ESC_PWM_PORT GPIOA
#define ESC_PWM_PIN GPIO_PIN_15
#define ESC_PWM_CHANNEL TIM_CHANNEL_1
/* BLHeli_S 支持 50~400 Hz 标准 PWM；默认 400 Hz（周期 2500 us）获得 8x 动态负压响应，
 * 可用 -DESC_PWM_HZ=50U 回退至 50 Hz。 */
#ifndef ESC_PWM_HZ
#define ESC_PWM_HZ 400U
#endif
/* BLHeli_S 单向/双向模式开关：
 * 0（默认）：BLHeli_S 单向固定方向模式，1000 us 停转/解锁，油门 [0.0, 1.0] 映射至 [1000, 2000] us 正转；
 * 1：可选双向/3D 模式，1500 us 中位停转/解锁，油门 [0.0, 1.0] 映射至 [1500, 2000] us。
 * 若电调已刷写双向模式，请用 -DESC_BIDIRECTIONAL=1 覆盖。 */
#ifndef ESC_BIDIRECTIONAL
#define ESC_BIDIRECTIONAL 0
#endif
#if ESC_BIDIRECTIONAL != 0 && ESC_BIDIRECTIONAL != 1
#error "ESC_BIDIRECTIONAL must be 0 or 1"
#endif
#define ESC_MIN_US 1000U
#define ESC_NEUTRAL_US 1500U
#define ESC_MAX_US 2000U
#if ESC_BIDIRECTIONAL
#define ESC_IDLE_US ESC_NEUTRAL_US
#else
#define ESC_IDLE_US ESC_MIN_US
#endif

#endif
