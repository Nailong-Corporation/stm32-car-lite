#ifndef GRAY_BUS_CONFIG_H
#define GRAY_BUS_CONFIG_H

/* ==================== 灰度传感器总线模式编译开关（三选一） ====================
 * 修改此处的 GRAY_BUS_MODE（或通过 -DGRAY_BUS_MODE=... 覆盖）后重新编译，
 * 仅开启对应模式才会编译其 HAL/底层驱动代码，节省 STM32F103C8 64 KB Flash：
 *   GRAY_BUS_GPIO (0)：默认 8 路数字 GPIO（PA0..PA5 + PB0..PB1，板载 MCU 自动校准）。
 *   GRAY_BUS_I2C  (1)：复用未使用的灰度接口 PA4(SCL) / PA5(SDA) 独立软件 I2C，
 *                      与 MPU6050 硬件 I2C1(PB8/PB9) 物理隔离，防止总线故障耦合。
 *   GRAY_BUS_UART (2)：复用未使用的灰度接口 PA2(USART2_TX) / PA3(USART2_RX) 硬件 USART2，
 *                      非阻塞读取，不与 TIM1(PA8/PA9) 编码器或 PB10 按键冲突。 */
#define GRAY_BUS_GPIO 0
#define GRAY_BUS_I2C  1
#define GRAY_BUS_UART 2

#ifndef GRAY_BUS_MODE
#define GRAY_BUS_MODE GRAY_BUS_GPIO
#endif
#if GRAY_BUS_MODE != GRAY_BUS_GPIO && GRAY_BUS_MODE != GRAY_BUS_I2C && GRAY_BUS_MODE != GRAY_BUS_UART
#error "GRAY_BUS_MODE must be GRAY_BUS_GPIO(0), GRAY_BUS_I2C(1), or GRAY_BUS_UART(2)"
#endif

#endif
