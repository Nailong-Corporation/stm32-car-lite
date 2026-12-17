#ifndef GRAY_BUS_CONFIG_H
#define GRAY_BUS_CONFIG_H

/* ==================== 灰度传感器总线模式编译开关（四选一） ====================
 * 修改此处的 GRAY_BUS_MODE（或通过 -DGRAY_BUS_MODE=... 覆盖）后重新编译，
 * 仅开启对应模式才会编译其 HAL/底层驱动代码，节省 STM32F103C8 64 KB Flash：
 *   GRAY_BUS_GPIO (0)：16 路多路复用数字采集（方式二，5 GPIO：PA10=As(5V耐压FT) 读取，
 *                      PA1..PA4=S0..S3 切换 0..15 通道）。
 *   GRAY_BUS_I2C  (1)：复用 PA4(SCL) / PA5(SDA) 独立软件 I2C（8 路模块），
 *                      与 MPU6050 硬件 I2C1(PB8/PB9) 物理隔离，防止总线故障耦合。
 *   GRAY_BUS_UART (2)：复用 PA2(USART2_TX) / PA3(USART2_RX) 硬件 USART2（8 路模块），
 *                      非阻塞读取，不与 TIM1(PA8/PA9) 编码器或 PB10 按键冲突。
 *   GRAY_BUS_ADC  (3)：默认 16 路多路复用模拟量采集（方式一，PA0/ADC1_IN0=As 读取 12-bit 模拟值，
 *                      PA1..PA4=S0..S3 切换 0..15 通道；注意 PA0 不耐 5V，模块需 3.3V 供电或分压）。 */
#define GRAY_BUS_GPIO 0
#define GRAY_BUS_I2C  1
#define GRAY_BUS_UART 2
#define GRAY_BUS_ADC  3

#ifndef GRAY_BUS_MODE
#define GRAY_BUS_MODE GRAY_BUS_ADC
#endif
#if GRAY_BUS_MODE != GRAY_BUS_GPIO && GRAY_BUS_MODE != GRAY_BUS_I2C && \
    GRAY_BUS_MODE != GRAY_BUS_UART && GRAY_BUS_MODE != GRAY_BUS_ADC
#error "GRAY_BUS_MODE must be GRAY_BUS_GPIO(0), GRAY_BUS_I2C(1), GRAY_BUS_UART(2), or GRAY_BUS_ADC(3)"
#endif

/* 灰度传感器物理通道数（8 或 16）：
 * - GRAY_BUS_GPIO / GRAY_BUS_ADC 模式默认 16 路（CD74HC4067 等 16 选 1 多路复用）；
 * - GRAY_BUS_I2C / GRAY_BUS_UART 模式默认 8 路（兼容原 8 路总线模块）。
 * 可通过 -DGRAY_CHANNEL_COUNT=8U / 16U 覆盖，以便主机兼容测试。 */
#ifndef GRAY_CHANNEL_COUNT
#if GRAY_BUS_MODE == GRAY_BUS_GPIO || GRAY_BUS_MODE == GRAY_BUS_ADC
#define GRAY_CHANNEL_COUNT 16U
#else
#define GRAY_CHANNEL_COUNT 8U
#endif
#endif
#if GRAY_CHANNEL_COUNT != 8U && GRAY_CHANNEL_COUNT != 16U
#error "GRAY_CHANNEL_COUNT must be 8U or 16U"
#endif

/* 若装车时发现通道 0..15 方向与车体左→右相反（例如 S0 在右侧），置 1 软件镜像翻转即可，无需改线。 */
#ifndef GRAY_CHANNEL_REVERSE
#define GRAY_CHANNEL_REVERSE 0
#endif
#if GRAY_CHANNEL_REVERSE != 0 && GRAY_CHANNEL_REVERSE != 1
#error "GRAY_CHANNEL_REVERSE must be 0 or 1"
#endif

/* 通道数派生的位掩码与几何宽度门槛（bit 0 = 最左 S0，bit N-1 = 最右）。 */
#if GRAY_CHANNEL_COUNT == 16U
#define GRAY_MASK_ALL                 0xFFFFU
#define GRAY_CENTER_INNER_MASK        0x0180U /* bits 7..8 */
#define GRAY_CENTER_MASK              0x03C0U /* bits 6..9 */
#define GRAY_LEFT_HALF_MASK           0x00FFU /* bits 0..7 */
#define GRAY_RIGHT_HALF_MASK          0xFF00U /* bits 8..15 */
#define GRAY_LEFT_OUTER_MASK          0x003FU /* bits 0..5 */
#define GRAY_RIGHT_OUTER_MASK         0xFC00U /* bits 10..15 */
#define GRAY_BRANCH_MIN_OUTER_BITS    3U
#define GRAY_JUNCTION_MIN_BITS        5U
#define GRAY_JUNCTION_WIDE_MIN_BITS   7U
#define GRAY_PASS_BRANCH_MIN_WIDTH    7U
#define GRAY_HISTORY_WIDE_MIN_BITS    6U /* 16 路 >=6 路(4.8 cm)即明显宽于单线，允许九宫格偏心进路口免 recent_center 误拒。 */
#define GRAY_FORK_WIDE_MIN_BITS       5U
#define GRAY_FORK_NARROW_MAX_WIDTH    3U
#define GRAY_CENTER_CLEAR_MAX_WIDTH   4U
#define GRAY_CORNER_CUE_MIN_BITS      5U
#define GRAY_CORNER_CUE_ASYM_CH       2.5f
#else
#define GRAY_MASK_ALL                 0x00FFU
#define GRAY_CENTER_INNER_MASK        0x0018U /* bits 3..4 */
#define GRAY_CENTER_MASK              0x0018U /* bits 3..4 */
#define GRAY_LEFT_HALF_MASK           0x000FU /* bits 0..3 */
#define GRAY_RIGHT_HALF_MASK          0x00F0U /* bits 4..7 */
#define GRAY_LEFT_OUTER_MASK          0x0007U /* bits 0..2 */
#define GRAY_RIGHT_OUTER_MASK         0x00E0U /* bits 5..7 */
#define GRAY_BRANCH_MIN_OUTER_BITS    2U
#define GRAY_JUNCTION_MIN_BITS        3U
#define GRAY_JUNCTION_WIDE_MIN_BITS   4U
#define GRAY_PASS_BRANCH_MIN_WIDTH    4U
#define GRAY_HISTORY_WIDE_MIN_BITS    5U
#define GRAY_FORK_WIDE_MIN_BITS       3U
#define GRAY_FORK_NARROW_MAX_WIDTH    2U
#define GRAY_CENTER_CLEAR_MAX_WIDTH   2U
#define GRAY_CORNER_CUE_MIN_BITS      3U
#define GRAY_CORNER_CUE_ASYM_CH       2.0f
#endif

/* 板上 S9 损坏时启用。编号为镜像后的逻辑通道，8 路模式无 S9。 */
#ifndef GRAY_IGNORE_S9
#define GRAY_IGNORE_S9 0
#endif
#if GRAY_IGNORE_S9 != 0 && GRAY_IGNORE_S9 != 1
#error "GRAY_IGNORE_S9 must be 0 or 1"
#endif
#if GRAY_IGNORE_S9 && GRAY_CHANNEL_COUNT == 16U
#define GRAY_MASK_DISABLED            0x0200U
#else
#define GRAY_MASK_DISABLED            0U
#endif
#define GRAY_MASK_ACTIVE              (GRAY_MASK_ALL & ~GRAY_MASK_DISABLED)

#endif
