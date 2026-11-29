#include "encoder.h"
#include "board_config.h"
#include "motion_config.h"

static TIM_HandleTypeDef left_timer, right_timer;
static bool ready;
#if ENCODER_INPUT_MODE == ENCODER_MODE_PULSE_DIR
static uint16_t last_raw_left, last_raw_right;
static uint16_t accum_left, accum_right;
#endif

/**
 * @brief 初始化左右编码器输入引脚（默认 A=脉冲计速、B=DIR 方向电平；正交模式为 A/B 相）。
 * 这里只配置 GPIO；启用定时器计数由 encoder_init() 完成。
 */
void encoder_gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pins = {0};
    pins.Mode = GPIO_MODE_INPUT;
    pins.Pull = ENCODER_INPUT_PULL;
    pins.Pin = ENCODER_LEFT_A_PIN | ENCODER_LEFT_B_PIN;
    HAL_GPIO_Init(ENCODER_LEFT_PORT, &pins);
    pins.Pin = ENCODER_RIGHT_A_PIN | ENCODER_RIGHT_B_PIN;
    HAL_GPIO_Init(ENCODER_RIGHT_PORT, &pins);
}

/**
 * @brief 初始化编码器定时器（TIM1 或 TIM4）。
 * - ENCODER_MODE_PULSE_DIR：配置为 TI1FP1 上升沿硬件外部时钟计数（零中断开销），方向由 DIR 引脚提供。
 * - ENCODER_MODE_QUADRATURE_X2/X4：配置为 16 位正交编码器模式。
 */
static bool timer_init(TIM_HandleTypeDef *timer, TIM_TypeDef *instance)
{
    timer->Instance = instance;
    timer->Init.Prescaler = 0;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = 65535U; // 计数器回绕
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
#if ENCODER_INPUT_MODE == ENCODER_MODE_PULSE_DIR
    if (HAL_TIM_Base_Init(timer) != HAL_OK) return false;
    TIM_ClockConfigTypeDef clock = {0};
    clock.ClockSource = TIM_CLOCKSOURCE_TI1;
    clock.ClockPolarity = TIM_CLOCKPOLARITY_RISING;
    clock.ClockPrescaler = TIM_CLOCKPRESCALER_DIV1;
    clock.ClockFilter = ENCODER_INPUT_FILTER;
    return HAL_TIM_ConfigClockSource(timer, &clock) == HAL_OK;
#else
    TIM_Encoder_InitTypeDef config = {0};
#if ENCODER_INPUT_MODE == ENCODER_MODE_QUADRATURE_X2
    config.EncoderMode = TIM_ENCODERMODE_TI1;
#else
    config.EncoderMode = TIM_ENCODERMODE_TI12;
#endif
    config.IC1Polarity = config.IC2Polarity = TIM_ICPOLARITY_RISING;
    config.IC1Selection = config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC1Prescaler = config.IC2Prescaler = TIM_ICPSC_DIV1;
    config.IC1Filter = config.IC2Filter = ENCODER_INPUT_FILTER;
    return HAL_TIM_Encoder_Init(timer, &config) == HAL_OK;
#endif
}

/**
 * @brief 初始化并启动左右编码器计数，成功后才允许读取计数快照。
 * 右路启动失败时停止已启动的左路并返回 false；主循环仅在编码器模式调用。
 */
bool encoder_init(void)
{
    ready = false;
    encoder_gpio_init();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    if (!timer_init(&left_timer, TIM1) || !timer_init(&right_timer, TIM4)) return false;
    __HAL_TIM_SET_COUNTER(&left_timer, 0);
    __HAL_TIM_SET_COUNTER(&right_timer, 0);
#if ENCODER_INPUT_MODE == ENCODER_MODE_PULSE_DIR
    last_raw_left = 0U;
    last_raw_right = 0U;
    accum_left = 0U;
    accum_right = 0U;
    if (HAL_TIM_Base_Start(&left_timer) != HAL_OK) return false;
    if (HAL_TIM_Base_Start(&right_timer) != HAL_OK) {
        (void)HAL_TIM_Base_Stop(&left_timer);
        return false;
    }
#else
    if (HAL_TIM_Encoder_Start(&left_timer, TIM_CHANNEL_ALL) != HAL_OK) return false;
    if (HAL_TIM_Encoder_Start(&right_timer, TIM_CHANNEL_ALL) != HAL_OK) {
        (void)HAL_TIM_Encoder_Stop(&left_timer, TIM_CHANNEL_ALL);
        return false;
    }
#endif
    ready = true;
    return true;
}

/**
 * @brief 读取左右编码器当前 16 位计数，写入 counts。
 * Pulse+DIR 模式下由硬件脉冲增量与 DIR 引脚电平合成有符号 16 位回绕计数，
 * 使上层 odometry 的模差逻辑与正交模式完全统一。
 */
bool encoder_read(EncoderCounts *counts)
{
    if (!ready || counts == 0) return false;
#if ENCODER_INPUT_MODE == ENCODER_MODE_PULSE_DIR
    uint16_t raw_left = (uint16_t)__HAL_TIM_GET_COUNTER(&left_timer);
    GPIO_PinState dir_left = HAL_GPIO_ReadPin(ENCODER_LEFT_PORT, ENCODER_LEFT_B_PIN);
    uint16_t raw_right = (uint16_t)__HAL_TIM_GET_COUNTER(&right_timer);
    GPIO_PinState dir_right = HAL_GPIO_ReadPin(ENCODER_RIGHT_PORT, ENCODER_RIGHT_B_PIN);
    uint16_t delta_left = (uint16_t)(raw_left - last_raw_left);
    uint16_t delta_right = (uint16_t)(raw_right - last_raw_right);
    last_raw_left = raw_left;
    last_raw_right = raw_right;
    accum_left = dir_left == GPIO_PIN_SET ? (uint16_t)(accum_left + delta_left)
                                          : (uint16_t)(accum_left - delta_left);
    accum_right = dir_right == GPIO_PIN_SET ? (uint16_t)(accum_right + delta_right)
                                            : (uint16_t)(accum_right - delta_right);
    counts->left = accum_left;
    counts->right = accum_right;
#else
    /* Two sequential hardware snapshots; not exactly simultaneous. */
    counts->left = (uint16_t)__HAL_TIM_GET_COUNTER(&left_timer);
    counts->right = (uint16_t)__HAL_TIM_GET_COUNTER(&right_timer);
#endif
    return true;
}
