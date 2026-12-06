#include "main.h"
#include "mpu6050.h"
#include "status_led.h"

/**
 * @brief 处理系统滴答中断，递增 HAL 毫秒时基并给状态灯提供 1 s 复查时基；
 * 不在中断内执行控制算法，也不在中断里读写 I2C。
 */
void SysTick_Handler(void) { HAL_IncTick(); status_led_tick(); }
/**
 * @brief 不可屏蔽中断入口，转入统一异常处理以请求电机停车。
 */
void NMI_Handler(void) { Error_Handler(); }
/**
 * @brief 硬故障中断入口，转入统一异常处理以请求电机停车。
 */
void HardFault_Handler(void) { Error_Handler(); }
/**
 * @brief 内存管理故障入口，转入统一异常处理以请求电机停车。
 */
void MemManage_Handler(void) { Error_Handler(); }
/**
 * @brief 总线访问故障入口，转入统一异常处理以请求电机停车。
 */
void BusFault_Handler(void) { Error_Handler(); }
/**
 * @brief 指令或处理器使用故障入口，转入统一异常处理以请求电机停车。
 */
void UsageFault_Handler(void) { Error_Handler(); }
#if MPU6050_ENABLED && defined(STM32F1)
void I2C1_EV_IRQHandler(void) { mpu6050_i2c_ev_irq(); }
void I2C1_ER_IRQHandler(void) { mpu6050_i2c_er_irq(); }
void DMA1_Channel7_IRQHandler(void) { mpu6050_dma_rx_irq(); }
#endif
