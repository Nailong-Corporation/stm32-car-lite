#ifndef GRAY_DRIVER_H
#define GRAY_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

/* 灰度传感器硬件采集抽象层：
 * 按 gray_bus_config.h 的 GRAY_BUS_MODE 编译对应接口（GPIO 多路复用 / 软件 I2C / 硬件 USART2），
 * 未启用的通信协议不编译进固件。 */
bool gray_driver_init(void);

/* 读取一帧 GRAY_CHANNEL_COUNT 路原始灰度掩码（GPIO 模式默认 16 路 bit0=ch0..bit15=ch15；
 * I2C/UART 模式 8 路 bit0..bit7；约定与现有一致：白=0、黑=1）。
 * now_ms 供 UART 超时判定使用；返回 true 表示本周期拿到有效/新鲜读数。 */
bool gray_driver_read(uint32_t now_ms, uint16_t *raw_mask);

/* 最近一次总线通信是否健康（GPIO 模式恒为 true）。 */
bool gray_driver_healthy(void);

#endif
