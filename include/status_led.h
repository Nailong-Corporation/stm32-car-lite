#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

/* PC13 状态灯：报告陀螺仪（MPU6050）健康状态，不参与控制。
 * - 上电/复位后先熄灭；初始化结果出来：成功常亮，失败立即开始闪烁。
 * - 运行期每 STATUS_LED_HEALTH_PERIOD_MS（1 s）复查一次：陀螺仪可用则常亮，
 *   异常（初始化失败或已降级到编码器航向）则闪烁（250 ms 亮 / 250 ms 灭）。
 * SysTick 中断只提供 1 s 时基/置标志，真正的 I2C 采样仍在 5 ms 控制循环里做：
 * 在中断里读传感器会阻塞控制周期，也会与主循环的 I2C 事务互相破坏。 */
void status_led_init(void);
/* 上电/复位后只调用一次：传陀螺仪初始化结果，成功常亮、失败闪烁。 */
void status_led_set_imu_init_result(bool imu_init_ok);
/* 在 SysTick 中断（1 ms）里调用：只累加计数、每 1 s 置一次健康复查标志，
 * 不访问 GPIO 以外的外设、不阻塞、不读 I2C。 */
void status_led_tick(void);
/* 每个控制周期调用：gyro_ok 表示本周期陀螺仪可用（初始化成功且未降级）。
 * 内部每秒锁存一次判定，其余周期只按 now_ms 推进闪烁相位（非阻塞）。 */
void status_led_update(uint32_t now_ms, bool gyro_ok);

#endif
