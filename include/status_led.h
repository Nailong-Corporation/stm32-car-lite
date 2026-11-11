#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>

/* PC13 状态灯：只表示“上电/复位后的陀螺仪初始化结果”，不参与控制，
 * 也不随运行期 IMU 降级变化。初始化前熄灭；成功后常亮。 */
void status_led_init(void);
/* 上电/复位后只调用一次：传陀螺仪初始化结果，成功常亮，失败保持熄灭。 */
void status_led_set_imu_init_result(bool imu_init_ok);

#endif
