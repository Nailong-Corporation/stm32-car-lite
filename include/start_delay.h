#ifndef START_DELAY_H
#define START_DELAY_H

#include <stdbool.h>
#include <stdint.h>

/* 按下 START 后的非阻塞启动延时状态机（支持随时取消与 32 位毫秒计数回绕）。 */
typedef struct {
    bool armed;        /* 是否正在倒计时等待启动 */
    uint32_t start_ms; /* 触发倒计时的时刻（ms） */
    uint32_t delay_ms; /* 设定的延时时长（ms） */
} StartDelay;

void start_delay_init(StartDelay *sd);
void start_delay_cancel(StartDelay *sd);

/* 尝试启动倒计时：
 * - delay_ms == 0：不进入倒计时，返回 true 表示可立即启动；
 * - delay_ms > 0 且尚未 armed：锁存 start_ms 并进入倒计时，返回 false；
 * - 已处于 armed：保持原倒计时不重置，返回 false。 */
bool start_delay_arm(StartDelay *sd, uint32_t now_ms, uint32_t delay_ms);

/* 推进倒计时：满 delay_ms 后自动复位 armed 并一次性返回 true，否则返回 false。 */
bool start_delay_update(StartDelay *sd, uint32_t now_ms);

/* 返回当前剩余延时（ms）；未 armed 或已到期时返回 0。 */
uint32_t start_delay_remaining_ms(const StartDelay *sd, uint32_t now_ms);

#endif
