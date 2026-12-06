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

/* g_control_request 编码：
 * - 0：无请求
 * - 1 (低 16 位)：发车请求；高 16 位可选携带非零 16 位批次号 token（1..65535），
 *   用于无线连续重发场景下的跨状态去重；token == 0 保持传统单次 START 兼容。
 * - 2：停车请求（STOP）。 */
#define CONTROL_REQUEST_NONE  0U
#define CONTROL_REQUEST_START 1U
#define CONTROL_REQUEST_STOP  2U

typedef struct {
    bool has_token;
    uint16_t last_token;
} StartRequestFilter;

void start_request_filter_init(StartRequestFilter *filter);

/* 判定一次发车请求是否应当被受理：
 * - 非发车请求返回 false；
 * - 同一非零 token 重复到达直接无视，返回 false；
 * - can_accept_start 为 false（已在倒计时/预增压/行驶中）时无视并返回 false，
 *   且记录非零 token 以防小车中途停机后被同一批次剩余重传包误触发二次发车；
 * - 仅在可接受发车且非重复批次时返回 true 并记录 token。 */
bool start_request_filter_accept(StartRequestFilter *filter, uint32_t raw_request,
                                 bool can_accept_start);

#endif
