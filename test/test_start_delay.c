#include "control_config.h"
#include "start_delay.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(START_DELAY_MS == 5000U);

    /* 1. 默认 5000 ms 倒计时：满 5 s 前不触发，满 5 s 一次性触发并自动 disarm。 */
    StartDelay sd;
    start_delay_init(&sd);
    assert(!sd.armed);
    assert(!start_delay_update(&sd, 100U));
    assert(start_delay_remaining_ms(&sd, 100U) == 0U);

    assert(!start_delay_arm(&sd, 1000U, START_DELAY_MS));
    assert(sd.armed);
    assert(start_delay_remaining_ms(&sd, 1000U) == 5000U);
    assert(!start_delay_update(&sd, 1000U));
    assert(!start_delay_update(&sd, 3500U));
    assert(start_delay_remaining_ms(&sd, 3500U) == 2500U);
    assert(!start_delay_update(&sd, 5999U));
    assert(start_delay_remaining_ms(&sd, 5999U) == 1U);

    /* 重复 arm 不重置原倒计时。 */
    assert(!start_delay_arm(&sd, 5999U, START_DELAY_MS));
    assert(start_delay_remaining_ms(&sd, 5999U) == 1U);

    /* 到达 5000 ms 一次性触发并清除状态。 */
    assert(start_delay_update(&sd, 6000U));
    assert(!sd.armed);
    assert(start_delay_remaining_ms(&sd, 6000U) == 0U);
    assert(!start_delay_update(&sd, 6002U));

    /* 2. 倒计时中途取消（再次按键或俯仰保护）：取消后不再触发。 */
    assert(!start_delay_arm(&sd, 10000U, START_DELAY_MS));
    assert(sd.armed);
    assert(!start_delay_update(&sd, 12000U));
    start_delay_cancel(&sd);
    assert(!sd.armed);
    assert(start_delay_remaining_ms(&sd, 12000U) == 0U);
    assert(!start_delay_update(&sd, 16000U));

    /* 3. delay_ms == 0：立即返回 true 且不进入倒计时。 */
    assert(start_delay_arm(&sd, 20000U, 0U));
    assert(!sd.armed);
    assert(!start_delay_update(&sd, 20000U));

    /* 4. uint32_t 毫秒计数回绕边界。 */
    uint32_t near_wrap = UINT32_MAX - 1999U;
    assert(!start_delay_arm(&sd, near_wrap, START_DELAY_MS));
    assert(start_delay_remaining_ms(&sd, near_wrap + 2000U) == 3000U); /* wraps to 0 */
    assert(!start_delay_update(&sd, 2999U));
    assert(start_delay_remaining_ms(&sd, 2999U) == 1U);
    assert(start_delay_update(&sd, 3000U));
    assert(!sd.armed);

    /* 5. 无线连续发车去重：同批次重发一律无视，行驶中/延时中无视，新批次可再次发车。 */
    StartRequestFilter filter;
    start_request_filter_init(&filter);
    const uint32_t burst_a = (0x1234U << 16) | CONTROL_REQUEST_START;
    const uint32_t burst_b = (0x1235U << 16) | CONTROL_REQUEST_START;

    assert(!start_request_filter_accept(&filter, CONTROL_REQUEST_NONE, true));
    assert(!start_request_filter_accept(&filter, CONTROL_REQUEST_STOP, true));

    /* 首次收到批次 A：空闲态受理。 */
    assert(start_request_filter_accept(&filter, burst_a, true));
    /* 10 秒窗口内重复收到批次 A（无论在延时中、运行中还是中途停机回到空闲）：全部无视。 */
    assert(!start_request_filter_accept(&filter, burst_a, false));
    assert(!start_request_filter_accept(&filter, burst_a, true));

    /* 行驶中收到新批次 B：无视且锁存批次 B，随后停机也不被剩余重传包误触发。 */
    assert(!start_request_filter_accept(&filter, burst_b, false));
    assert(!start_request_filter_accept(&filter, burst_b, true));

    /* 再次发起全新批次 C：空闲态受理。 */
    const uint32_t burst_c = (0x5678U << 16) | CONTROL_REQUEST_START;
    assert(start_request_filter_accept(&filter, burst_c, true));

    /* 传统无批次号 (token=0) 的纯 1U 请求保持兼容：空闲受理，运行中无视。 */
    assert(start_request_filter_accept(&filter, CONTROL_REQUEST_START, true));
    assert(!start_request_filter_accept(&filter, CONTROL_REQUEST_START, false));
    assert(start_request_filter_accept(&filter, CONTROL_REQUEST_START, true));

    puts("PASS: start_delay & start_request_filter");
    return 0;
}
