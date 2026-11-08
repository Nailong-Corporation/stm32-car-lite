#include "timing_guard.h"
#include <assert.h>
#include <stdio.h>

/* 2026-11-08 现场：START 被接受的同一周期用 1 ms tick 读到 5 ms，锁存
 * LINE_STOP_FAULT 后所有 START 都变成 REJECTED_FAULT（按下启动键没反应）。
 * 保护器必须做到：单次略超预算不锁存；连续超预算或单次 2 倍预算才锁存。 */
static void rearm(TimingGuard *g)
{
    timing_guard_init(g, 5000U, 0U);
}

int main(void)
{
    TimingGuard g;
    rearm(&g);
    assert(g.budget_us == 5000U && g.hard_limit_us == 10000U);
    assert(g.peak_us == 0U && g.fault_us == 0U && g.overrun_streak == 0U);

    /* 稳态周期：无超预算，连续计数保持 0。 */
    assert(!timing_guard_update(&g, 1200U, true));
    assert(!timing_guard_update(&g, 4300U, true));
    assert(g.overrun_streak == 0U && g.fault_us == 0U);
    assert(g.peak_us == 4300U);

    /* 关键回归：接受 START 的那一轮 5.0 ms（旧 tick 量化会误判 5 ms）后
     * 立即回到稳态，不得锁存故障，否则车永远起不来。 */
    rearm(&g);
    assert(!timing_guard_update(&g, 5000U, true)); /* 超预算第 1 个周期：只记录 */
    assert(g.overrun_streak == 1U && g.fault_us == 0U);
    assert(!timing_guard_update(&g, 1500U, true)); /* 下一周期补回节拍：解除 */
    assert(g.overrun_streak == 0U && g.fault_us == 0U && g.peak_us == 5000U);

    /* 未达预算不产生锁存，即使刚好差 1 us。 */
    rearm(&g);
    assert(!timing_guard_update(&g, 4999U, true));
    assert(!timing_guard_update(&g, 4999U, true));
    assert(g.overrun_streak == 0U && g.fault_us == 0U);

    /* 连续 2 个周期超预算才锁存，且故障耗时记录当次值。 */
    rearm(&g);
    assert(!timing_guard_update(&g, 5200U, true));
    assert(timing_guard_update(&g, 5100U, true));
    assert(g.fault_us == 5100U && g.overrun_streak == 2U);
    /* 锁存后保持锁定（不因后续正常周期自动解除）。 */
    assert(timing_guard_update(&g, 1200U, true));
    assert(g.fault_us == 5100U);

    /* 单次达到 2 倍预算立即锁存，不需要连续计数。 */
    rearm(&g);
    assert(timing_guard_update(&g, 10000U, true));
    assert(g.fault_us == 10000U);
    rearm(&g);
    assert(timing_guard_update(&g, 40000U, true));
    assert(g.fault_us == 40000U);

    /* 接受 START 清空统计，但保留预算；清空后可以重新判断。 */
    rearm(&g);
    assert(!timing_guard_update(&g, 5000U, true));
    timing_guard_reset(&g);
    assert(g.peak_us == 0U && g.fault_us == 0U && g.overrun_streak == 0U);
    assert(g.budget_us == 5000U && g.hard_limit_us == 10000U);
    assert(!timing_guard_update(&g, 5000U, true));
    assert(g.overrun_streak == 1U && g.fault_us == 0U);

    /* 待机/停车（armed=false）：慢周期只留峰值，不得锁死启动。
     * 现场价值：START 前 I2C 抖动造成两个慢周期，不能让车在 IDLE 就被锁成
     * REJECTED_FAULT（那正是“按下启动键没反应”的现场形态）。 */
    rearm(&g);
    assert(!timing_guard_update(&g, 8000U, false));
    assert(!timing_guard_update(&g, 9000U, false));
    assert(g.fault_us == 0U && g.overrun_streak == 0U && g.peak_us == 9000U);
    assert(!timing_guard_update(&g, 5200U, true)); /* 开始行驶后重新计数 */
    assert(timing_guard_update(&g, 5200U, true));
    assert(g.fault_us == 5200U);

    /* 防护性参数检查：预算 0 的非法配置不得产生锁存。 */
    timing_guard_init(&g, 0U, 0U);
    assert(!timing_guard_update(&g, 9000U, true));

    puts("PASS: timing guard tolerates one over-budget cycle, latches sustained/2x overruns");
    return 0;
}
