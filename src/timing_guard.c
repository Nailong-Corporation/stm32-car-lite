#include "timing_guard.h"

void timing_guard_init(TimingGuard *guard, uint32_t budget_us, uint32_t hard_limit_us)
{
    if (!guard) return;
    guard->budget_us = budget_us;
    guard->hard_limit_us = hard_limit_us != 0U ? hard_limit_us : budget_us * 2U;
    guard->peak_us = 0U;
    guard->fault_us = 0U;
    guard->overrun_streak = 0U;
}

void timing_guard_reset(TimingGuard *guard)
{
    if (!guard) return;
    guard->peak_us = 0U;
    guard->fault_us = 0U;
    guard->overrun_streak = 0U;
}

bool timing_guard_update(TimingGuard *guard, uint32_t work_us, bool armed)
{
    if (!guard || guard->budget_us == 0U) return false;
    if (guard->fault_us != 0U) return true; /* 已锁存，保持锁定直到复位。 */
    if (work_us > guard->peak_us) guard->peak_us = work_us;
    if (!armed) { /* 待机/停车：只留诊断峰值，不因一次慢周期锁死启动。 */
        guard->overrun_streak = 0U;
        return false;
    }
    if (work_us >= guard->hard_limit_us) {
        guard->overrun_streak = 2U;
        guard->fault_us = work_us;
        return true;
    }
    if (work_us >= guard->budget_us) {
        if (guard->overrun_streak < UINT8_MAX) ++guard->overrun_streak;
        if (guard->overrun_streak >= 2U) {
            /* 记录真正触发锁存的那一周期的耗时（含上一周期值里较大者）。 */
            guard->fault_us = work_us;
            return true;
        }
        return false;
    }
    guard->overrun_streak = 0U;
    return false;
}
