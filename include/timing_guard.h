#ifndef TIMING_GUARD_H
#define TIMING_GUARD_H

#include <stdbool.h>
#include <stdint.h>

/* 用 DWT 测量控制耗时。行驶时连续两次超预算或单次达到硬限才报告故障，待机时只记录峰值。 */
typedef struct {
    uint32_t budget_us;     /* 单周期计算耗时预算，通常等于控制周期 */
    uint32_t hard_limit_us; /* 单次即可锁存的上限，通常为 2 倍预算 */
    uint32_t peak_us;       /* 自上次 accepted START 以来的最大耗时，仅诊断 */
    uint32_t fault_us;      /* 触发锁存的耗时；0 表示尚未触发 */
    uint8_t overrun_streak; /* 连续超预算周期数 */
} TimingGuard;

/* 设定预算并清空统计；hard_limit_us 传入 0 时取 2 倍预算。 */
void timing_guard_init(TimingGuard *guard, uint32_t budget_us, uint32_t hard_limit_us);
/* 接受 START 时清空历史（连续计数/峰值/故障耗时），保留预算。 */
void timing_guard_reset(TimingGuard *guard);
/* 每周期调用一次：更新峰值与连续计数，返回 true 表示应锁存 LINE_STOP_FAULT。
 * armed=车正在受控行驶（TRACKING/GAP_HOLD/JUNCTION）。停车/待机时只记录峰值，
 * 不锁存：一次总线抖动不该在 IDLE 把车锁死，之后连 START 都只能返回 REJECTED_FAULT。 */
bool timing_guard_update(TimingGuard *guard, uint32_t work_us, bool armed);

#endif
