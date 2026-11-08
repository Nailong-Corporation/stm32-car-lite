#ifndef TIMING_GUARD_H
#define TIMING_GUARD_H

#include <stdbool.h>
#include <stdint.h>

/* 控制周期耗时保护。
 *
 * 背景（2026-11-08 现场）：旧实现用 HAL_GetTick() 的 1 ms 分辨率测“本周期计算耗时”，
 * 只要真实耗时约 4.x ms 且恰好跨过 tick 边界，就会读出 5 ms 并立即锁定
 * LINE_STOP_FAULT；故障锁存后 START 一律返回 REJECTED_FAULT，表现为
 * “按下启动键完全没反应”。实测停机快照：START 被接受的同一周期就锁存了
 * FAULT，此后 2 次请求都是 REJECTED_FAULT。
 *
 * 现在的判据：
 * 1) 耗时由 CPU 周期计数器（DWT CYCCNT）精确测量，不再受 1 ms 量化影响；
 * 2) 单个周期略超预算只记录，不锁存故障（下一周期 5 ms 内会补回节拍）；
 * 3) 连续 2 个周期超预算，或单次达到 2 倍预算（真正失控），才锁存故障；
 * 4) 只在“正在受控行驶”时锁存，IDLE/STOPPED 的偶发慢周期只记录不锁死。
 * 安全语义不放宽：超预算期间仍正常停车/保持保护，绝不因为本模块继续驱动。
 */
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
