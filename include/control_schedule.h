#ifndef CONTROL_SCHEDULE_H
#define CONTROL_SCHEDULE_H

#include <stdbool.h>
#include <stdint.h>

/* 控制周期固定节拍调度与 DWT 真实 dt 计算。
 *
 * 1) last_control_ms 按 CONTROL_PERIOD_MS 固定递增，并在落后超过一个周期时显式补跳，
 *    避免每次用 now_ms 重新对齐导致的相位漂移；
 * 2) dt 由 DWT->CYCCNT 两次开工时刻之差换算，消除 1 ms tick 量化造成的 5/6 ms 摆动；
 * 3) 若整数毫秒间隔已超过 CONTROL_MAX_INTERVAL_MS，即使周期计数差略小也保留超时保护。 */
typedef struct {
    uint32_t period_ms;
    uint32_t max_interval_ms;
    uint32_t sysclk_hz;
    uint32_t last_control_ms;
    uint32_t last_work_cycles;
    bool have_last_cycles;
} ControlSchedule;

void control_schedule_init(ControlSchedule *schedule, uint32_t now_ms, uint32_t now_cycles,
                           bool cycle_counter_ready, uint32_t period_ms,
                           uint32_t max_interval_ms, uint32_t sysclk_hz);

bool control_schedule_step(ControlSchedule *schedule, uint32_t now_ms, uint32_t now_cycles,
                           bool cycle_counter_ready, uint32_t *interval_ms_out,
                           float *dt_s_out);

#endif
