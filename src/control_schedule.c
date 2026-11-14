#include "control_schedule.h"

void control_schedule_init(ControlSchedule *schedule, uint32_t now_ms, uint32_t now_cycles,
                           bool cycle_counter_ready, uint32_t period_ms,
                           uint32_t max_interval_ms, uint32_t sysclk_hz)
{
    if (!schedule) return;
    schedule->period_ms = period_ms;
    schedule->max_interval_ms = max_interval_ms;
    schedule->sysclk_hz = sysclk_hz;
    schedule->last_control_ms = now_ms;
    schedule->last_work_cycles = now_cycles;
    schedule->have_last_cycles = cycle_counter_ready;
}

bool control_schedule_step(ControlSchedule *schedule, uint32_t now_ms, uint32_t now_cycles,
                           bool cycle_counter_ready, uint32_t *interval_ms_out,
                           float *dt_s_out)
{
    if (!schedule || schedule->period_ms == 0U) return false;
    uint32_t interval = (uint32_t)(now_ms - schedule->last_control_ms);
    if (interval < schedule->period_ms) return false;

    /* 固定节拍推进并在落后超过一个周期时显式补跳，保持 5 ms 相位网格不漂移。 */
    schedule->last_control_ms += schedule->period_ms;
    uint32_t behind = (uint32_t)(now_ms - schedule->last_control_ms);
    if (behind >= schedule->period_ms) {
        uint32_t missed = behind / schedule->period_ms;
        schedule->last_control_ms += missed * schedule->period_ms;
    }

    float dt_s = (float)interval / 1000.0f;
    if (cycle_counter_ready && schedule->have_last_cycles && schedule->sysclk_hz > 0U) {
        uint32_t elapsed_cycles = (uint32_t)(now_cycles - schedule->last_work_cycles);
        if (elapsed_cycles > 0U) {
            dt_s = (float)elapsed_cycles / (float)schedule->sysclk_hz;
        }
    }
    if (cycle_counter_ready) {
        schedule->last_work_cycles = now_cycles;
        schedule->have_last_cycles = true;
    }

    if (schedule->max_interval_ms > 0U && interval > schedule->max_interval_ms) {
        float max_dt_s = (float)schedule->max_interval_ms / 1000.0f;
        if (dt_s <= max_dt_s) {
            dt_s = (float)interval / 1000.0f;
        }
    }

    if (interval_ms_out) *interval_ms_out = interval;
    if (dt_s_out) *dt_s_out = dt_s;
    return true;
}
