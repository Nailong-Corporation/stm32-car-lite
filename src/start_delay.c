#include "start_delay.h"

void start_delay_init(StartDelay *sd)
{
    if (!sd) return;
    sd->armed = false;
    sd->start_ms = 0U;
    sd->delay_ms = 0U;
}

void start_delay_cancel(StartDelay *sd)
{
    start_delay_init(sd);
}

bool start_delay_arm(StartDelay *sd, uint32_t now_ms, uint32_t delay_ms)
{
    if (!sd) return delay_ms == 0U;
    if (delay_ms == 0U) {
        start_delay_init(sd);
        return true;
    }
    if (sd->armed) return false;
    sd->armed = true;
    sd->start_ms = now_ms;
    sd->delay_ms = delay_ms;
    return false;
}

bool start_delay_update(StartDelay *sd, uint32_t now_ms)
{
    if (!sd || !sd->armed) return false;
    if ((uint32_t)(now_ms - sd->start_ms) >= sd->delay_ms) {
        start_delay_init(sd);
        return true;
    }
    return false;
}

uint32_t start_delay_remaining_ms(const StartDelay *sd, uint32_t now_ms)
{
    if (!sd || !sd->armed) return 0U;
    uint32_t elapsed = (uint32_t)(now_ms - sd->start_ms);
    return elapsed >= sd->delay_ms ? 0U : (sd->delay_ms - elapsed);
}

void start_request_filter_init(StartRequestFilter *filter)
{
    if (!filter) return;
    filter->has_token = false;
    filter->last_token = 0U;
}

bool start_request_filter_accept(StartRequestFilter *filter, uint32_t raw_request,
                                 bool can_accept_start)
{
    if ((raw_request & 0xFFFFU) != CONTROL_REQUEST_START) return false;
    uint16_t token = (uint16_t)(raw_request >> 16);
    if (filter && token != 0U && filter->has_token && filter->last_token == token) {
        return false;
    }
    if (filter && token != 0U) {
        filter->has_token = true;
        filter->last_token = token;
    }
    return can_accept_start;
}
