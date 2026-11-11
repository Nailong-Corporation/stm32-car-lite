/* Scratch harness: print route state per frame for the 95 cm close-corner row.
 * Not compiled by PlatformIO; run manually. */
#include "route.h"
#include "gray_test_input.h"
#include <stdio.h>
#include <string.h>

int main(void)
{
    RouteStep rows[ROUTE_MAX_STEPS];
    memcpy(rows, route, route_count * sizeof(route[0]));
    printf("count=%zu row13=%d/%g row14=%d/%g\n", route_count,
           (int) route[13].segment_length_cm, route[13].turn_approach_cm,
           (int) route[14].segment_length_cm, route[14].turn_approach_cm);
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 13;
    p.origin_cm = p.final_segment_origin_cm = 0;
    p.junctions_seen = 0;
    route_set_speed(&p, 20, 20);

    GraySensor g;
    gray_sensor_init(&g);
    float d = 65.6f;
    unsigned ms = 0;
    const char *names[] = {"none", "center", "branch"};
    for (unsigned i = 0; i < 40; ++i) {
        const char *step = "none";
        if (i < 6) step = "center";
        else if (i < 11) step = "FF";
        else if (i < 19) step = "center";
        else if (i < 23) step = "branch";
        else step = "center";
        uint8_t mask = !strcmp(step, "FF") ? 0xff :
                       !strcmp(step, "center") ? 0x18 : 0x1f;
        GrayObservation o = {0};
        for (unsigned k = 0; k < SENSOR_FILTER_SAMPLES; ++k)
            o = gray_sensor_update(&g, raw_for_line(mask), true, 0);
        d += (i < 6 || i >= 37) ? 0.0f : 0.1f;
        ms += 5;
        route_update_pose(&p, o, d, 0, ms, 10000, 10000);
        printf("%2u %-7s d=%7.3f mask=%02x st=%d cnt=%u pass=%d cand=%u kind=%d "
               "ready=%d appr=%d gate_at=%6.3f\n",
               i, step, (double) d, o.line_mask, p.state, p.junctions_seen,
               p.passing_junction, p.candidate_count, (int) p.candidate_kind,
               route_target_ready(&p, d, false), p.turn_approaching,
               (double) (95 - ROUTE_GATE_LOOKAHEAD_CM));
        if (p.state == ROUTE_FAILED) break;
    }
    (void) names;
    return 0;
}
