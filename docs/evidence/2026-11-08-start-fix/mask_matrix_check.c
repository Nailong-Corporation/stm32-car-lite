/* 2026-11-08 START gate matrix checker (task-2, read-only analysis aid).
 *
 * Links the REAL firmware sources (src/gray_sensor.c, src/route.c,
 * src/route_table.c) so the classification columns are produced by the shipped
 * code, not by a re-implementation. Only the two predicates that line_follow.c
 * applies on top of the observation are copied verbatim here, with the source
 * line numbers noted:
 *
 *   narrow  = route_is_narrow_line(obs) || gray_is_parallel_pair(obs)   line_follow.c:438-441
 *   stable  = valid_count >= LINE_CONFIRM_SAMPLES                      line_follow.c:442
 *   accept  = !locked(stop_reason) && stable && route_is_narrow_line(obs)  line_follow.c:52-63
 *
 * Build/run: see the command recorded in code-analysis.md.
 */
#include "gray_sensor.h"
#include "line_follow.h"
#include "control_config.h"
#include "motion_config.h"
#include "route.h"

#include <stdio.h>
#include <string.h>

static const char *kind_name(GrayKind k)
{
    switch (k) {
    case GRAY_VALID: return "VALID";
    case GRAY_NONE: return "NONE";
    default: return "AMBIGUOUS";
    }
}

typedef struct { unsigned stable_frame; bool accepted; bool never_narrow; } SimResult;

/* One line_follow_update cycle in IDLE: no stop_reason, odometry ready,
 * start_request only on the last frame. have_previous is false because
 * line_follow_have_recent_position() needs have_reliable, which is false in
 * IDLE (line_follow.c:177-180). */
static SimResult simulate(uint8_t mask, unsigned frames)
{
    GraySensor sensor;
    gray_sensor_init(&sensor);
    unsigned valid_count = 0;
    SimResult r = {0, false, true};
    uint8_t filtered_seen = 0;
    for (unsigned i = 1; i <= frames; ++i) {
        GrayObservation obs = gray_sensor_update(&sensor, mask, false, 0.0f);
        filtered_seen = obs.line_mask;
        bool narrow = route_is_narrow_line(obs) || gray_is_parallel_pair(obs);
        if (narrow) {
            r.never_narrow = false;
            if (valid_count < LINE_CONFIRM_SAMPLES) ++valid_count;
        } else {
            valid_count = 0;
        }
        bool stable = valid_count >= LINE_CONFIRM_SAMPLES;
        if (stable && r.stable_frame == 0) r.stable_frame = i;
        if (i == frames) {
            /* start_allowed(): stop_reason NONE -> not locked; then line gate. */
            r.accepted = stable && route_is_narrow_line(obs);
        }
    }
    (void)filtered_seen;
    return r;
}

int main(void)
{
    static const uint8_t masks[] = {
        0x18, 0x28, 0x38, 0x3c, 0x7f, 0xff, 0x0c, 0x10, 0x01, 0x21,
        0x24, 0x30, 0x70, 0x03, 0xc0, 0x0f, 0xc3, 0x23, 0x99, 0x3f,
        0x00, 0x08, 0x80, 0x81, 0x42, 0xc1,
        0x3e, 0xfc, 0x83, 0x07, 0xe0
    };
    const unsigned frames = 10U;
    printf("SENSOR_MAX_REGION_WIDTH=%u SENSOR_FILTER_SAMPLES=%u LINE_CONFIRM_SAMPLES=%u "
           "ENCODER_CONTROL=%d GRAY_INVERT=%d\n",
           (unsigned)SENSOR_MAX_REGION_WIDTH, (unsigned)SENSOR_FILTER_SAMPLES,
           (unsigned)LINE_CONFIRM_SAMPLES, (int)ENCODER_CONTROL_ENABLED,
           (int)GRAY_INVERT_ENABLED);
    printf("%-9s %-6s %-3s %-3s %-8s %-4s %-4s %-6s %-4s %-7s %s\n",
           "mask", "kind", "rgc", "wc", "position", "pair", "narrow", "comp",
           "stab", "accept", "note");
    for (size_t i = 0; i < sizeof(masks) / sizeof(masks[0]); ++i) {
        uint8_t m = masks[i];
        GrayObservation o = gray_classify(m, false, 0.0f);
        GrayObservation oc = gray_classify(m, true, 0.0f);
        SimResult r = simulate(m, frames);
        char note[96];
        if (o.white_count == 0) {
            snprintf(note, sizeof(note), "no target bits");
        } else if (gray_is_parallel_pair(o)) {
            snprintf(note, sizeof(note),
                     "parallel pair (counted narrow; START gates on single region only)");
        } else if (o.region_count > 1) {
            snprintf(note, sizeof(note),
                     "multi-region; continuity(prev=0)->%s rc=%u pos=%.1f",
                     kind_name(oc.kind), oc.region_count, (double)oc.position);
        } else if (o.kind == GRAY_AMBIGUOUS) {
            snprintf(note, sizeof(note), "single region width %u > %u", o.white_count,
                     (unsigned)SENSOR_MAX_REGION_WIDTH);
        } else {
            snprintf(note, sizeof(note), "ok");
        }
        printf("0x%02x       %-6s %-3u %-3u %-8.2f %-4d %-4d %-6d %-4u %-7s %s\n",
               m, kind_name(o.kind), (unsigned)o.region_count, (unsigned)o.white_count,
               (double)o.position,
               gray_is_parallel_pair(o) ? 1 : 0,
               route_is_narrow_line(o) ? 1 : 0,
               gray_is_component_pattern(o) ? 1 : 0,
               r.stable_frame, r.accepted ? "ACCEPT" : "REJECT", note);
    }
    /* Warm-up of the 3-sample majority filter on a steady all-black bar:
     * the first sample cannot pass (1 of 3 votes) so the gate cannot see the
     * true mask until the second 5 ms control frame. */
    GraySensor warm;
    gray_sensor_init(&warm);
    printf("\nwarm-up trace, steady raw_mask=0xff (GRAY_INVERT=%d):\n", (int)GRAY_INVERT_ENABLED);
    for (unsigned i = 1; i <= 5; ++i) {
        GrayObservation o = gray_sensor_update(&warm, (uint8_t)(GRAY_INVERT_ENABLED ? 0x00 : 0xff),
                                               false, 0.0f);
        printf("  frame %u: prefilter=0x%02x line_mask=0x%02x kind=%s wc=%u\n", i,
               o.prefilter_mask, o.line_mask, kind_name(o.kind), (unsigned)o.white_count);
    }
    /* Mask change latency: how many frames after moving from 0x00 to 0x18 does
     * the 3-sample majority filter publish the new bits? */
    GraySensor chg;
    gray_sensor_init(&chg);
    for (unsigned i = 1; i <= 4; ++i) {
        uint8_t raw = (i == 1) ? 0x00 : 0x18;
        GrayObservation o = gray_sensor_update(&chg, raw, false, 0.0f);
        printf("  change frame %u raw=0x%02x -> line_mask=0x%02x\n", i, raw, o.line_mask);
    }
    return 0;
}
