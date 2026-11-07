#include "gray_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(condition) do { ++checks; assert(condition); } while (0)

static uint8_t raw_for(uint8_t mask)
{
#if GRAY_INVERT_ENABLED
    return (uint8_t)~mask;
#else
    return mask;
#endif
}

static void check_pair(uint8_t mask, float expected_position, unsigned count)
{
    /* Previous position must never select just one edge of a reliable pair. */
    const float previous[] = {-7.0f, 0.0f, 7.0f, NAN};
    for (unsigned i = 0; i < sizeof(previous) / sizeof(previous[0]); ++i) {
        GrayObservation o = gray_classify(mask, i != 0U, previous[i]);
        CHECK(gray_is_parallel_pair(o));
        CHECK(o.kind == GRAY_VALID);
        CHECK(o.line_mask == mask && o.selected_mask == mask);
        CHECK(o.region_count == 2U && o.white_count == count);
        CHECK(fabsf(o.position - expected_position) < 0.0001f);
        CHECK(!gray_is_component_pattern(o));
    }
    GraySensor sensor;
    gray_sensor_init(&sensor);
    for (unsigned frame = 0; frame < SENSOR_FILTER_SAMPLES + 2U; ++frame) {
        GrayObservation o = gray_sensor_update(&sensor, raw_for(mask), true, -7.0f);
        CHECK(gray_is_parallel_pair(o) && o.kind == GRAY_VALID);
        CHECK(o.raw_mask == raw_for(mask));
        CHECK(o.line_mask == mask && o.selected_mask == mask);
        CHECK(o.prefilter_mask == mask && o.seam_mask == 0U);
        CHECK(fabsf(o.position - expected_position) < 0.0001f);
    }
}

/* Independent scan oracle: exact region widths, centres and empty central bits. */
static bool expected_pair(uint8_t mask, float *position)
{
    unsigned regions = 0, widths[4] = {0};
    float sums[4] = {0};
    bool active = false;
    for (unsigned i = 0; i < 8U; ++i) {
        if ((mask & (1U << i)) == 0U) { active = false; continue; }
        if (!active) { ++regions; active = true; }
        ++widths[regions - 1U];
        sums[regions - 1U] += 2.0f * (float)i - 7.0f;
    }
    if (regions != 2U || (mask & 0x18U) != 0U ||
        widths[0] > 2U || widths[1] > 2U) return false;
    float left = sums[0] / (float)widths[0];
    float right = sums[1] / (float)widths[1];
    if (left > -1.0f || right < 1.0f ||
        (mask & 0x07U) == 0U || (mask & 0xe0U) == 0U) return false;
    *position = (left + right) * 0.5f;
    return true;
}

int main(void)
{
    check_pair(0x24, 0.0f, 2);
    check_pair(0x42, 0.0f, 2);
    check_pair(0x81, 0.0f, 2);
    check_pair(0xc3, 0.0f, 4);
    check_pair(0x66, 0.0f, 4);
    check_pair(0x22, -1.0f, 2);
    check_pair(0x44, 1.0f, 2);
    /* Unequal widths: physical lines get equal weight, not each sampled bit. */
    check_pair(0x43, -0.5f, 3);
    check_pair(0xc2, 0.5f, 3);
    check_pair(0x23, -1.5f, 3);
    check_pair(0xc4, 1.5f, 3);

    GrayObservation center = gray_classify(0x18, false, 0.0f);
    CHECK(center.kind == GRAY_VALID && center.region_count == 1U);
    CHECK(center.position == 0.0f && center.selected_mask == 0x18U);
    CHECK(!gray_is_parallel_pair(center));

    const uint8_t rejected[] = {0xa5, 0x25, 0x49, 0x85, 0x19, 0x98,
                                0x1b, 0xd8, 0x27, 0xe4, 0x05, 0xa0};
    for (unsigned i = 0; i < sizeof(rejected) / sizeof(rejected[0]); ++i) {
        GrayObservation o = gray_classify(rejected[i], false, 0.0f);
        CHECK(!gray_is_parallel_pair(o));
        CHECK(o.kind == GRAY_AMBIGUOUS);
        if (o.region_count > 2U) {
            o = gray_classify(rejected[i], true, -7.0f);
            CHECK(o.kind == GRAY_AMBIGUOUS);
        }
    }

    /* Cover every mask through classification AND the raw-polarity/filter path. */
    for (unsigned mask = 0; mask < 256U; ++mask) {
        float position = 0.0f;
        bool pair = expected_pair((uint8_t)mask, &position);
        GrayObservation o = gray_classify((uint8_t)mask, false, 0.0f);
        CHECK(gray_is_parallel_pair(o) == pair);
        if (pair) {
            CHECK(o.kind == GRAY_VALID && o.selected_mask == mask);
            CHECK(fabsf(o.position - position) < 0.0001f);
        }
        GraySensor sensor;
        gray_sensor_init(&sensor);
        o = gray_sensor_update(&sensor, raw_for((uint8_t)mask), false, 0.0f);
        uint8_t expected_mask = (uint8_t)mask;
#if FLOOR_SEAM_FILTER_ENABLED
        if (!pair) expected_mask &= (uint8_t)((mask << 1U) | (mask >> 1U));
#endif
        CHECK(o.line_mask == expected_mask);
        CHECK(o.prefilter_mask == mask);
        CHECK(o.seam_mask == (uint8_t)(mask & (uint8_t)~expected_mask));
        CHECK(gray_is_parallel_pair(o) == expected_pair(expected_mask, &position));
    }

    /* Majority filtering remains active even for a trusted parallel pair. */
    GraySensor sensor;
    gray_sensor_init(&sensor);
    for (unsigned i = 0; i < SENSOR_FILTER_SAMPLES; ++i)
        (void)gray_sensor_update(&sensor, raw_for(0x24), false, 0.0f);
    GrayObservation o = gray_sensor_update(&sensor, raw_for(0x01), false, 0.0f);
    CHECK(o.line_mask == 0x24 && gray_is_parallel_pair(o));
    o = gray_sensor_update(&sensor, raw_for(0x01), false, 0.0f);
#if FLOOR_SEAM_FILTER_ENABLED
    CHECK(o.kind == GRAY_NONE && o.line_mask == 0U && o.seam_mask == 1U);
#else
    CHECK(o.kind == GRAY_VALID && o.line_mask == 1U);
#endif
    printf("PASS: parallel-pair midpoint/raw path (invert=%d seam=%d, %u checks)\n",
           GRAY_INVERT_ENABLED, FLOOR_SEAM_FILTER_ENABLED, checks);
    return 0;
}
