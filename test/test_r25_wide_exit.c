/* R25（y40 西行的空心电阻）：转弯出口杆下是“宽线/空心图形”，不是歧义也不是
 * 丢线。用户 2026-11-12 实车：左转进入该行后立刻停车，DAP 显示
 * route_index=10、EXIT_RECAPTURE、observation line_mask=0x7F/white_count=7/
 * region_count=1（宽线）→ 出口搜索 12 cm 认不出“窄线出口”而失败。
 *
 * 契约：出口搜索中，若宽线图形且航向已与出口轴对齐，则按“出口已过”交棒
 * （进入 CLEARING）；航向没对齐时不交棒（仍要搜索）。只对该行（下一行 145 cm）
 * 生效，其它短连接保持原判据。
 */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__func__,__LINE__,#x); exit(1); } } while(0)

static size_t wide_row(void)
{
    size_t row = route_count;
    for (size_t i = 0; i + 1 < route_count; ++i)
        if ((route[i + 1].segment_length_cm == 145.0f ||
             route[i + 1].segment_length_cm == 142.0f ||
             route[i + 1].segment_length_cm == 135.0f) &&
            route[i].short_link_cm > 0.0f)
            row = i;
    CHECK(row < route_count);
    return row;
}

static size_t r23_row(void)
{
    size_t row = route_count;
    for (size_t i = 0; i + 1 < route_count; ++i)
        if (route[i + 1].segment_length_cm == 65.0f && route[i].short_link_cm > 0.0f)
            row = i;
    return row;
}

typedef struct { RoutePlanner p; GraySensor g; float d; uint32_t ms; } Fixture;

static void setup_row(Fixture *f, size_t row)
{
    memset(f, 0, sizeof(*f));
    route_init(&f->p, route, route_count, NULL, NULL);
    route_start(&f->p, 0, 0);
    CHECK(f->p.valid);
    route_set_speed(&f->p, 16, 16);
    gray_sensor_init(&f->g);
    f->p.index = row;
    f->p.state = ROUTE_EXECUTING;
    f->p.entry_heading = 0.0f;                 /* 出口轴 = entry + turn_target */
    f->p.origin_cm = f->p.final_segment_origin_cm = 0.0f;
    f->p.turn_exit_search = true;
    f->p.exit_component_extension_used = false;
    f->d = 60.0f;
    f->p.capture_line_cm = f->d;
    f->ms = 1000;
    f->p.capture_line_ms = f->ms;
    f->p.last_sample_ms = f->ms;
}

static void setup(Fixture *f)
{
    setup_row(f, wide_row());
}

static void feed(Fixture *f, uint8_t mask, float heading)
{
    f->d += .1f; f->ms += 5;
    GrayObservation o = gray_sensor_update(&f->g, raw_for_line(mask), true, 0);
    route_update_pose(&f->p, o, f->d, heading, f->ms, 10000, 10000);
}

int main(void)
{
    Fixture f;

    /* 宽线 0x7F（7 路，空心电阻压在杆下），航向与出口轴对齐 → 交棒。 */
    setup(&f);
    float axis = f.p.entry_heading + route_turn_target_rad(&f.p);
    for (unsigned i = 0; i < 6; ++i) feed(&f, 0x7f, axis);
    CHECK(f.p.failure == ROUTE_FAILURE_NONE);
    CHECK(f.p.state == ROUTE_CLEARING && !f.p.turn_exit_search);

    /* 同样的宽线，航向明显偏开 → 不能当出口（继续搜索而不是交棒）。 */
    setup(&f);
    for (unsigned i = 0; i < 6; ++i) feed(&f, 0x7f, axis + 0.6f);
    CHECK(f.p.failure == ROUTE_FAILURE_NONE);
    CHECK(f.p.state == ROUTE_EXECUTING && f.p.turn_exit_search);

    /* R23（y40 东行 65 cm 入口，空心电阻 0xc7/0xe3 压在出口杆下）：航向对齐 → 交棒。 */
    size_t r23 = r23_row();
    if (r23 < route_count) {
        setup_row(&f, r23);
        float r23_axis = f.p.entry_heading + route_turn_target_rad(&f.p);
        for (unsigned i = 0; i < 6; ++i) feed(&f, 0xc7, r23_axis);
        CHECK(f.p.failure == ROUTE_FAILURE_NONE);
        CHECK(f.p.state == ROUTE_CLEARING && !f.p.turn_exit_search);
    }

    printf("PASS R25 wide exit row=%zu checks=%u\n", wide_row(), checks);
    return 0;
}
