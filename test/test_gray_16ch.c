#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef TEST_GRAY_DRIVER_ONLY

#include "board_config.h"
#include "gray_driver.h"

GPIO_TypeDef fake_gpio_a, fake_gpio_b, fake_gpio_c;
static uint32_t init_sel_mode, init_sel_pull, init_sig_mode, init_sig_pull;
static bool init_sel_preloaded_low, seen_sel_init, seen_sig_init;

#if GRAY_BUS_MODE == GRAY_BUS_GPIO
static uint16_t sim_channels_mask;
#elif GRAY_BUS_MODE == GRAY_BUS_ADC
ADC_TypeDef fake_adc1;
static uint16_t sim_adc_channels[16];
static bool adc_clk_configured, adc_inited, adc_calibrated, adc_channel_configured;
static bool adc_fail_next;
#endif

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    if (state == GPIO_PIN_SET) port->output |= pins;
    else port->output &= (uint16_t)~pins;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *pins)
{
    if (port != GRAY_MUX_SEL_PORT) return;
    if ((pins->Pin & GRAY_MUX_SEL_PINS) == GRAY_MUX_SEL_PINS) {
        seen_sel_init = true;
        init_sel_mode = pins->Mode;
        init_sel_pull = pins->Pull;
        init_sel_preloaded_low = (port->output & GRAY_MUX_SEL_PINS) == 0U;
    }
#if GRAY_BUS_MODE == GRAY_BUS_GPIO
    if ((pins->Pin & GRAY_MUX_SIG_PIN) == GRAY_MUX_SIG_PIN) {
        seen_sig_init = true;
        init_sig_mode = pins->Mode;
        init_sig_pull = pins->Pull;
    }
#elif GRAY_BUS_MODE == GRAY_BUS_ADC
    if ((pins->Pin & GRAY_MUX_ADC_PIN) == GRAY_MUX_ADC_PIN) {
        seen_sig_init = true;
        init_sig_mode = pins->Mode;
        init_sig_pull = pins->Pull;
    }
#endif
}

#if GRAY_BUS_MODE == GRAY_BUS_GPIO
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GRAY_MUX_SIG_PORT && pin == GRAY_MUX_SIG_PIN);
    /* PA1..PA4 -> S0..S3 */
    uint8_t ch = (uint8_t)((port->output >> 1U) & 0x0FU);
    return ((sim_channels_mask >> ch) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
#elif GRAY_BUS_MODE == GRAY_BUS_ADC
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *periph_clk)
{
    assert(periph_clk && periph_clk->PeriphClockSelection == RCC_PERIPHCLK_ADC);
    assert(periph_clk->AdcClockSelection == RCC_ADCPCLK2_DIV6);
    adc_clk_configured = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc)
{
    assert(hadc && hadc->Instance == ADC1);
    adc_inited = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *hadc)
{
    assert(hadc && hadc->Instance == ADC1);
    adc_calibrated = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, ADC_ChannelConfTypeDef *cfg)
{
    assert(hadc && cfg && cfg->Channel == GRAY_MUX_ADC_CHANNEL);
    adc_channel_configured = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *hadc)
{
    assert(hadc && hadc->Instance == ADC1);
    return adc_fail_next ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *hadc, uint32_t timeout)
{
    assert(hadc && timeout >= 1U);
    return adc_fail_next ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *hadc)
{
    assert(hadc && hadc->Instance == ADC1);
    uint8_t ch = (uint8_t)((fake_gpio_a.output >> 1U) & 0x0FU);
    return sim_adc_channels[ch];
}
#endif

static uint16_t reverse16(uint16_t v)
{
    uint16_t out = 0U;
    for (unsigned i = 0U; i < 16U; ++i) {
        if (v & (1U << i)) out |= (uint16_t)(1U << (15U - i));
    }
    return out;
}

int main(void)
{
    assert(GRAY_CHANNEL_COUNT == 16U);
    memset(&fake_gpio_a, 0xFF, sizeof(fake_gpio_a));
    assert(gray_driver_init());
    assert(seen_sel_init && seen_sig_init);
    assert(init_sel_preloaded_low);
    assert(init_sel_mode == GPIO_MODE_OUTPUT_PP);
    assert(init_sel_pull == GPIO_NOPULL);
    assert(gray_driver_healthy());

    uint16_t raw = 0U;
    assert(!gray_driver_read(0U, NULL));

#if GRAY_BUS_MODE == GRAY_BUS_GPIO
    assert(GRAY_MUX_SIG_PORT == GPIOA);
    assert(GRAY_MUX_SIG_PIN == GPIO_PIN_10);
    assert(GRAY_MUX_AS_PULL == GPIO_NOPULL);
    assert(init_sig_mode == GPIO_MODE_INPUT);
    assert(init_sig_pull == GRAY_MUX_AS_PULL);
    assert(gray_driver_adc_values() == NULL);
    assert(gray_driver_adc_threshold() == 0U);

    static const uint16_t patterns[] = {
        0x0000U, 0xFFFFU, 0x0180U, 0x03C0U, 0x0001U, 0x8000U, 0xA55AU, 0x5AA5U
    };
    for (unsigned i = 0U; i < sizeof(patterns) / sizeof(patterns[0]); ++i) {
        sim_channels_mask = patterns[i];
        assert(gray_driver_read(i * 2U, &raw));
        uint16_t expected = GRAY_CHANNEL_REVERSE ? reverse16(patterns[i]) : patterns[i];
        assert(raw == expected);
    }

    for (unsigned ch = 0U; ch < 16U; ++ch) {
        uint16_t one = (uint16_t)(1U << ch);
        sim_channels_mask = one;
        assert(gray_driver_read(100U + ch, &raw));
        assert(raw == (GRAY_CHANNEL_REVERSE ? reverse16(one) : one));

        uint16_t zero = (uint16_t)(~one);
        sim_channels_mask = zero;
        assert(gray_driver_read(200U + ch, &raw));
        assert(raw == (GRAY_CHANNEL_REVERSE ? reverse16(zero) : zero));
    }

    printf("  [PASS] 16-ch 5-GPIO mux driver HAL tests (REVERSE=%d)\n", GRAY_CHANNEL_REVERSE);
#elif GRAY_BUS_MODE == GRAY_BUS_ADC
    assert(GRAY_MUX_ADC_PORT == GPIOA);
    assert(GRAY_MUX_ADC_PIN == GPIO_PIN_0);
    assert(init_sig_mode == GPIO_MODE_ANALOG);
    assert(adc_clk_configured && adc_inited && adc_calibrated && adc_channel_configured);
    assert(gray_driver_adc_values() != NULL);
    assert(gray_driver_adc_threshold() == GRAY_ADC_THRESHOLD);

    /* 模拟蓝底(3200) + 中间白线 ch7/ch8(900) */
    for (unsigned ch = 0U; ch < 16U; ++ch) sim_adc_channels[ch] = 3200U;
    sim_adc_channels[7] = 900U;
    sim_adc_channels[8] = 900U;
    assert(gray_driver_read(2U, &raw));
    assert(raw == (GRAY_CHANNEL_REVERSE ? reverse16(0xFE7FU) : 0xFE7FU));
    const uint16_t *vals = gray_driver_adc_values();
    assert(vals[7] == 900U && vals[8] == 900U && vals[0] == 3200U);

    /* 迟滞测试：ch7 升至阈值内 (GRAY_ADC_THRESHOLD)，应保持上一帧的 0（白）不变 */
    sim_adc_channels[7] = GRAY_ADC_THRESHOLD;
    assert(gray_driver_read(4U, &raw));
    assert(raw == (GRAY_CHANNEL_REVERSE ? reverse16(0xFE7FU) : 0xFE7FU));

    /* 超过上迟滞门槛才翻转为 1（黑/蓝底） */
    sim_adc_channels[7] = (uint16_t)(GRAY_ADC_THRESHOLD + GRAY_ADC_HYSTERESIS);
    assert(gray_driver_read(6U, &raw));
    assert(raw == (GRAY_CHANNEL_REVERSE ? reverse16(0xFEFFU) : 0xFEFFU));

    /* 故障注入：ADC 转换失败应返回 false 且 healthy=false */
    adc_fail_next = true;
    assert(!gray_driver_read(8U, &raw));
    assert(!gray_driver_healthy());
    adc_fail_next = false;
    assert(gray_driver_read(10U, &raw));
    assert(gray_driver_healthy());

    printf("  [PASS] 16-ch ADC mux driver HAL tests (REVERSE=%d)\n", GRAY_CHANNEL_REVERSE);
#endif
    return 0;
}

#else /* !TEST_GRAY_DRIVER_ONLY */

#include "gray_test_input.h"
#include "control_config.h"
#include "gray_sensor.h"
#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include "steer_control.h"

static bool nearf(float a, float b, float tol)
{
    return isfinite(a) && isfinite(b) && fabsf(a - b) <= tol;
}

#if !GRAY_IGNORE_S9
static uint16_t mirror16(uint16_t m)
{
    uint16_t out = 0U;
    for (unsigned i = 0U; i < 16U; ++i) {
        if (m & (1U << i)) out |= (uint16_t)(1U << (15U - i));
    }
    return out;
}

static void test_sensor_16ch(void)
{
    assert(GRAY_CHANNEL_COUNT == 16U);
    assert(GRAY_MASK_ALL == 0xFFFFU);
    assert(nearf(GRAY_SENSOR_HALF_SPAN_CM, 7.5f * GRAY_SENSOR_PITCH_CM, 0.001f));

    GrayObservation none = gray_classify(0x0000U, false, 0.0f);
    assert(none.kind == GRAY_NONE && none.white_count == 0U && none.region_count == 0U);

    GrayObservation full = gray_classify(0xFFFFU, false, 0.0f);
    assert(full.kind == GRAY_AMBIGUOUS && full.white_count == 16U && full.region_count == 1U);

    GrayObservation left_edge = gray_classify(0x0001U, false, 0.0f);
    assert(left_edge.kind == GRAY_VALID && nearf(left_edge.position, -7.0f, 0.001f));

    GrayObservation right_edge = gray_classify(0x8000U, false, 0.0f);
    assert(right_edge.kind == GRAY_VALID && nearf(right_edge.position, 7.0f, 0.001f));

    GrayObservation center2 = gray_classify(0x0180U, false, 0.0f);
    assert(center2.kind == GRAY_VALID && nearf(center2.position, 0.0f, 0.001f));

    GrayObservation center4 = gray_classify(0x03C0U, false, 0.0f);
    assert(center4.kind == GRAY_VALID && nearf(center4.position, 0.0f, 0.001f));

    /* 8 disjoint regions (0xAAAA) must not overflow region scratch buffers and must be AMBIGUOUS. */
    GrayObservation zebra8 = gray_classify(0xAAAAU, true, 0.0f);
    assert(zebra8.kind == GRAY_AMBIGUOUS && zebra8.region_count == 8U && zebra8.white_count == 8U);

    /* Region width boundary: 12 bits valid, 13 bits ambiguous in encoder mode. */
    GrayObservation w12 = gray_classify(0x0FFFU, false, 0.0f);
    assert(w12.kind == GRAY_VALID && w12.white_count == 12U);
    GrayObservation w13 = gray_classify(0x1FFFU, false, 0.0f);
    assert(w13.kind == GRAY_AMBIGUOUS && w13.white_count == 13U);

    /* Two-region continuity selection (0xC003: left cluster ~ -6.53, right cluster ~ +6.53). */
    assert(gray_classify(0xC003U, false, 0.0f).kind == GRAY_AMBIGUOUS);
    GrayObservation sel_l = gray_classify(0xC003U, true, -6.5f);
    assert(sel_l.kind == GRAY_VALID && sel_l.selected_mask == 0x0003U && sel_l.position < -6.0f);
    GrayObservation sel_r = gray_classify(0xC003U, true, 6.5f);
    assert(sel_r.kind == GRAY_VALID && sel_r.selected_mask == 0xC000U && sel_r.position > 6.0f);

    /* Mirror symmetry across representative 16-bit masks. */
    static const uint16_t sym_cases[] = {
        0x0001U, 0x0003U, 0x000EU, 0x0180U, 0x03C0U, 0x00F0U, 0x0FF0U, 0x300CU, 0xC003U
    };
    for (unsigned i = 0U; i < sizeof(sym_cases) / sizeof(sym_cases[0]); ++i) {
        GrayObservation a = gray_classify(sym_cases[i], false, 0.0f);
        GrayObservation b = gray_classify(mirror16(sym_cases[i]), false, 0.0f);
        assert(a.kind == b.kind && a.region_count == b.region_count && a.white_count == b.white_count);
        if (a.kind == GRAY_VALID) assert(nearf(a.position, -b.position, 0.001f));
    }

    /* 3-sample 2-of-3 majority filter & floor seam filter. */
    GraySensor gs;
    gray_sensor_init(&gs);
    GrayObservation o1 = gray_sensor_update(&gs, raw_for_line(0x0180U), false, 0.0f);
    assert(o1.kind == GRAY_VALID && o1.line_mask == 0x0180U);
    gray_sensor_update(&gs, raw_for_line(0x0180U), false, 0.0f);
    GrayObservation glitch = gray_sensor_update(&gs, raw_for_line(0x0000U), false, 0.0f);
    assert(glitch.kind == GRAY_VALID && glitch.line_mask == 0x0180U);

    gray_sensor_init(&gs);
    GrayObservation seam_test = gray_sensor_update(&gs, raw_for_line(0x8181U), false, 0.0f);
#if FLOOR_SEAM_FILTER_ENABLED
    assert(seam_test.kind == GRAY_VALID && seam_test.line_mask == 0x0180U);
    assert(seam_test.seam_mask == 0x8001U);
#else
    assert(seam_test.kind == GRAY_AMBIGUOUS && seam_test.line_mask == 0x8181U);
    assert(seam_test.seam_mask == 0x0000U);
#endif

    /* Fork selection: two regions & wide transition region. */
    float fpos = 0.0f;
    assert(gray_select_fork_position(0x300CU, -1, &fpos) && fpos < -4.0f);
    assert(gray_select_fork_position(0x300CU, 1, &fpos) && fpos > 4.0f);
    assert(gray_select_fork_position(0x0FF0U, -1, &fpos) && fpos < -2.0f);
    assert(gray_select_fork_position(0x0FF0U, 1, &fpos) && fpos > 2.0f);

    /* Steering curvature & corner cue direction on 16-ch. */
    float k_expected = (2.0f * GRAY_SENSOR_HALF_SPAN_CM) /
                       (GRAY_FORWARD_OFFSET_CM * GRAY_FORWARD_OFFSET_CM +
                        GRAY_SENSOR_HALF_SPAN_CM * GRAY_SENSOR_HALF_SPAN_CM);
    assert(nearf(steer_line_preview_curvature(7.0f), k_expected, 1e-5f));
    assert(steer_corner_cue_direction(0x0180U, 2U) == 0);
    assert(steer_corner_cue_direction(0x03C0U, 4U) == 0);
    assert(steer_corner_cue_direction(0xFFFFU, 16U) == 0);
    assert(steer_corner_cue_direction(0xFC00U, 6U) == 0); /* no center region */
    assert(steer_corner_cue_direction(0xFF80U, 9U) == 1); /* center + strong right extension */
    assert(steer_corner_cue_direction(0x01FFU, 9U) == -1); /* center + strong left extension */

    printf("  [PASS] 16-ch sensor/filter/fork/cue (invert=%d seam=%d)\n",
           GRAY_INVERT_ENABLED, FLOOR_SEAM_FILTER_ENABLED);
}

#else
static void test_sensor_16ch(void)
{
    GraySensor gs;
    gray_sensor_init(&gs);
    for (unsigned i = 0U; i < 8U; ++i) {
        uint16_t raw = raw_for_line(i & 1U ? 0x0780U : 0x0580U);
        GrayObservation o = gray_sensor_update(&gs, raw, false, 0.0f);
        assert(o.kind == GRAY_VALID && o.region_count == 1U && o.white_count == 3U);
        assert(o.line_mask == 0x0580U && o.selected_mask == o.line_mask);
        assert(o.raw_mask == raw && nearf(o.position, 7.0f / 9.0f, 0.001f));
    }
    gray_sensor_init(&gs);
    GrayObservation none = gray_sensor_update(&gs, raw_for_line(0x0200U), false, 0.0f);
    assert(none.kind == GRAY_NONE && none.prefilter_mask == 0U);
    GrayObservation split = gray_classify(0x0880U, false, 0.0f);
    assert(split.kind == GRAY_AMBIGUOUS && split.region_count == 2U);
    GrayObservation bar = gray_classify(0xFFFFU, false, 0.0f);
    assert(bar.kind == GRAY_AMBIGUOUS && bar.region_count == 1U);
    assert(bar.white_count == 15U && bar.line_mask == GRAY_MASK_ACTIVE);
    float position = 0.0f;
    assert(gray_select_fork_position(0x07C0U, 1, &position));
    assert(nearf(position, 1.4f, 0.001f));
    puts("  [PASS] disabled S9 is ignored across polarity, filtering, classification and fork steering");
}
#endif

static void test_closed_loop_16ch(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    float cm_per_cnt = 3.14159265f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV;
    float dt = 0.002f;

#if !PRESET_ROUTE_ENABLED
    /* Pure line follow: 4-bit straight clears pure_corner_dir; 0xFF80 -> 0x0000 recovers right turn;
     * 0xFFFF / 0x5555 triggers 20 ms historical heading hold. */
    LineFollow f;
    line_follow_init(&f, cal, NULL, 0U, NULL, NULL);
    GraySensor gs;
    gray_sensor_init(&gs);
    float l_cm = 0.0f, r_cm = 0.0f, h = 0.0f;
    bool saw_corner_search = false, recovered = false, saw_gap_hold = false;

    for (int step = 0; step < 1200; ++step) {
        uint32_t now_ms = (uint32_t)(step * 2);
        float vl = (f.state == LINE_IDLE) ? 0.0f : f.left_target_cm_s;
        float vr = (f.state == LINE_IDLE) ? 0.0f : f.right_target_cm_s;
        l_cm += vl * dt;
        r_cm += vr * dt;
        h += (vl - vr) * dt / WHEEL_TRACK_CM * ODOMETRY_HEADING_SCALE;
        EncoderCounts ec = {
            (uint16_t)((int32_t)(l_cm / cm_per_cnt)),
            (uint16_t)((int32_t)(r_cm / cm_per_cnt))
        };
        uint16_t line = 0x03C0U; /* 4-bit centered line */
        if (step >= 80 && step < 92) line = 0xFF80U; /* right L-corner cue */
        else if (step >= 92 && !recovered) {
            if (h > 1.35f) line = 0x0180U;
            else line = 0x0000U;
        } else if (step >= 450 && step < 470) {
            line = (step & 1) ? 0xFFFFU : 0x5555U; /* cross / zebra interference */
        }
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(
            (uint16_t)(line ^ ((step & 1) ? GRAY_MASK_DISABLED : 0U))),
            line_follow_have_recent_position(&f, now_ms), f.reliable_position);
        line_follow_update_heading_sample(&f, obs, ec, now_ms, dt, step == 2,
                                          HEADING_SAMPLE_OK, h);
        if (step == 60) assert(f.pure_corner_dir == 0);
        if (f.pure_corner_searching) saw_corner_search = true;
        if (saw_corner_search && f.state == LINE_TRACKING && step >= 95) recovered = true;
        if (step >= 453 && step < 470 && f.state == LINE_GAP_HOLD) saw_gap_hold = true;
        assert(f.state != LINE_STOPPED);
    }
    assert(saw_corner_search && recovered && saw_gap_hold);
    printf("  [PASS] 16-ch pure line follow (corner search + 20ms gap hold, invert=%d)\n",
           GRAY_INVERT_ENABLED);
#else
    /* Preset route:
     * - Step 0: 16-ch right branch 0xFF80 triggers 90-deg corner arc
     * - Step 1: 16-ch full-bar 0xFFFF triggers bar_hold + 90-deg pivot left
     * - Step 2: 16-ch 0xFFFF triggers STOP completion. */
    static const RouteStep steps[] = {
        { 50.0f, 1, RIGHT, 140.0f, 70.0f, 0.0f, true,  5.5f },
        { 50.0f, 1, LEFT,  140.0f, 70.0f, 0.0f, false, 5.5f },
        { 40.0f, 1, STOP,  120.0f, 60.0f, 0.0f, false, 0.0f }
    };
    LineFollow f;
    line_follow_init(&f, cal, steps, 3U, NULL, NULL);
    GraySensor gs;
    gray_sensor_init(&gs);
    float l_cm = 0.0f, r_cm = 0.0f, h = 0.0f;
    bool arc_seen = false, bar_hold_seen = false;

    for (int step = 0; step < 3500; ++step) {
        uint32_t now_ms = (uint32_t)(step * 2);
        float vl = (f.state == LINE_IDLE || f.state == LINE_STOPPED) ? 0.0f : f.left_target_cm_s;
        float vr = (f.state == LINE_IDLE || f.state == LINE_STOPPED) ? 0.0f : f.right_target_cm_s;
        l_cm += vl * dt;
        r_cm += vr * dt;
        h += (vl - vr) * dt / WHEEL_TRACK_CM * ODOMETRY_HEADING_SCALE;
        EncoderCounts ec = {
            (uint16_t)((int32_t)(l_cm / cm_per_cnt)),
            (uint16_t)((int32_t)(r_cm / cm_per_cnt))
        };
        float d_avg = 0.5f * (l_cm + r_cm);
        uint16_t line = 0x0180U;
        if (f.route.index == 0U && d_avg + GRAY_FORWARD_OFFSET_CM >= 48.0f &&
            d_avg + GRAY_FORWARD_OFFSET_CM <= 55.0f && f.route.state != ROUTE_EXECUTING) {
            line = 0xFF80U;
        } else if (f.route.index == 1U &&
                   (d_avg - f.route.origin_cm) + GRAY_FORWARD_OFFSET_CM >= 48.0f &&
                   (d_avg - f.route.origin_cm) + GRAY_FORWARD_OFFSET_CM <= 55.0f &&
                   f.route.state != ROUTE_EXECUTING) {
            line = 0xFFFFU;
        } else if (f.route.index == 2U && (d_avg - f.route.origin_cm) + GRAY_FORWARD_OFFSET_CM >= 38.0f) {
            line = 0xFFFFU;
        }
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(line),
            line_follow_have_recent_position(&f, now_ms), f.reliable_position);
        line_follow_update_heading_sample(&f, obs, ec, now_ms, dt, step == 2,
                                          HEADING_SAMPLE_OK, h);
        if (f.route.state == ROUTE_EXECUTING && f.route.arc_active) arc_seen = true;
        if (f.route.bar_hold_state != ROUTE_BAR_HOLD_NONE) bar_hold_seen = true;
        if (f.stop_reason == LINE_STOP_ROUTE_COMPLETE) break;
        assert(f.state != LINE_STOPPED);
    }
    assert(arc_seen && bar_hold_seen);
    assert(f.stop_reason == LINE_STOP_ROUTE_COMPLETE);
    printf("  [PASS] 16-ch preset route (corner arc + full-bar 0xFFFF + STOP, invert=%d)\n",
           GRAY_INVERT_ENABLED);
#endif
}

static void test_box_launch_16ch(void)
{
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    const float dt = 0.002f;
    const float cm_per_cnt = (3.14159265359f * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV) *
                             ODOMETRY_DISTANCE_SCALE;
#if PRESET_ROUTE_ENABLED
    const RouteStep steps[] = {
        { 50.0f, 1, STOP, 120.0f, 60.0f, 0.0f, false, 0.0f }
    };
    LineFollow f;
    line_follow_init(&f, cal, steps, 1U, NULL, NULL);
#else
    LineFollow f;
    line_follow_init(&f, cal, NULL, 0U, NULL, NULL);
#endif
    GraySensor gs;
    gray_sensor_init(&gs);
    float l_cm = 0.0f, r_cm = 0.0f, h = 0.0f;
    bool saw_full_white_seek = false;
    bool captured = false;
    float capture_travel_cm = 0.0f;

    /* 模拟方框内发车：
     * 0..12 cm: 方框内无白线 (0x0000)
     * 12..16 cm: 压过方框前边缘全白 (0xFFFF) —— 不作为歧义处理，不触发 bar_hold/路口计数
     * >16 cm: 捕到 16 路居中窄线 (0x0180) —— 从此开始计距并正常巡线 */
    for (int step = 0; step < 600; ++step) {
        uint32_t now_ms = (uint32_t)(step * 2);
        float vl = (f.state == LINE_IDLE || f.state == LINE_STOPPED) ? 0.0f : f.left_target_cm_s;
        float vr = (f.state == LINE_IDLE || f.state == LINE_STOPPED) ? 0.0f : f.right_target_cm_s;
        l_cm += vl * dt;
        r_cm += vr * dt;
        /* 在第 20 步注入一次右偏扰动，验证直行捕线期间姿态闭环纠偏。 */
        float disturb = (step == 20) ? 0.08f : 0.0f;
        h += (vl - vr) * dt / WHEEL_TRACK_CM * ODOMETRY_HEADING_SCALE + disturb;
        EncoderCounts ec = {
            (uint16_t)((int32_t)(l_cm / cm_per_cnt)),
            (uint16_t)((int32_t)(r_cm / cm_per_cnt))
        };
        float d_avg = 0.5f * (l_cm + r_cm);
        uint16_t line = 0x0000U;
        if (d_avg >= 12.0f && d_avg < 16.0f) line = 0xFFFFU;
        else if (d_avg >= 16.0f) line = 0x0180U;
        uint16_t noisy_line = (uint16_t)(line ^ ((step & 1) ? GRAY_MASK_DISABLED : 0U));
        GrayObservation obs = gray_sensor_update(&gs, raw_for_line(noisy_line),
            line_follow_have_recent_position(&f, now_ms), f.reliable_position);
        line_follow_update_heading_sample(&f, obs, ec, now_ms, dt, step == 2,
                                          HEADING_SAMPLE_OK, h);
        if (step >= 2 && !captured) {
            assert(f.start_result == LINE_START_ACCEPTED);
            assert(f.state != LINE_STOPPED);
            if (!f.start_line_seeking) {
                captured = true;
                capture_travel_cm = d_avg;
                assert(d_avg >= 16.0f);
                assert(f.state == LINE_TRACKING);
                assert(fabsf(f.odometry.distance_cm) < 0.001f);
#if PRESET_ROUTE_ENABLED
                assert(f.route.origin_cm == 0.0f && f.route.junctions_seen == 0);
                assert(f.route.bar_hold_state == ROUTE_BAR_HOLD_NONE);
#endif
            } else {
                assert(f.state == LINE_GAP_HOLD);
                assert(f.odometry.distance_cm == 0.0f);
                if (line == 0xFFFFU && obs.line_mask == GRAY_MASK_ACTIVE) saw_full_white_seek = true;
#if PRESET_ROUTE_ENABLED
                assert(f.route.bar_hold_state == ROUTE_BAR_HOLD_NONE);
                assert(f.route.junctions_seen == 0);
#endif
            }
        }
        if (captured) {
            assert(f.state == LINE_TRACKING);
            if (d_avg >= capture_travel_cm + 10.0f) break;
        }
    }
    assert(saw_full_white_seek && captured);
    assert(fabsf(h) < 0.05f);
    assert(f.odometry.distance_cm >= 9.0f && f.odometry.distance_cm <= 11.5f);
    printf("  [PASS] 16-ch box launch (straight hold + full-white 0xFFFF ignore + capture-origin, invert=%d)\n",
           GRAY_INVERT_ENABLED);
}

#if PRESET_ROUTE_ENABLED && !GRAY_IGNORE_S9
static void test_grid_junction_resilience_16ch(void)
{
    /* 1) 16 路门禁已开时，反光拆成 3 区但总白路 >= 8 路且含中心 4 路与外侧分支，
     *    即使无 recent_center 也能稳定确认触发，不报 HISTORY 拒判。 */
    {
        const RouteStep steps[] = {
            ROUTE_ARC_RIGHT_R(28.0f, 55, 55.0f, CORNER_ARC_GRID_RADIUS_CM),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 50.0f, 50.0f);
        assert(!p.have_approach_center);

        float d = 10.0f;
        uint32_t ms = 0U;
        /* 0xE187: 右侧 3 路(bits 13..15) + 中心 2 路(bits 7..8) + 左侧 3 路(bits 0..2) = 8 路拆 3 区 */
        for (int i = 0; i < 4 && p.state != ROUTE_EXECUTING; ++i) {
            d += 0.1f;
            ms += 2U;
            route_update_pose(&p, gray_classify(0xE187U, true, 0.0f),
                              d, 0.0f, ms, 0.0f, d);
        }
        assert(p.state == ROUTE_EXECUTING);
    }

    /* 2) 反例防护：无中心 4 路且仅 6 路拆区或连续 GRAY_NONE 均不得误触发盲转。 */
    {
        const RouteStep steps[] = {
            ROUTE_ARC_RIGHT_R(28.0f, 55, 55.0f, CORNER_ARC_GRID_RADIUS_CM),
            ROUTE_STOP(60.0f, 80, 50.0f),
        };
        RoutePlanner p;
        route_init(&p, steps, 2U, NULL, NULL);
        assert(p.valid);
        route_start(&p, 0.0f, 0U);
        route_set_speed(&p, 50.0f, 50.0f);
        p.arc_just_exited = true;

        float d = 24.5f;
        uint32_t ms = 0U;
        for (int i = 0; i < 5; ++i) {
            d += 0.1f;
            ms += 2U;
            route_update_pose(&p, gray_classify(0x0000U, true, 0.0f),
                              d, 0.0f, ms, 0.0f, d);
            assert(p.state == ROUTE_FOLLOW);
        }
    }

    printf("  [PASS] 16-ch grid junction resilience (8-bit split-bar confirm + no blind-turn on loss, invert=%d)\n",
           GRAY_INVERT_ENABLED);
}
#endif

#if GRAY_IGNORE_S9
static void test_s9_gap_speed(void)
{
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM, 1, 1, true
    };
    const RouteStep steps[] = {ROUTE_ARC_RIGHT(300, 195, 75), ROUTE_STOP(60, 80, 50)};
    LineFollow f;
    line_follow_init(&f, cal, steps, 2U, NULL, NULL);
    GraySensor gs;
    gray_sensor_init(&gs);
    EncoderCounts counts = {0};
    uint32_t ms = 0;
    /* 启动斜坡中和匀速时各经过一次 S9，第二次叠加全空后回中。 */
    float before = 0;
    uint32_t last = 0;
    for (int i = 0; i < 330; ++i) {
        counts.left += (uint16_t)lroundf(f.left_target_cm_s * 0.002f / f.odometry.left_cm_per_count);
        counts.right += (uint16_t)lroundf(f.right_target_cm_s * 0.002f / f.odometry.right_cm_per_count);
        ms += 2;
        uint16_t mask = 0x0180U;
        if ((i >= 75 && i < 85) || (i >= 300 && i < 310)) mask = 0x0200U;
        if (i >= 310 && i < 320) mask = 0U;
        GrayObservation o = gray_sensor_update(&gs, raw_for_line(mask), true, 0);
        line_follow_update_heading_sample(&f, o, counts, ms, .002f, i == 3, HEADING_SAMPLE_OK, 0);
        if (i == 75 || i == 300) {
            assert(f.state == LINE_TRACKING && f.base > 0);
            if (i == 300) assert(f.base > HOLD_SPEED_CM_S);
            before = f.base;
            last = f.last_reliable_ms;
        } else if ((i > 75 && i < 88) || (i > 300 && i < 323)) {
            assert(f.state == LINE_GAP_HOLD && f.abnormal && f.last_reliable_ms == last);
            assert(nearf(f.base, before, .01f));
            if (i < 86 || (i > 300 && i < 321)) assert(o.kind == GRAY_NONE && o.line_mask == 0);
        } else if (i >= 88) assert(f.state == LINE_TRACKING);
        assert(f.bypassed_stop_reason == LINE_STOP_NONE);
    }
    assert(f.route.index == 0 && !f.route.junctions_seen);
    /* 保速不刷新最后可靠位置，启用失线停车时仍按原时距停下。 */
    LineFollow lost = f;
    EncoderCounts travel = counts;
    for (unsigned i = 1; i <= 200 && lost.state != LINE_STOPPED; ++i) {
        travel.left += (uint16_t)lroundf(before * .002f / lost.odometry.left_cm_per_count);
        travel.right += (uint16_t)lroundf(before * .002f / lost.odometry.right_cm_per_count);
        line_follow_update_heading_sample(&lost, gray_classify(0x0200U, true, 0), travel,
                                          ms + 2*i, .002f, false, HEADING_SAMPLE_OK, 0);
        assert(lost.last_reliable_ms == f.last_reliable_ms);
    }
#if LINE_LOSS_STOP_ACTIVE
    assert(lost.state == LINE_STOPPED && lost.stop_reason == LINE_STOP_LOST);
#else
    assert(lost.state == LINE_GAP_HOLD && nearf(lost.base, before, .01f));
    assert(lost.bypassed_stop_reason == LINE_STOP_NONE);
#endif
#if PRESET_ROUTE_ENABLED
    /* 已到入口包络末端，即使全空也必须降至表内弯速。 */
    LineFollow braking = f;
    braking.route.origin_cm = f.odometry.distance_cm - steps[0].segment_length_cm;
    line_follow_update_heading_sample(&braking, gray_classify(0, true, 0), counts,
                                      ms + 2, .002f, false, HEADING_SAMPLE_OK, 0);
    assert(braking.state == LINE_GAP_HOLD && braking.route.state == ROUTE_FOLLOW);
    assert(nearf(braking.base, steps[0].turn_speed, .01f));
#endif
    /* 总线故障也输出 GRAY_NONE，但必须保留故障限速。 */
    line_follow_set_gray_health(&f, false);
    line_follow_update_heading_sample(&f, gray_classify(0x0180U, true, 0), counts,
                                      ms + 2, .002f, false, HEADING_SAMPLE_OK, 0);
    assert(f.state == LINE_GAP_HOLD && f.base <= HOLD_SPEED_CM_S);
    puts("  [PASS] masked S9 and empty samples preserve speed through line confirmation");
}
#endif

#if PRESET_ROUTE_ENABLED && GRAY_IGNORE_S9
static void test_triangle_exit_with_s9_disabled(void)
{
    const RouteStep steps[] = {
        ROUTE_HEXAGON_R(21.5f, 83, 83, 120, 0, 14.43f),
        ROUTE_INS_EXIT(18.0f, 83),
        ROUTE_STOP(60.0f, 80, 50.0f),
    };
    const GrayObservation s8 = gray_classify(0x0100U, true, 0.0f);
    const GrayObservation s10 = gray_classify(0x0400U, true, 0.0f);
    const GrayObservation blank = gray_classify(0U, true, 0.0f);
    const GrayObservation other = gray_classify(0x0080U, true, 0.0f);
    RoutePlanner p;
    route_init(&p, steps, 3U, NULL, NULL);
    assert(p.valid);
    route_start(&p, 0.0f, 0U);
    p.index = 1U;

    route_update_pose(&p, s8, 17.9f, 0.0f, 2U, 17.9f, 0.0f);
    assert(p.exit_count == 0);
    route_update_pose(&p, s8, 18.1f, 0.13f, 4U, 18.1f, 0.0f);
    assert(p.exit_count == 0);
    route_update_pose(&p, s8, 18.3f, 0.0f, 6U, 18.3f, 0.0f);
    route_update_pose(&p, s10, 18.5f, 0.0f, 8U, 18.5f, 0.0f);
    assert(p.exit_count == 1);
    route_update_pose(&p, other, 18.7f, 0.0f, 10U, 18.7f, 0.0f);
    assert(p.exit_count == 0);

    RoutePlanner lost = p;
    route_update_pose(&lost, blank, 30.0f, 0.0f, 12U, 30.0f, 0.0f);
    assert(lost.state == ROUTE_FAILED && lost.failure == ROUTE_FAILURE_EXIT_LOST);
    for (unsigned i = 0; i < LINE_CONFIRM_SAMPLES; ++i) {
        float d = 19.0f + 0.2f * i;
        assert(p.state == ROUTE_FOLLOW && p.index == 1U);
        route_update_pose(&p, s10, d, 0.0f, 12U + 2U * i, d, 0.0f);
    }
    assert(p.state == ROUTE_CLEARING && p.line_exit_confirmed);
}
#endif

int main(void)
{
    test_sensor_16ch();
    test_closed_loop_16ch();
    test_box_launch_16ch();
#if GRAY_IGNORE_S9
    test_s9_gap_speed();
#endif
#if PRESET_ROUTE_ENABLED && !GRAY_IGNORE_S9
    test_grid_junction_resilience_16ch();
#elif PRESET_ROUTE_ENABLED && GRAY_IGNORE_S9
    test_triangle_exit_with_s9_disabled();
#endif
    return 0;
}

#endif /* TEST_GRAY_DRIVER_ONLY */
