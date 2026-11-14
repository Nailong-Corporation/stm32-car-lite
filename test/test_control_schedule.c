/* issue #8：控制周期固定节拍调度与 DWT 真实 dt 回归。
 *
 * 验证：
 * 1) ControlSchedule 按 CONTROL_PERIOD_MS 固定递增并在落后超过一个周期时显式补跳，
 *    不会因 5/6 ms 唤醒抖动累积相位漂移；
 * 2) dt 由 DWT 周期计数器差值计算，32 位回绕安全，且保留 CONTROL_MAX_INTERVAL_MS
 *    的超时停车保护；
 * 3) 用 4.6/5.4/6.0 ms 交替抖动的时间戳驱动真实控制器与里程计，速度估计与真实
 *    轮程误差保持在紧阈值内，不随 1 ms tick 量化产生摆动。 */
#include "board_config.h"
#include "control_config.h"
#include "control_schedule.h"
#include "gray_sensor.h"
#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static uint8_t center_raw_mask(void)
{
    return GRAY_INVERT_ENABLED ? (uint8_t)~0x18U : 0x18U;
}

static void test_fixed_cadence_and_catchup(void)
{
    ControlSchedule sched;
    const uint32_t cycles_per_ms = BOARD_SYSCLK_HZ / 1000U;
    control_schedule_init(&sched, 100U, 100U * cycles_per_ms, true,
                          CONTROL_PERIOD_MS, CONTROL_MAX_INTERVAL_MS, BOARD_SYSCLK_HZ);

    /* 未满 5 ms 不触发。 */
    uint32_t interval = 0U;
    float dt_s = 0.0f;
    assert(!control_schedule_step(&sched, 104U, 104U * cycles_per_ms, true, &interval, &dt_s));

    /* 5.4 ms 后触发（now_ms=105）：dt_s=0.0054，last_control_ms=105。 */
    assert(control_schedule_step(&sched, 105U, 105U * cycles_per_ms + (cycles_per_ms * 4U) / 10U,
                                 true, &interval, &dt_s));
    assert(interval == 5U);
    assert(sched.last_control_ms == 105U);
    assert(fabsf(dt_s - 0.0054f) < 1e-5f);

    /* 延迟到 111 ms（111.0 ms）：interval=6，last_control_ms 仍固定推进到 110（不漂移到 111）。 */
    assert(control_schedule_step(&sched, 111U, 111U * cycles_per_ms, true, &interval, &dt_s));
    assert(interval == 6U);
    assert(sched.last_control_ms == 110U);
    assert(fabsf(dt_s - 0.0056f) < 1e-5f);

    /* 下一拍在 115 ms（仅过 4 ms）即可准时回到 5 ms 网格。 */
    assert(!control_schedule_step(&sched, 114U, 114U * cycles_per_ms, true, &interval, &dt_s));
    assert(control_schedule_step(&sched, 115U, 115U * cycles_per_ms, true, &interval, &dt_s));
    assert(interval == 5U);
    assert(sched.last_control_ms == 115U);
    assert(fabsf(dt_s - 0.0040f) < 1e-5f);

    /* 落后超过一个周期（127 ms，落后 12 ms）：显式补跳到 125 ms，保持 5 ms 相位。 */
    assert(control_schedule_step(&sched, 127U, 127U * cycles_per_ms, true, &interval, &dt_s));
    assert(interval == 12U);
    assert(sched.last_control_ms == 125U);
    assert(fabsf(dt_s - 0.0120f) < 1e-5f);
    assert(!control_schedule_step(&sched, 128U, 128U * cycles_per_ms, true, &interval, &dt_s));
    assert(control_schedule_step(&sched, 130U, 130U * cycles_per_ms, true, &interval, &dt_s));
    assert(sched.last_control_ms == 130U);
    assert(fabsf(dt_s - 0.0030f) < 1e-5f);

    /* 32 位时间戳与周期计数器回绕。 */
    uint32_t ms0 = UINT32_MAX - 2U;
    uint32_t cyc0 = UINT32_MAX - 2U * cycles_per_ms;
    control_schedule_init(&sched, ms0, cyc0, true,
                          CONTROL_PERIOD_MS, CONTROL_MAX_INTERVAL_MS, BOARD_SYSCLK_HZ);
    uint32_t ms1 = ms0 + 5U;
    uint32_t cyc1 = cyc0 + 5U * cycles_per_ms + cycles_per_ms / 2U;
    assert(control_schedule_step(&sched, ms1, cyc1, true, &interval, &dt_s));
    assert(interval == 5U);
    assert(sched.last_control_ms == ms0 + 5U);
    assert(fabsf(dt_s - 0.0055f) < 1e-5f);

    /* DWT 未就绪时安全回退到整数 ms。 */
    control_schedule_init(&sched, 0U, 0U, false,
                          CONTROL_PERIOD_MS, CONTROL_MAX_INTERVAL_MS, BOARD_SYSCLK_HZ);
    assert(control_schedule_step(&sched, 6U, 0U, false, &interval, &dt_s));
    assert(interval == 6U);
    assert(fabsf(dt_s - 0.0060f) < 1e-6f);
}

static void test_jittered_odometry_speed_accuracy(void)
{
    const RouteStep route[] = {
        {1U, 20.0f, STOP, 60.0f, 0.0f, false, 200.0f, 0.0f, 0.0f}
    };
    const OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, 1, 1, true
    };
    LineFollow follow;
    GraySensor sensor;
    line_follow_init(&follow, cal, route, 1U, NULL, NULL);
    gray_sensor_init(&sensor);

    const float v_true_cm_s = 60.0f;
    const float jitter_ms[3] = {4.6f, 5.4f, 6.0f};
    const double cycles_per_ms = (double)BOARD_SYSCLK_HZ / 1000.0;

    ControlSchedule sched;
    control_schedule_init(&sched, 0U, 0U, true,
                          CONTROL_PERIOD_MS, CONTROL_MAX_INTERVAL_MS, BOARD_SYSCLK_HZ);

    double t_ms = 0.0;
    double left_cm = 0.0;
    double right_cm = 0.0;
    const float cm_per_count_l = follow.odometry.left_cm_per_count;
    const float cm_per_count_r = follow.odometry.right_cm_per_count;
    const uint8_t raw = center_raw_mask();

    /* 多数滤波（SENSOR_FILTER_SAMPLES=3）需要前 2 帧预热，第 3 帧（step==0）才能接受 START。 */
    for (unsigned warmup = 0U; warmup < SENSOR_FILTER_SAMPLES - 1U; ++warmup) {
        (void)gray_sensor_update(&sensor, raw, false, false);
    }

    for (unsigned step = 0U; step < 200U; ++step) {
        double step_ms = (double)jitter_ms[step % 3U];
        t_ms += step_ms;
        /* 若仅跨 4.6 ms 而整数 tick 尚未满 5 ms，模拟主循环继续等到第 5 ms 后的实际采样时刻；
         * 为覆盖 4.6 / 5.4 / 6.0 ms 序列，这里确保每次调用都在整 ms 门槛之后。 */
        uint32_t now_ms = (uint32_t)ceil(t_ms);
        if ((uint32_t)(now_ms - sched.last_control_ms) < CONTROL_PERIOD_MS) {
            now_ms = sched.last_control_ms + CONTROL_PERIOD_MS;
        }
        uint32_t now_cycles = (uint32_t)(llround(t_ms * cycles_per_ms) & 0xFFFFFFFFLL);

        uint32_t interval = 0U;
        float dt_s = 0.0f;
        assert(control_schedule_step(&sched, now_ms, now_cycles, true, &interval, &dt_s));
        assert(fabsf(dt_s - (float)(step_ms / 1000.0)) < 1e-4f);

        left_cm += (double)v_true_cm_s * (step_ms / 1000.0);
        right_cm += (double)v_true_cm_s * (step_ms / 1000.0);
        EncoderCounts counts = {
            (uint16_t)((uint32_t)llround(left_cm / (double)cm_per_count_l) & 0xFFFFU),
            (uint16_t)((uint32_t)llround(right_cm / (double)cm_per_count_r) & 0xFFFFU)
        };

        GrayObservation obs = gray_sensor_update(&sensor, raw,
            line_follow_have_recent_position(&follow, now_ms), follow.reliable_position);
        line_follow_update_heading(&follow, obs, counts, now_ms, dt_s,
                                   step == LINE_CONFIRM_SAMPLES - 1U, false, 0.0f);
        if (step >= LINE_CONFIRM_SAMPLES - 1U) {
            assert(follow.state == LINE_TRACKING);
        }

        if (step >= 45U) {
            /* 若用 1 ms 量化 dt（5/6 ms），4.6 ms 与 5.4 ms 会产生 ±4.8 cm/s 摆动；
             * 使用 DWT 真实 dt 后，稳态速度估计误差应远小于 1.5 cm/s。 */
            assert(fabsf(follow.odometry.left_speed_cm_s - v_true_cm_s) < 1.5f);
            assert(fabsf(follow.odometry.right_speed_cm_s - v_true_cm_s) < 1.5f);
        }
    }

    /* 首帧仅建立计数基准，总里程对应第 1..199 帧共 199 步的真实轮程。 */
    double first_step_cm = (double)v_true_cm_s * ((double)jitter_ms[0] / 1000.0);
    double expected_distance_cm = (left_cm + right_cm) * 0.5 - first_step_cm;
    assert(fabs((double)follow.odometry.distance_cm - expected_distance_cm) < 0.25);

    /* 验证整数间隔超 CONTROL_MAX_INTERVAL_MS 时仍触发保护停车。 */
    uint32_t last_cyc = sched.last_work_cycles;
    uint32_t over_ms = sched.last_control_ms + CONTROL_MAX_INTERVAL_MS + 1U;
    /* 故意让周期计数差略小于 15 ms，验证调度器仍保留整数 ms 超时保护。 */
    uint32_t short_over_cyc = last_cyc + (uint32_t)(14.9 * cycles_per_ms);
    uint32_t interval = 0U;
    float dt_s = 0.0f;
    assert(control_schedule_step(&sched, over_ms, short_over_cyc, true, &interval, &dt_s));
    assert(dt_s > (float)CONTROL_MAX_INTERVAL_MS / 1000.0f);
    GrayObservation obs = gray_sensor_update(&sensor, raw, true, true);
    line_follow_update_heading(&follow, obs, follow.sample_counts, over_ms, dt_s, false, false, 0.0f);
    assert(follow.state == LINE_STOPPED);
    assert(follow.stop_reason == LINE_STOP_FAULT);
}

int main(void)
{
    test_fixed_cadence_and_catchup();
    test_jittered_odometry_speed_accuracy();
    puts("PASS: fixed-cadence DWT dt keeps odometry speed and distance accurate under jitter");
    return 0;
}
