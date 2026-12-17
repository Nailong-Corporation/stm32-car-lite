#include "main.h"
#include "board_config.h"
#include "control_config.h"
#include "control_schedule.h"
#include "encoder.h"
#include "esc.h"
#include "gray_driver.h"
#include "motor.h"
#include "motion_config.h"
#include "mpu6050.h"
#include "start_delay.h"
#include "status_led.h"
#include "timing_guard.h"
#include <math.h>

volatile uint32_t g_control_request;
volatile ControlDiagnostics g_diagnostics;
static IWDG_HandleTypeDef watchdog;
static TimingGuard timing_guard;
static bool cycle_counter_ready;
static GraySensor sensor;
static LineFollow follow;
static EscRamp esc_ramp;
#if MPU6050_ENABLED
static Mpu6050 imu;
/* 驱动采样结果 → 控制器航向采样状态（显式映射，避免两个枚举值偶然耦合）。 */
static HeadingSample heading_sample_from_imu(Mpu6050Sample sample)
{
    switch (sample) {
    case MPU6050_SAMPLE_OK: return HEADING_SAMPLE_OK;
    case MPU6050_SAMPLE_STALE: return HEADING_SAMPLE_STALE;
    case MPU6050_SAMPLE_FAULT_I2C: return HEADING_SAMPLE_FAULT_I2C;
    default: return HEADING_SAMPLE_FAULT_DATA;
    }
}
#endif

void route_stop_callback(size_t step_index, void *context)
{
    (void)context;
    /* Invoked once AFTER motor stop. Keep callbacks nonblocking and bounded. */
    ++g_diagnostics.route_stop_events;
    g_diagnostics.route_stopped_step = (uint32_t)step_index;
}

static bool clock_init(void)
{
    uint32_t spin = 0U;
    SET_BIT(RCC->CR, RCC_CR_HSION);
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
        if (++spin > 50000U) return false;
    }
    if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) {
        MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_HSI);
        spin = 0U;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
            if (++spin > 50000U) return false;
        }
    }
    CLEAR_BIT(RCC->CR, RCC_CR_PLLON);
    spin = 0U;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {
        if (++spin > 50000U) return false;
    }
    /* 注意：CMSIS 中 FLASH_ACR_LATENCY_2 是位掩码 bit2 (0x04 = 4 WS)，
     * 64 MHz 正确 2 个等待周期应使用 HAL 常量 FLASH_LATENCY_2 (0x02)。 */
    MODIFY_REG(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_PRFTBE | FLASH_LATENCY_2);
    MODIFY_REG(RCC->CFGR,
               RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 | RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL,
               RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_PLLMULL16);
    SET_BIT(RCC->CR, RCC_CR_PLLON);
    spin = 0U;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
        if (++spin > 50000U) return false;
    }
    MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_PLL);
    spin = 0U;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        if (++spin > 50000U) return false;
    }
    SystemCoreClock = BOARD_SYSCLK_HZ;
    return HAL_InitTick(TICK_INT_PRIORITY) == HAL_OK;
}

static void button_gpio_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pins = {0};
    pins.Mode = GPIO_MODE_INPUT;
    pins.Pin = START_STOP_PIN;
    pins.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(START_STOP_PORT, &pins);
}

static bool button_press(uint32_t now_ms)
{
    static bool button_initialized, button_candidate, button_stable;
    static uint32_t button_changed_ms;
    bool pressed = HAL_GPIO_ReadPin(START_STOP_PORT, START_STOP_PIN) == GPIO_PIN_RESET;
    if (!button_initialized) {
        button_initialized = true;
        button_candidate = button_stable = pressed;
        button_changed_ms = now_ms;
        return false; /* Held-at-boot button never starts the car. */
    }
    if (pressed != button_candidate) {
        button_candidate = pressed;
        button_changed_ms = now_ms;
    }
    if (button_candidate != button_stable && (uint32_t)(now_ms - button_changed_ms) >= BUTTON_DEBOUNCE_MS) {
        button_stable = button_candidate;
        return button_stable;
    }
    return false;
}

/* 控制周期耗时必须用 CPU 周期精度测量：HAL_GetTick() 只有 1 ms 分辨率，
 * 真实 4.x ms 的周期跨过 tick 边界就会被读成 5 ms 并误锁故障（2026-11-08 现场：
 * START 被接受的同一周期锁存 LINE_STOP_FAULT，之后所有 START 都是 REJECTED_FAULT）。 */
static bool cycle_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
}

static uint32_t cycle_microseconds(uint32_t start_cycles)
{
    return (uint32_t)(DWT->CYCCNT - start_cycles) / (BOARD_SYSCLK_HZ / 1000000U);
}

static bool watchdog_init(void)
{
    watchdog.Instance = IWDG;
    watchdog.Init.Prescaler = IWDG_PRESCALER_64;
    watchdog.Init.Reload = 399; /* nominal 640 ms at 40 kHz LSI, not a precise deadline */
    /* A halted debugger must not leave an enabled motor indefinitely. */
    __HAL_DBGMCU_UNFREEZE_IWDG();
    return HAL_IWDG_Init(&watchdog) == HAL_OK;
}

#if MPU6050_ENABLED
static void publish_imu_init(void)
{
    g_diagnostics.imu_enabled = true;
    g_diagnostics.imu_ready = imu.ready;
    g_diagnostics.imu_init_failure_stage = imu.init_failure_stage;
    g_diagnostics.imu_address_7bit = imu.address_7bit;
    g_diagnostics.imu_gyro_z_bias_lsb = imu.gyro_z_bias_lsb;
    g_diagnostics.imu_gyro_z_raw = imu.gyro_z_raw;
    g_diagnostics.imu_gyro_z_calibration_span_lsb = imu.gyro_z_calibration_span_lsb;
    g_diagnostics.imu_gyro_z_calibration_central_span_lsb = imu.gyro_z_calibration_central_span_lsb;
    g_diagnostics.imu_calibration_attempts = imu.calibration_attempts;
    g_diagnostics.imu_init_attempts = imu.init_attempts;
    g_diagnostics.imu_bus_recovery_count = imu.bus_recovery_count;
    g_diagnostics.imu_last_i2c_status = imu.last_i2c_status;
    g_diagnostics.imu_last_i2c_error = imu.last_i2c_error;
    g_diagnostics.imu_last_who_am_i = imu.last_who_am_i;
    g_diagnostics.imu_bus_line_mask = imu.bus_line_mask;
}
#endif

void Error_Handler(void)
{
    motor_stop();
    esc_stop();
    esc_ramp_stop(&esc_ramp);
    g_diagnostics.state = LINE_STOPPED;
    g_diagnostics.stop_reason = LINE_STOP_FAULT;
    g_diagnostics.left_command = g_diagnostics.right_command = 0.0f;
    g_diagnostics.esc_throttle = 0.0f;
    g_diagnostics.esc_precharging = false;
    g_diagnostics.start_delay_active = false;
    g_diagnostics.start_delay_remaining_ms = 0U;
    __disable_irq();
    for (;;) { /* Watchdog resets if it has already been enabled. */ }
}

int main(void)
{
    motor_safe_gpio_init();
    esc_safe_gpio_init();
    if (HAL_Init() != HAL_OK || !clock_init()) Error_Handler();
    cycle_counter_ready = cycle_counter_init();
    button_gpio_init();
    if (!gray_driver_init()) Error_Handler();
    /* PC13 状态灯：初始化前熄灭（陀螺仪初始化期间电机与负压风扇均保持完全停转） */
    status_led_init();
#if MPU6050_ENABLED
    /* One bounded startup sequence, never while driving or fan running. */
    bool imu_init_ok = mpu6050_init(&imu);
    publish_imu_init();
    status_led_set_imu_init_result(imu_init_ok && imu.ready);
#endif
#if ENCODER_CONTROL_ENABLED
    if (!encoder_init()) Error_Handler();
#endif
    if (!motor_init()) Error_Handler();
    if (!esc_init()) Error_Handler();
    esc_ramp_init(&esc_ramp);
    gray_sensor_init(&sensor);
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED != 0
    };
    line_follow_init(&follow, calibration,
#if PRESET_ROUTE_ENABLED
                     route, route_count, route_stop_callback, NULL);
#else
                     NULL, 0, NULL, NULL);
#endif
    g_diagnostics.encoder_control_enabled = ENCODER_CONTROL_ENABLED != 0;
    g_diagnostics.preset_route_enabled = PRESET_ROUTE_ENABLED != 0;
    g_diagnostics.odometry_ready = follow.odometry.ready;
    g_diagnostics.imu_enabled = MPU6050_ENABLED != 0;
    g_diagnostics.pitch_stop_enabled = MPU6050_ENABLED && MPU6050_PITCH_STOP_ENABLED;
#if MPU6050_ENABLED
    publish_imu_init();
#endif
    /* 预算 = 控制周期；单次至少 3 ms（容忍单周期 I2C 2 ms 重试）或连续 2 个周期超预算锁存故障。 */
    uint32_t hard_limit_us = CONTROL_PERIOD_MS * 2000U;
    if (hard_limit_us < 3000U) hard_limit_us = 3000U;
    timing_guard_init(&timing_guard, CONTROL_PERIOD_MS * 1000U, hard_limit_us);
    g_diagnostics.task_duration_us = 0U;
    g_diagnostics.task_overrun_peak_us = 0U;
    g_diagnostics.task_timing_fault_us = 0U;
    if (!watchdog_init()) Error_Handler();
    uint32_t init_ms = HAL_GetTick();
    ControlSchedule schedule;
    control_schedule_init(&schedule, init_ms, cycle_counter_ready ? DWT->CYCCNT : 0U,
                          cycle_counter_ready, CONTROL_PERIOD_MS,
                          CONTROL_MAX_INTERVAL_MS, BOARD_SYSCLK_HZ);
    bool start_pending = false;
    bool esc_precharge_armed = false;
    StartDelay start_delay;
    start_delay_init(&start_delay);
    StartRequestFilter start_filter;
    start_request_filter_init(&start_filter);
    g_diagnostics.gray_bus_mode = (uint8_t)GRAY_BUS_MODE;
    g_diagnostics.gray_channel_count = (uint8_t)GRAY_CHANNEL_COUNT;
    g_diagnostics.gray_adc_threshold = gray_driver_adc_threshold();
    g_diagnostics.esc_enabled = ESC_ENABLED != 0;
    g_diagnostics.blackbox_log_enabled = BLACKBOX_LOG_ENABLED != 0;
    (void)button_press(init_ms);
    for (;;) {
        uint32_t now_ms = HAL_GetTick();
        bool pressed = button_press(now_ms);
        if (pressed) ++g_diagnostics.button_press_count;
        uint32_t request = g_control_request;
        g_control_request = CONTROL_REQUEST_NONE;
        bool idle_or_stopped = follow.state == LINE_IDLE || follow.state == LINE_STOPPED;
        bool can_accept_start = idle_or_stopped && !start_delay.armed &&
                                !esc_precharge_armed && !start_pending;
        bool from_button = false;
        if (pressed && request != CONTROL_REQUEST_STOP) {
            request = can_accept_start ? CONTROL_REQUEST_START : CONTROL_REQUEST_STOP;
            from_button = true;
        }
        if (request == CONTROL_REQUEST_STOP) {
            line_follow_stop(&follow, LINE_STOP_REQUEST);
            motor_stop();
            esc_stop();
            esc_ramp_stop(&esc_ramp);
            start_delay_cancel(&start_delay);
            start_pending = false;
            esc_precharge_armed = false;
        } else if (start_request_filter_accept(&start_filter, request, can_accept_start)) {
            /* 无线发车（g_control_request）立即启动，仅物理按键保留 5 s 延时。 */
            uint32_t delay_ms = from_button ? START_DELAY_MS : 0U;
            if (start_delay_arm(&start_delay, now_ms, delay_ms)) {
#if ESC_ENABLED
                if (ESC_PRECHARGE_TIME_S > 0.0f) esc_precharge_armed = true;
                else start_pending = true;
#else
                start_pending = true;
#endif
            }
        }

        /* 本轮控制工作开始时刻（CPU 周期，精确到 1/64 us），同时用于 dt 与耗时测量。 */
        uint32_t work_start_cycles = cycle_counter_ready ? DWT->CYCCNT : 0U;
        uint32_t interval = 0U;
        float dt_s = 0.0f;
        if (control_schedule_step(&schedule, now_ms, work_start_cycles,
                                  cycle_counter_ready, &interval, &dt_s)) {
            if (start_delay_update(&start_delay, now_ms)) {
#if ESC_ENABLED
                if (ESC_PRECHARGE_TIME_S > 0.0f) esc_precharge_armed = true;
                else start_pending = true;
#else
                start_pending = true;
#endif
            }
            if (esc_precharge_armed) {
                float pre_t = esc_ramp_update(&esc_ramp, true, ESC_CRUISE_THROTTLE,
                    ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_PRECHARGE_SLEW_PER_S, dt_s);
                esc_set_throttle(pre_t);
                if (esc_ramp.precharge_done) {
                    esc_precharge_armed = false;
                    start_pending = true;
                }
            }
            bool start_this_cycle = start_pending;
#if MPU6050_ENABLED
            if (imu.ready && follow.heading_source == HEADING_IMU) {
                mpu6050_start_sample_async(&imu);
            }
#endif
            uint32_t t_gray_start = cycle_counter_ready ? DWT->CYCCNT : 0U;
            EncoderCounts counts = {0};
#if ENCODER_CONTROL_ENABLED
            if (!encoder_read(&counts)) Error_Handler();
#endif
            uint16_t raw_mask = (uint16_t)GRAY_MASK_ALL;
            static bool prev_gray_ok = true;
            bool gray_ok = gray_driver_read(now_ms, &raw_mask);
            g_diagnostics.gray_bus_healthy = gray_ok;
            {
                const uint16_t *adc_vals = gray_driver_adc_values();
                if (adc_vals) {
                    for (uint8_t i = 0U; i < 16U; ++i) {
                        g_diagnostics.gray_adc_raw[i] = adc_vals[i];
                    }
                }
            }
            line_follow_set_gray_health(&follow, gray_ok);
            GrayObservation observation = {0};
            if (gray_ok) {
                if (!prev_gray_ok) gray_sensor_init(&sensor);
                observation = gray_sensor_update(&sensor, raw_mask,
                    line_follow_have_recent_position(&follow, now_ms), follow.reliable_position);
            } else {
                gray_sensor_init(&sensor);
                observation.kind = GRAY_NONE;
                observation.raw_mask = raw_mask;
            }
            prev_gray_ok = gray_ok;
            uint32_t t_imu_start = cycle_counter_ready ? DWT->CYCCNT : 0U;
            bool imu_valid = false;
            float imu_heading_rad = 0.0f;
            HeadingSample heading_sample = HEADING_SAMPLE_FAULT_DATA;
#if MPU6050_ENABLED
            /* 无新样本时驱动返回上一帧航向；提前取好，避免把 0 当作有效航向。 */
            imu_heading_rad = imu.heading_rad;
            if (imu.ready && follow.heading_source == HEADING_IMU) {
                Mpu6050Sample imu_sample =
                    mpu6050_finish_sample_async(&imu, dt_s, &imu_heading_rad);
                heading_sample = heading_sample_from_imu(imu_sample);
                imu_valid = imu_sample == MPU6050_SAMPLE_OK;
                g_diagnostics.imu_sample_state = (uint8_t)imu_sample;
                g_diagnostics.imu_fault_streak = imu.update_fail_streak;
                g_diagnostics.imu_ok_count = imu.update_ok_count;
                g_diagnostics.imu_stale_count = imu.update_stale_count;
                g_diagnostics.imu_fault_count = imu.update_fault_count;
                g_diagnostics.imu_retry_count = imu.update_retry_count;
            }
            g_diagnostics.imu_ready = imu_valid;
            g_diagnostics.imu_gyro_z_raw = imu.gyro_z_raw;
            g_diagnostics.imu_gyro_raw[0] = imu.gyro_raw[0];
            g_diagnostics.imu_gyro_raw[1] = imu.gyro_raw[1];
            g_diagnostics.imu_gyro_raw[2] = imu.gyro_raw[2];
#if MPU6050_PITCH_STOP_ENABLED
            g_diagnostics.pitch_deg = imu.pitch_guard.pitch_deg;
            g_diagnostics.pitch_over_threshold_ms = imu.pitch_guard.above_threshold_s * 1000.0f;
            g_diagnostics.pitch_stop_latched = imu.pitch_guard.tripped;
#endif
#endif
#if MPU6050_ENABLED && MPU6050_PITCH_STOP_ENABLED
            if (start_pending && imu_valid && follow.state == LINE_STOPPED &&
                follow.stop_reason == LINE_STOP_TILT && tilt_guard_acknowledge(&imu.pitch_guard)) {
                line_follow_acknowledge_tilt(&follow);
                g_diagnostics.pitch_stop_latched = imu.pitch_guard.tripped;
            }
#endif
            if (start_pending) {
                ++g_diagnostics.start_request_count;
                g_diagnostics.start_raw_mask = observation.raw_mask;
                g_diagnostics.start_line_mask = observation.line_mask;
            }
            uint32_t t_follow_start = cycle_counter_ready ? DWT->CYCCNT : 0U;
            line_follow_set_braking_accel(&follow,
#if MPU6050_ENABLED && MPU6050_PITCH_STOP_ENABLED && BRAKING_IMU_ACCEL_SIGN_CONFIRMED
                imu_valid && imu.accel_valid && follow.heading_source==HEADING_IMU,
                imu.accel_x_cm_s2
#else
                false,0.0f
#endif
            );
            line_follow_set_imu_yaw_rate(&follow,
#if MPU6050_ENABLED
                imu.ready &&
                (heading_sample == HEADING_SAMPLE_OK || heading_sample == HEADING_SAMPLE_STALE) &&
                follow.heading_source == HEADING_IMU,
                imu.gyro_z_rate_rad_s
#else
                false, 0.0f
#endif
            );
            line_follow_update_heading_sample(&follow, observation, counts, now_ms,
                               dt_s, start_pending,
                               heading_sample, imu_heading_rad);
            /* 接受 START 的这一轮会做一次路线/位姿初始化，耗时高于稳态；只清空
             * 耗时统计，不做“首周期豁免”，避免掩盖真正失控的周期。 */
            if (start_this_cycle && follow.start_result == LINE_START_ACCEPTED) {
                timing_guard_reset(&timing_guard);
                g_diagnostics.phase_gray_peak_us = 0U;
                g_diagnostics.phase_imu_peak_us = 0U;
                g_diagnostics.phase_follow_peak_us = 0U;
                g_diagnostics.phase_tail_peak_us = 0U;
            }
            if (start_this_cycle) {
                /* 请求帧快照：被拒 START 不产生 stop_snapshot，此处留下判据。 */
                g_diagnostics.start_observation = follow.observation;
                g_diagnostics.start_valid_count = follow.valid_count;
            }
            g_diagnostics.heading_source = follow.heading_source;
            g_diagnostics.heading_fallback_reason = follow.heading_fallback_reason;
            g_diagnostics.heading_fallback_ms = follow.heading_fallback_ms;
            g_diagnostics.pitch_monitor_available = MPU6050_ENABLED && MPU6050_PITCH_STOP_ENABLED &&
                imu_valid && follow.heading_source == HEADING_IMU;
#if MPU6050_ENABLED && MPU6050_PITCH_STOP_ENABLED
            /* Tilt is a latched safety stop even in IDLE, start delay, or precharge. */
            if (AUTO_STOP_ENABLED && imu.pitch_guard.tripped) {
                line_follow_stop(&follow, LINE_STOP_TILT);
                start_delay_cancel(&start_delay);
                esc_precharge_armed = false;
                esc_stop();
                esc_ramp_stop(&esc_ramp);
            }
#endif
            start_pending = false; /* One-shot; failed start is never queued for later. */
            uint32_t t_tail_start = cycle_counter_ready ? DWT->CYCCNT : 0U;
            motor_apply(follow.command);
#if PRESET_ROUTE_ENABLED
            if (follow.stop_reason == LINE_STOP_ROUTE_COMPLETE) {
                motor_stop();
                esc_stop();
                esc_ramp_stop(&esc_ramp);
                route_dispatch_stop_callback(&follow.route);
            }
#endif
            bool driving = follow.state == LINE_TRACKING || follow.state == LINE_GAP_HOLD ||
                follow.state == LINE_JUNCTION;
#if ESC_ENABLED
            if (driving) {
                float target_esc = line_follow_recommended_esc_throttle(&follow);
                float out_esc = esc_ramp_update(&esc_ramp, true, target_esc,
                    ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, dt_s);
                esc_set_throttle(out_esc);
            } else if (!esc_precharge_armed) {
                esc_stop();
                esc_ramp_stop(&esc_ramp);
            }
#endif
            g_diagnostics.esc_precharging = esc_precharge_armed;
            g_diagnostics.esc_throttle = esc_ramp.throttle;
            g_diagnostics.start_delay_active = start_delay.armed;
            g_diagnostics.start_delay_remaining_ms = start_delay_remaining_ms(&start_delay, now_ms);
            g_diagnostics.start_line_seeking = follow.start_line_seeking;
            uint32_t duration_us = cycle_counter_ready
                ? cycle_microseconds(work_start_cycles)
                : (uint32_t)(HAL_GetTick() - now_ms) * 1000U;
            if (cycle_counter_ready) {
                uint32_t c_per_us = BOARD_SYSCLK_HZ / 1000000U;
                uint16_t g_us = (uint16_t)((t_imu_start - t_gray_start) / c_per_us);
                uint16_t i_us = (uint16_t)((t_follow_start - t_imu_start) / c_per_us);
                uint16_t f_us = (uint16_t)((t_tail_start - t_follow_start) / c_per_us);
                uint16_t t_us = (uint16_t)((DWT->CYCCNT - t_tail_start) / c_per_us);
                g_diagnostics.phase_gray_us = g_us;
                g_diagnostics.phase_imu_us = i_us;
                g_diagnostics.phase_follow_us = f_us;
                g_diagnostics.phase_tail_us = t_us;
                if (g_us > g_diagnostics.phase_gray_peak_us) g_diagnostics.phase_gray_peak_us = g_us;
                if (i_us > g_diagnostics.phase_imu_peak_us) g_diagnostics.phase_imu_peak_us = i_us;
                if (f_us > g_diagnostics.phase_follow_peak_us) g_diagnostics.phase_follow_peak_us = f_us;
                if (t_us > g_diagnostics.phase_tail_peak_us) g_diagnostics.phase_tail_peak_us = t_us;
            }
            if (timing_guard_update(&timing_guard, duration_us, driving) && AUTO_STOP_ENABLED) {
                line_follow_stop(&follow, LINE_STOP_FAULT);
                motor_stop();
                esc_stop();
                esc_ramp_stop(&esc_ramp);
            }
            ++g_diagnostics.control_count;
            g_diagnostics.last_sample_ms = now_ms;
            g_diagnostics.task_duration_ms = duration_us / 1000U;
            g_diagnostics.task_duration_us = duration_us;
            g_diagnostics.task_overrun_peak_us = timing_guard.peak_us;
            g_diagnostics.task_timing_fault_us = timing_guard.fault_us;
            g_diagnostics.interval_ms = interval;
            g_diagnostics.raw_mask = observation.raw_mask;
            g_diagnostics.line_mask = observation.line_mask;
            g_diagnostics.prefilter_mask = observation.prefilter_mask;
            g_diagnostics.seam_mask = observation.seam_mask;
            g_diagnostics.selected_mask = observation.selected_mask;
            g_diagnostics.observation = observation.kind;
            g_diagnostics.position = observation.position;
            g_diagnostics.state = follow.state;
            g_diagnostics.stop_reason = follow.stop_reason;
            g_diagnostics.bypassed_stop_reason = follow.bypassed_stop_reason;
            g_diagnostics.start_result = follow.start_result;
            g_diagnostics.valid_line_samples = follow.valid_count;
            g_diagnostics.left_command = follow.command.left;
            g_diagnostics.right_command = follow.command.right;
            g_diagnostics.left_encoder = counts.left;
            g_diagnostics.right_encoder = counts.right;
            g_diagnostics.distance_cm = follow.odometry.distance_cm;
            g_diagnostics.heading_rad = follow.odometry.heading_rad;
            g_diagnostics.left_speed_cm_s = follow.odometry.left_speed_cm_s;
            g_diagnostics.right_speed_cm_s = follow.odometry.right_speed_cm_s;
            g_diagnostics.left_target_cm_s = follow.left_target_cm_s;
            g_diagnostics.right_target_cm_s = follow.right_target_cm_s;
            g_diagnostics.braking_accel_cm_s2 = follow.braking_accel_cm_s2;
            g_diagnostics.braking_accel_min_cm_s2 = follow.braking_accel_min_cm_s2;
            g_diagnostics.route_state = follow.route.state;
            g_diagnostics.route_failure = follow.route.failure;
            g_diagnostics.route_progress_cm = follow.odometry.distance_cm - follow.route.origin_cm;
            g_diagnostics.route_elapsed_ms = (uint32_t)(now_ms - follow.route.segment_ms);
            g_diagnostics.route_repeat_count = follow.route.repeat_count;
            g_diagnostics.route_completed_laps = follow.route.completed_laps;
            g_diagnostics.route_turn_capturing = follow.route.turn_capturing;
            g_diagnostics.route_turn_forced = false;
            g_diagnostics.route_candidate_samples = follow.route.candidate_count;
            g_diagnostics.route_candidate_kind=follow.route.candidate_kind;
            g_diagnostics.route_last_confirmed_kind=follow.route.last_confirmed_kind;
            g_diagnostics.route_candidate_reject=follow.route.candidate_reject;
            g_diagnostics.route_candidate_sides=follow.route.candidate_sides;
            g_diagnostics.route_candidate_restarts=follow.route.candidate_restarts;
            g_diagnostics.route_smooth_edge_rejections=follow.route.smooth_edge_rejections;
            g_diagnostics.route_turn_rad = follow.odometry.heading_rad - follow.route.entry_heading;
            g_diagnostics.route_index = (uint32_t)follow.route.index;
            g_diagnostics.route_arc_disabled_reason = follow.route.arc_disabled_reason;
            g_diagnostics.gray_fault_streak = follow.gray_fault_streak;
            g_diagnostics.gray_fault_count = follow.gray_fault_count;
#if BLACKBOX_LOG_ENABLED
            g_diagnostics.stop_snapshot = follow.stop_snapshot;
            g_diagnostics.turn_exit[0] = follow.turn_exit[0];
            g_diagnostics.turn_exit[1] = follow.turn_exit[1];
#endif
            g_diagnostics.imu_yaw_rate_rad_s = follow.yaw_rate_rad_s;
            g_diagnostics.outer_omega_ref_rad_s = follow.outer_omega_ref_rad_s;
            g_diagnostics.ladrc_z1_rad_s = follow.inner_yaw.z1;
            g_diagnostics.ladrc_z2_rad_s2 = follow.inner_yaw.z2;
            g_diagnostics.route_junctions_seen = follow.route.junctions_seen;
            g_diagnostics.route_final_segment_active = follow.route.final_segment_active;
            g_diagnostics.route_final_segment_progress_cm = follow.odometry.distance_cm-follow.route.final_segment_origin_cm;
#if MPU6050_ENABLED
            /* PC13 状态灯：每秒复查一次陀螺仪健康（初始化成功且仍在使用 IMU
             * 航向），异常则闪烁。健康判定用 heading_source 而不是逐帧
             * imu_valid：1 kHz/200 Hz 的正常 STALE 相位竞争不应让灯乱闪；
             * SysTick 中断只提供 1 s 时基，不在这里之外读 I2C。 */
            status_led_update(now_ms, imu.ready && follow.heading_source == HEADING_IMU);
#endif
            if (HAL_IWDG_Refresh(&watchdog) != HAL_OK) Error_Handler();
        }
        __WFI(); /* SysTick wakes every ms; no blocking delay or serial output. */
    }
}
