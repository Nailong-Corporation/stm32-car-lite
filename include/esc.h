#ifndef ESC_H
#define ESC_H

#include <stdbool.h>
#include <stdint.h>

/* 无刷负压风扇斜坡与预增压状态机（纯软件逻辑，支持主机单测）。 */
typedef struct {
    float throttle;        /* 当前输出油门 [0.0, 1.0] */
    float precharge_s;     /* START 后已累计预增压时间（秒） */
    bool active;           /* 是否处于激活运行态 */
    bool precharge_done;   /* 负压是否已完成启动预建立 */
} EscRamp;

void esc_ramp_init(EscRamp *ramp);
void esc_ramp_stop(EscRamp *ramp);

/* 按目标油门与斜率限幅推进负压状态；返回当前应下发的油门 [0.0, ESC_MAX_THROTTLE]。
 * active=false 时立即归零（安全停转，不做慢降）；active=true 时先以 precharge_throttle
 * 预建立负压至 precharge_time_s，之后跟随 target_throttle，全程硬限不超过 ESC_MAX_THROTTLE。 */
float esc_ramp_update(EscRamp *ramp, bool active, float target_throttle,
                      float precharge_throttle, float precharge_time_s,
                      float slew_per_s, float dt);

/* 将油门 [0.0, 1.0] 映射为电调 PWM 脉宽（us）：
 * idle_us 为零油门/解锁脉宽（BLHeli_S 单向默认 1000 us；双向模式 1500 us），
 * max_us 为满油门脉宽（2000 us）。非法/非正油门恒返回 idle_us。 */
uint16_t esc_throttle_to_pulse_us(float throttle, uint16_t idle_us, uint16_t max_us);

#ifndef HOST_UNIT_TEST
/* 上电早期释放 PA15 (JTDI，保留 SWD PA13/PA14) 并预装低电平，防止电调误触发。 */
void esc_safe_gpio_init(void);
/* 初始化 TIM2_CH1 (PA15, TIM2_PARTIAL_1) 1 us 分辨率 PWM（默认 400 Hz）并立即发送 ESC_IDLE_US 解锁脉宽。 */
bool esc_init(void);
/* 下发油门 [0.0, ESC_MAX_THROTTLE] -> [ESC_IDLE_US, ESC_MAX_US]；超限截断至 ESC_MAX_THROTTLE，非法值或未就绪立即停转。 */
void esc_set_throttle(float throttle);
/* 紧急/正常停转：立即写入 ESC_IDLE_US（BLHeli_S 单向默认 1000 us / 双向 1500 us）。 */
void esc_stop(void);
#endif

#endif
