# PC13 蓝灯：上电/复位后报告陀螺仪初始化成功（2026-11-11）

## 需求

“上电或复位后，等待陀螺仪初始化，若初始化成功，PC13 蓝灯常亮。”

## 实现

- 新模块 `include/status_led.h` + `src/status_led.c`：
  - `status_led_init()`：先预置**灭灯电平**，再把 PC13 切成推挽输出（`GPIO_SPEED_FREQ_LOW`），
    因此从上电到第一次点亮之间不会闪灯；`Error_Handler` 路径也不会误亮。
  - `status_led_set_imu_init_result(bool)`：只接收“上电初始化结果”，成功后常亮、失败保持熄灭。
- 引脚/极性集中在 `include/board_config.h`：`STATUS_LED_PORT=GPIOC`、`STATUS_LED_PIN=GPIO_PIN_13`、
  `STATUS_LED_ACTIVE_LOW`（默认 1，可用 `-D` 或直接改宏切换到高电平点亮）。
- `src/main.c`：`sensor_gpio_init()` 之后立即 `status_led_init()`（灭灯），
  随后执行既有的 `mpu6050_init(&imu)` 有界初始化（含通信重试与最多 5 窗静止校准，名义 0.76–1.4 s），
  用其返回值（并确认 `imu.ready`）调用 `status_led_set_imu_init_result()`。此后不再改动该引脚。

## 语义边界

- 该灯只表示 **上电/复位时** 的 IMU 初始化结果。运行中 I²C/数据失效会按既有逻辑降级到编码器航向，
  **不会**把灯熄掉；当前帧是否可用仍看 `g_diagnostics.imu_ready`。
- `MPU6050_ENABLED=0` 时不执行陀螺仪初始化，灯保持熄灭（不会因为“用编码器”而亮）。
- 与 `LOST_LINE_STOP_ENABLED`、编码器标定、路径表、控制律、速度/转向参数均无关；没有新增 RAM 字段，
  `ControlDiagnostics` 布局不变（历史快照仍可用读取时的 ELF 解释）。
- PC13 在 STM32F103 上灌/拉能力约 3 mA、GPIO 速度上限 2 MHz，只适合直驱指示灯；
  默认的低电平点亮是灌电流方向，符合该引脚的电气限制。

## 验证

- 新增 `test/test_status_led.c` + `test/run_status_led_tests.sh`（两种极性 × ASan/UBSan）：
  1. 复位态引脚输出为灭灯电平（低有效时 CRH 复位值高，不亮）；
  2. `status_led_init()` 只在该引脚进入输出模式前已写好灭灯电平，且速度字段为 LOW；
  3. 初始化期间保持熄灭；`status_led_set_imu_init_result(true)` 后常亮，重复调用保持常亮；
  4. 新的一次上电周期里 `false` 分支保持熄灭。
  已加入 `test/run_host_tests.sh`（在 `run_timing_guard_tests.sh` 之后）。
- `PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run` SUCCESS：Flash 53104 B / RAM 11180 B
  （RAM 与上一轮相同，Flash +36 B）。
- 完整 `sh test/run_host_tests.sh` 跑到新增套件 PASS 后，仍停在**既有** `test_hexagon.c:63`
  （`p->state==ROUTE_EXECUTING` 旧夹具），与本轮改动无关，不能宣称完整主机套件全绿。
- 测试日志：`docs/evidence/2026-11-11-status-led/regression.log`。

## 未做

- 未烧录、未实车确认核心板 PC13 LED 的实际极性。若烧录后“灯常灭/常亮”与初始化结果相反，
  把 `board_config.h` 的 `STATUS_LED_ACTIVE_LOW` 改为 0 后重新 `pio run` 即可；不要改初始化流程。
- 若要区分“运行中降级”，需另加闪烁/第二状态，本轮按要求只做常亮。
