# 2026-11-12 PC13 状态灯：运行期每秒复查陀螺仪，异常闪烁

## 需求

之前 PC13 蓝灯只在上电/复位时反映 MPU6050 初始化结果（成功常亮、失败熄灭），
之后不再更新。本轮改为：**每秒检查一次陀螺仪状态，异常时 PC13 蓝灯闪烁**。

## 实现

| 文件 | 改动 |
| --- | --- |
| `include/status_led.h` | 新增 `status_led_tick()`（SysTick 1 ms）、`status_led_update(now_ms, gyro_ok)`（每控制周期）；更新接口注释 |
| `src/status_led.c` | 三态 `UNKNOWN / HEALTHY / FAULT`；每秒锁存一次判定；`FAULT` 时按 250 ms 半周期闪烁；`HEALTHY` 常亮 |
| `include/board_config.h` | 新增 `STATUS_LED_BLINK_HALF_PERIOD_MS=250`、`STATUS_LED_HEALTH_PERIOD_MS=1000`（`-D` 可覆盖，含 `>=1` 编译期检查） |
| `src/stm32f1xx_it.c` | `SysTick_Handler()` 增加 `status_led_tick()`：只计数/置标志 |
| `src/main.c` | 初始化结果仍只写一次；控制循环末尾 `status_led_update(now_ms, imu.ready && heading_source==HEADING_IMU)`（仅 `MPU6050_ENABLED`） |
| `test/test_status_led.c` | 重写为健康/异常/节拍三组场景 |
| `README.md` | PC13 小节与状态图 note 同步 |

**为什么不在中断里读陀螺仪。** 运行期采样是阻塞 I²C（超时 2 ms），控制周期只有 5 ms；
把 I²C 放进 SysTick 既会吃掉控制预算（`timing_guard` 会锁存 `LINE_STOP_FAULT`），
也会与主循环里同一 I²C 外设的事务互相打断。因此中断只做 1 ms 计数与每秒一次的
“该复查了”标志，判定与 GPIO 输出都在控制循环里非阻塞完成。

**“异常”的判据。** `gyro_ok = imu.ready && heading_source == HEADING_IMU`：

- 初始化失败 → `imu.ready == false` → 异常；
- 运行中 I²C/数据故障 → 控制器按既有规则降级到编码器航向
  （`imu_fault_streak >= MPU6050_HEADING_FAULT_FRAMES`，数据非法立即降级）→ 异常；
- 1 kHz 采样 / 200 Hz 控制的正常 `STALE` 相位竞争只产生 `HEADING_SAMPLE_STALE`，
  不改变 `heading_source`，**不会**让灯闪。

未使用逐帧 `imu_valid`/`imu_sample_state`，也不新增阈值，避免指示灯乱闪。

## 行为表

| 时机 | 灯 |
| --- | --- |
| 上电/复位后、初始化校准期间 | 熄灭 |
| 初始化成功 | 常亮 |
| 初始化失败 | 立即闪烁（不再长灭） |
| 运行期，控制器仍在用 IMU 航向 | 常亮（每次 1 s 复查刷新） |
| 运行期，已降级到编码器航向 | 闪烁：250 ms 亮 / 250 ms 灭 |
| `MPU6050_ENABLED=0` | 保持熄灭（不调用更新） |

## 验证

- `sh test/run_status_led_tests.sh`（两极性 × ASan/UBSan）**PASS**，日志 `status-led-tests.log`：
  复位态不亮、`HAL_GPIO_Init` 前已预置灭灯电平且 `GPIO_SPEED_FREQ_LOW`、初始化期间熄灭、
  成功常亮、**999 个 tick 内的坏帧不闪**（每秒才锁存）、第 1000 tick 后按 250 ms 相位
  确认真闪烁、恢复健康回常亮、初始化失败即闪烁。
- `sh test/run_host_tests.sh` 中该套件 PASS（`host-tests.log` 第 2–3 行），聚合随后仍停在
  **既有** `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（两极性，
  `RESULT: PASS=14 FAIL=2`），与本轮无关，不宣称完整主机套件全绿。
- `pio run`（clean 后重编）**SUCCESS**：Flash **56284 B** / RAM **11260 B**
  （上轮 56100 B / 11224 B，+184 B / +36 B）；只有 Cube HAL 既有的 unused-parameter 警告，
  日志 `pio-run.log`。`git diff --check` 通过。

## 边界

- **未烧录、未实车复测**，核心板 PC13 的实际极性与闪烁观感未确认；若灯语义相反，
  把 `STATUS_LED_ACTIVE_LOW` 设为 0 后重编译，不要改判定逻辑。
- 闪烁相位取自 `HAL_GetTick()`，`status_led_update()` 每 5 ms 控制周期调用一次，
  边沿误差 ≤5 ms；`__WFI()` 由 SysTick 每秒唤醒 1000 次，不影响时基。
- 该灯不报告：单帧 I2C 抖动、`STALE`、俯仰锁存（`LINE_STOP_TILT`）、按键/路径故障。
  若现场需要“降级前预警”（例如连续 I2C 失败帧数），另立判据，不要往中断里加 I2C。
- `ControlDiagnostics` 布局未改，历史 DAP 现场仍用读取时 ELF。
