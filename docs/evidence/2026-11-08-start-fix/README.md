# 黑线上“无法启动”：控制周期计时误锁故障（2026-11-08）

用户报告：小车放在黑线上无法启动，按启动键完全没反应（电机不响不动），ST-Link 已连接，
要求检查并修复。本文件记录现场证据、根因、修复与验证边界。

## 1. 现场可达性（本次没有新的硬件读数）

- `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c init` 两次（用户“重连”前后各一次）
  都在 `init` 阶段 `stlink_usb_usb_open(): open failed`（`-4`），stlink 的 9 组 VID/PID
  （0x0483/0x3744…0x3754）全部未匹配。
- `ioreg -p IOUSB` / `system_profiler SPUSBDataType` 中没有 0x0483 设备，USB 树与重连前逐项相同，
  无 `/dev/cu.usbmodem*`，无进程占用 → ST-Link 的 USB 端没有枚举在**这台 Mac**上。
- 因此本次**没有** halt、没有读写内存/寄存器、没有 reset、没有发送 START、没有烧录，车保持原状。
  原始日志：`raw/openocd.log`；地址表与读取脚本：`decoded.txt`。

## 2. 关键证据：00:02 的只读快照（上一次会话保存，本次离线解码）

上一次会话（2026-11-08 00:02）在同样现象下保存了 `ram.bin` + 转成 ELF core 的 `ram.core`，
以及读取时刻的 `read-time.elf`（`docs/evidence/2026-11-07-start-on-black/`）。本次用该 ELF 符号化解码：

| 字段 | 值 | 含义 |
| --- | --- | --- |
| `g_diagnostics.state` | `LINE_STOPPED` | 停在停车态 |
| `g_diagnostics.stop_reason` | `LINE_STOP_FAULT` | 锁存的故障停车（需复位解除） |
| `g_diagnostics.start_result` | `LINE_START_REJECTED_FAULT` | 每次 START 都被“故障锁定”拒绝 |
| `g_diagnostics.button_press_count` / `start_request_count` | 3 / 3 | 用户按了 3 次，3 次请求都进了控制周期 |
| `g_diagnostics.start_raw_mask` / `start_line_mask` | 0x18 / 0x18 | 最近一次请求帧是 S3+S4 单区窄线 → **灰度门禁本来是通过的** |
| `follow.stop_snapshot.valid` / `state_before_stop` | true / `LINE_TRACKING` | 故障发生在“已接受 START、正在巡线”的那一周期 |
| `follow.stop_snapshot.sample_ms` | 2864 | 故障时刻约上电后 2.864 s（IMU 初始化刚结束、第一次按键） |
| `follow.route.segment_ms` | 2864 | 与 sample_ms 相同 → **故障就发生在接受 START 的同一控制周期** |
| `follow.stop_snapshot.left_target_cm_s` / `right_target_cm_s` | 0 / 0.002 | 目标已由 `targets/outer_targets` 算出，说明故障发生在控制计算之后 |
| `follow.stop_snapshot.speed_fault` | `SPEED_FAULT_NONE` | 不是速度/堵转/反向保护 |
| `follow.stop_snapshot.observation` | `GRAY_VALID`、0x08、position -1 | 当时线上有稳定单区窄线 |
| `follow.command` | `{0,0,false}` | 故障后电机从未使能 → 用户看到“完全没反应” |

结论链：**灰度启动门禁通过 → START 被接受 → 同一周期末尾锁存 `LINE_STOP_FAULT` →
`locked()` 使之后每次 START 直接返回 `REJECTED_FAULT` → 电机永不使能**。
这与“黑线没被看到/超宽/两区被拒”的假设不同，也是 `start_line_mask=0x18` 却仍不能启动的原因。

## 3. 根因

旧实现在每个控制周期末尾用毫秒 tick 判断“控制计算耗时是否达到 5 ms”：

```c
uint32_t duration = (uint32_t)(HAL_GetTick() - now_ms);
if (duration >= CONTROL_PERIOD_MS) line_follow_stop(&follow, LINE_STOP_FAULT);
```

问题有三层：

1. **分辨率只有 1 ms**：真实 4.x ms 的周期只要跨过 tick 边界就会读成 5 ms，直接锁存故障；
2. **没有任何容错**：单个周期的抖动（例如运行期 I²C 事务 2 ms 超时一次）就被判成永久故障；
3. **故障不可解除**：`LINE_STOP_FAULT` 属于 `locked()`，START 一律 `REJECTED_FAULT`，
   用户侧表现就是“按下启动键完全没反应”，且没有任何提示。

“接受 START 的周期”恰好是最重的周期（`route_start` 重算 27 行绝对转角 waypoint、
首次位姿更新、清空 128 帧导航 trace 等），再加上当时 IMU 初始化刚结束、总线仍有恢复动作，
这个周期最容易跨过 5 ms。快照里 `route.segment_ms == stop_snapshot.sample_ms` 正说明它发生在这一周期。

## 4. 修复（本工作树）

新增 `include/timing_guard.h` / `src/timing_guard.c`，`src/main.c` 改为周期计数测量：

- **精确测量**：`DWT->CYCCNT`（64 MHz，1/64 µs）测本周期控制耗时，写入
  `g_diagnostics.task_duration_us`；DWT 不可用时回退到旧 tick 口径（保留兼容）。
- **容错判据**：单周期 ≥5 ms 只记录并允许下一周期补回节拍；**连续 2 个周期超预算**或
  **单次 ≥10 ms** 才锁存 `LINE_STOP_FAULT`；触发值写入 `task_timing_fault_us`，
  历史峰值写入 `task_overrun_peak_us`（`line_stop_snapshot` 之外仍可在 STOPPED 读取）。
- **只在受控行驶时锁存**：`TRACKING/GAP_HOLD/JUNCTION` 才 arm；IDLE/STOPPED 的偶发慢周期只留峰值，
  避免一次 I²C 抖动在待机时就把车锁成“按启动键没反应”。
- **START 请求快照**（补诊断缺口）：`g_diagnostics.start_observation` + `start_valid_count`
  与既有 `start_raw_mask/start_line_mask` 一起，让被拒 START 事后可判型（此前拒绝不产生 stop_snapshot）。
- **判据一致性（真 bug）**：`valid_count` 自 `bee1744` 起包含平行双线
  （`gray_is_parallel_pair`），但 `start_allowed()` 只接受 `route_is_narrow_line`，
  会出现“`valid_count>=3` 却 `REJECTED_LINE`”的自相矛盾。新增 `LineFollow.single_line_count`
  专供 START 门禁，两处调用改用 `start_stable`；**不放宽**任何既有门禁
  （0x00 / 0x7f / 0xff / 两区仍全部拒绝）。
- README 的调度段落同步为新判据。

未改：路径表、速度参数、灰度极性、编码器符号、反向保护、丢线停车、路口/位姿逻辑、
`docs/evidence/2026-11-07-*` 的历史证据。

## 5. 验证

- `pio run`（clean）：SUCCESS，Flash 52444 B / RAM 10884 B，无新增编译告警。
- 新增 `test/test_timing_guard.c`（ASan/UBSan，9 组场景）：单次 5 ms 超预算不锁存、
  连续 2 次锁存、单次 10 ms/40 ms 立即锁存、待机慢周期不锁存、复位后可重新计数 → PASS。
- `test/test_configured_start.c`：修正 2026-11-09 极性反转后过期的断言（左轮前进原始计数是 -1/65535），
  并新增“0x23 平行双线 `valid_count==3` 但 `single_line_count==0` → `REJECTED_LINE`”断言 → PASS。
- 逐脚本回归：`run_hexagon_entry / run_parallel_lines / run_pass_heading / run_short_link /
  run_turn_angle_exit / run_timing_guard` PASS；`run_distance_node_contract / run_maneuver_loss /
  run_total_distance / run_smooth_center_branch / run_pose_node_authorization` FAIL —
  这些与**改动前的基线**（把本次改动文件回退到 HEAD、保留工作树里未提交的 route.c/route_table.c WIP）
  逐项相同，属既有红测，不是本次回归。
- 已知既有红测的成因：工作树里未提交的 `src/route.c`（`pose_node_ready` 几何授权）与
  `src/route_table.c`（用户手工调试值，与 `test/new_track_routes.json` 生成源不一致）没有同步测试；
  本次未改这两处，也未擅自同步。

## 6. 未验证与下一步

- **未烧录、未实车验证**：ST-Link 未在本机枚举，无法上板。修复后的固件需要用户在 ST-Link 可用的机器上
  `pio run -t upload` 后实测。
- 上板后若仍不能启动，读 `g_diagnostics` 的 `state / start_result / stop_reason /
  task_duration_us / task_overrun_peak_us / task_timing_fault_us / start_observation`：
  - `task_timing_fault_us>0` → 计时保护仍触发，需看真实耗时（可能是 I²C 2 ms 超时叠加）；
  - `start_result=REJECTED_LINE` + `start_observation` → 灰度门禁拒绝，按 mask/宽度/极性排查；
  - `start_result=NONE` 且按键计数不涨 → 按键/时序问题。
- 若最终证明某些启动周期的实际耗时确实接近 5 ms，可进一步把运行期 IMU 的两次 I²C 事务
  （INT_STATUS + 14 字节 burst）合并为一次 15 字节 burst，把最坏阻塞从 4 ms 降到 2 ms（本轮未改）。
