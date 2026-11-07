# 2026-11-07 实车首跑：位姿抢主控导致“根本不巡线” + 首弯过转

## 授权与边界

- 用户：**ST-Link 已连接、实际运行中，转向过度，修复**；随后补充“根本不巡线，完全是按照距离在走，走不准”，并要求“先别烧，只改码+测试”。
- 本次只做只读现场：OpenOCD/ST-Link 2000 kHz，先读 GPIOB ODR=0（PB5/STBY 低，电机待机），短暂停核 dump SRAM 0x20000000 起 20 KiB、Flash 0x0800C000 起 4 KiB 后立即 resume/shutdown。**未烧录、未复位、未写控制变量、未操作电机。**
- 板上二进制按读取前本地构建（`.pio/build/genericSTM32F103C8/firmware.elf` 20:13:36，`ROUTE_SCHEME_SELECT=3`、`GRAY_INVERT_ENABLED=1`、cruise 160 / turn 28、POSE_NAV_ENABLED=1）解码；未做整片 Flash 比对，不宣称板上与本地逐字节一致。
- 原始数据：[ram.bin](ram.bin)、[ram.core](ram.core)、[flash_route.bin](flash_route.bin)、[openocd-ram.log](openocd-ram.log)、[decoded.txt](decoded.txt)、[turn_trace.csv](turn_trace.csv)、[navigation_trace.csv](navigation_trace.csv)、[decode_traces.py](decode_traces.py)。

## 现场结论（RAM 快照）

- START 已接受；10384 ms 停车：`LINE_STOPPED / LINE_STOP_ROUTE`，`route_failure=EXIT_LOST`，`route_state_before_update=RECOVERING`，索引 1、计数 2、`final_segment_progress=367.46/370 cm`。
- 航向源 `HEADING_ENCODER`，`HEADING_FALLBACK_STARTUP` @914 ms：**MPU6050 初始化失败，全程编码器估角**（`ODOMETRY_HEADING_SCALE=0.77`）。
- 首弯 `turn_exit[0]`：7154 ms 捕线 turn=0.786 rad → 7329 ms 进 CLEARING 时已 1.614 rad(92.5°) → 7364 ms 交接 1.689 rad(96.7°)，即**过转 +6.7°**；交接时残余角速度约 2.1 rad/s。
- 二弯（右上角 x=375,y=0）**从未进入 EXECUTING**：10039 ms 位姿触发时实测轮速仍 122 cm/s（入弯上限 70）→ ROUTE_BRAKING；BRAKING 目标清零（纯滑行，实测约 64 cm/s²），24 cm 内降不到 70 → 10259 ms `ENTRY_SPEED` → RECOVERING；12 cm/1200 ms 在 ~100 cm/s 下 125 ms 用完 → 10384 ms `EXIT_LOST`。
- 位姿 `pose_axle=(385.48, 4.17)`：车轴已越过角点约 10.5 cm，8 路 raw=0xFF（全黑，前探杆已在板外）→ 与“滑行 24.5+12.3=36.7 cm − 触发点距角点 26.2 cm ≈ 10.5 cm”一致。

## 根因链

1. **ROLLING-CORNER 出口被判死**：`corner_arc_update()` 的几何出弯卡 `|across|<=CORNER_ARC_EXIT_TOL_CM=3 cm`；现场真实轨迹因差速 slew 900、速度环与 5 ms 周期在出弯侧外偏约 7 cm，门槛永远不成立，只能退到 `turn>=target` 兜底（已 92.5°）→ 叠 2.1 rad/s × 2 cm 位姿离口 ≈ 6° = 6.7° 过转（“转向过度”）。
2. **FOLLOW 用位姿当主控**：位姿模式统一路径跟随（`pose_seg_heading + atan2(-cross,30)`），灰度只做 25% 修正，且 `gray_plausible()` 在灰度与位姿不一致时**直接拒绝灰度**；航向只有编码器估角（0.77 旧标定 + 新轮径 6.5 cm），位姿横偏一旦漂移，车就按“位姿/距离”走、越走越偏 → 用户看到“根本不巡线”。
3. **丢线不启动**：旧实现里位姿自认“还在线上”时从不置 `abnormal`，即使 8 路全黑也能凭位姿盲行（`POSE_BOUNDED_LOSS_MS/CM=2000 ms/30 cm`），现场约盲行 2 m 后冲过弯道。
4. **弯前减速窗口按 250 cm/s² 规划**：`BRAKING_SAFE_DECEL_CM_S2=250` 只适用于仿真/反向制动车型；现场 RAM 快照 `braking_accel_cm_s2≈-95.8`，160 cm/s 实际需要 86–133 cm 才降到 70，规划只给 59 cm → 到触发点仍 122 cm/s。

## 修复（本工作树）

| 文件 | 改动 |
|---|---|
| `src/line_follow.c` FOLLOW 位姿分支 | **灰度优先**：`usable=narrow && (stable||!abnormal) && !gray_is_component_pattern` 时走位置 PID 巡线（清 abnormal/图形锁存、重建 PID）；只有线不可用才位姿兜底，并**立即**置 `abnormal` 启动有界丢线窗口 |
| `src/line_follow.c` 丢线窗口 | `pose_bounded_loss` 追加 `component_crossing`：只有已锁存印刷图形遮挡时才允许 2000 ms/30 cm，真丢线回到 400 ms/8 cm |
| `src/line_follow.c` 位姿弯前减速 | `brake_w=v²/(2*CORNER_ENTRY_DECEL_CM_S2=100)`，并同时用段内剩余距离 `segment_length-(d-origin)` 触发，不再依赖可能漂移的位姿 |
| `src/route.c` 圆弧出弯 | `CORNER_ARC_EXIT_TOL_CM` 3→8 cm、`CORNER_ARC_EXIT_ALONG_TOL_CM` 6→8 cm（回放交出点 92.5°→77°），lead 预测重新生效 |
| `src/route.c` 兜底 | `turn>=target` 不再能让位姿滚动圆弧完成（防止绕过 lead 的过转） |
| `src/route.c` 入口门禁 | 圆弧行 `entry_speed_ready()` 改用两轮均值判 `CORNER_ARC_SPEED`（外轮目标本就是 1.54×limit，两轮各自≤limit 与会下发的指令矛盾） |
| `include/motion_config.h` | `CORNER_ARC_SPEED_CM_S` 70→60（R=13 时侧向 3.8→2.8 m/s²）；新增 `CORNER_ENTRY_DECEL_CM_S2=100` |

## 验证

- **主机回归（基线）**：`/tmp/carfix` 为 `git archive HEAD` 纯净树 + 本工作树 `src/line_follow.c`/`src/route.c`/`include/motion_config.h`，`sh test/run_host_tests.sh` **退出 0、92 行 PASS**（含两极性/三模式、HEXAGON、方案 0–7 表校验）。日志 `host-baseline2.log`（临时目录，未入库）。
- **构建**：`pio run` SUCCESS，Flash 50712 B / RAM 10832 B（工作树当前 scheme 3 + `GRAY_INVERT=1`）。
- **未执行/不宣称**：未烧录、未上车；主机模型不能证明抓地、真实滑行减速度或编码器航向精度。

## 已知未修/待实测

1. **工作树路径表未同步**：`src/route_table.c` 被本地改成 `ROUTE_SCHEME_SELECT 3`（且 scheme1/2 有 80 巡航改动），`test/sync_new_track_routes.py --check` 因此失败；`test_entry_loss.c` 直接 `#include ../src/route_table.c`，在 scheme 3 下断言失败（`-DROUTE_SCHEME_SELECT=0` 可复现通过）。这是**改动前就存在**的表选择问题，本次未改表。
2. **编码器航向标定**：IMU 持续初始化失败时，0.77 是在旧轮（4.8 cm）下标定；6.5 cm 轮 + 14 cm 轮距下建议重标（直线 1 m 已确认距离系数，转角仍要重新量）。这是“走不准”的另一半来源。
3. **160 巡航 + 纯滑行**：即使弯前窗口改按 100 cm/s²，从 160 降到 60 仍要约 103 cm；若实测更差，建议先降 scheme 内 cruise，或按 `BRAKING_REVERSE_HARDWARE_CONFIRMED` 流程验证反向制动后再提速。
4. **仿真器 parity 未重锁**：`/Users/zhendong/Documents/stm32car_simulator` 的 TS 镜像尚未按本轮改动同步，`tests/firmware_parity.mjs` 预期不通过；本轮未修改该仓库。
