# 2026-11-17 DAP 现场诊断：出弯角度不准 + 电阻横边误判居中 + 直接加速冲出赛道

## 1. 只读取证与固件一致性

- 读取方式：`sh tools/read_route_state.sh` 与 `sh tools/read_turn_state.sh`（OpenOCD + GDB `halt` → 只读 RAM 与 64 KB Flash dump → `resume` → `detach`；未烧录、未复位、未写内存、未驱动电机）。
- 读取时本地 ELF：`.pio/build/genericSTM32F103C8/firmware.elf`（SHA-256：`3b4dcf416580735803bce44425dd3d07c57cfcff6172244141dcf30279516321`，对应 `opt/speed` 分支 `14f7835`，方案 1 共 30 步，`heading_source = HEADING_IMU`）。
- Flash 一致性核验：本地 `firmware.bin`（59,352 B）与片上 `0x08000000..+59352` SHA-256 均为 `97edf863af0c318f92d74a42e518bd198adf34391e45060cf1651d933822d1e0`（`IDENTICAL`）。
- 原始证据：[`route_state.txt`](route_state.txt)、[`turn_state.txt`](turn_state.txt)。

## 2. 停车现场与逐帧根因链

1. **停车状态**（[`turn_state.txt`](turn_state.txt) / [`route_state.txt`](route_state.txt)）：
   - `state = LINE_STOPPED`、`stop_reason = LINE_STOP_ROUTE`、`route_failure = ROUTE_FAILURE_EXIT_LOST`、`route_index = 7`（底边东行 `y = 220`，`cruise_speed = 160`、`junction_count = 5`）、`junctions_seen = 2`。
   - 清零前停车快照：`distance_cm = 784.68`、`left_speed_cm_s = 152.37`、`right_speed_cm_s = 155.08`、`sample_ms = 19352`；车轴位姿 `(168.02, 209.38)`，相对 `y = 220` 底边向北冲出 `10.62 cm`（`pose_cross_cm = -10.62`、`pose_cross_bar_cm = -12.24`）。
   - 前两弯历史（`turn_exit[0..1]`）：`handoff_turn_rad = 1.6344`（`+3.6°`）与 `1.6799`（`+6.2°`，`handoff_mask = 0x03`），可见高速下出弯后角度偏角为常态。
2. **Step 6 → Step 7 关键帧回放**（`turn_trace` + `navigation_trace`）：
   - **过转与偏航**：Step 6（`x = 95` 南下至 `(95,220)` 左转 `-90°`）以 `turn_rad = -1.656 rad` 进入 `ROUTE_CLEARING`（`ms = 18612`），`ms = 18722`（`d = 724.65`）交入 Step 7 `ROUTE_FOLLOW`，实测航向 `h = +1.474 rad`（期望东行 `pose_seg_heading_rad = +1.5708 rad`，偏北 `-0.097 rad ≈ -5.55°`）。
   - **空心电阻 `R8` 上横边伪居中 + `post_turn_samples` 漏清零**：24 cm 前伸探头受 `-5.55°` 偏角影响落在 `R8` 上横边，连续上报窄线居中 `0x1c`（`position = -1.0`）与 `0x18`（`position = 0.0`）。同时旧 `enter_clear()` 未清零 `post_turn_samples`（自前面弯道以来一直 `>= 3`）且不检查实际航向误差，导致 Step 7 首帧即解除 `post_turn_slow` 并按 `400 cm/s²`（`TURN_EXIT_ACCEL_CM_S2`）快速提速。
   - **歪斜锁存 `bar_hold` 与高速冲出主线**：`ms = 18722..18892` 轮速由 `(18.8, 17.9)` 急升至 `(39.3, 40.0)` cm/s，在 `ms = 18897..18912`（`d = 729.91..730.64`）扫到 `R8` 右侧分支 `0xb8/0xf8` 触发 `ROUTE_BAR_HOLD_SIDE`，把歪斜航向 `h = +1.456 rad`（偏北 `-6.6°`）锁死 `9 cm`；在 `ms = 18957..19027`（`d = 733.24..738.82`）右边缘 `0xc0 -> 0x80` 扫过 `y = 220` 主线期间位置 PID 全程冻结、双轮加速至 `83.7 cm/s` 冲出主线，随后 `0x00` 盲行继续加速到 `166 cm/s` 并最终在 `ms = 19352` 报 `ROUTE_FAILURE_EXIT_LOST`。

## 3. 本轮固件修复

- [`include/motion_config.h`](../../../include/motion_config.h)：新增 `POST_TURN_SLOW_ACCEL_CM_S2(50.0f)`、`POST_TURN_UNALIGNED_SPEED_CM_S(60.0f)`、`POST_TURN_CENTER_LIMIT(1.5f)`、`POST_TURN_ALIGNED_HEADING_RAD(0.05f)`、`POST_TURN_ALIGNED_YAW_RATE_RAD_S(0.40f)`。
- [`src/route.c`](../../../src/route.c)：提取 `refresh_pose_segment()` 并在 `complete_clear()` 推进 `index` 后立即刷新；修复 `enter_clear()`/`begin_action()`/`route_recover_navigation()` 中 `post_turn_slow` 与 `post_turn_samples` 的清零边界；新增 `post_turn_sample_ok()` 联合要求窄线居中与实际航向对齐（支持 `CLEARING` 尾段预确认，排除电阻宽边/分支）；`update_bar_hold()` 在 `post_turn_slow` 期间禁止侧支 `pass_branch` 锁死歪斜航向。
- [`include/line_follow.h`](../../../include/line_follow.h) / [`src/line_follow.c`](../../../src/line_follow.c)：新增 `post_turn_aligning / post_turn_align_samples / post_turn_heading_rad`；`target_rise()` 在未对准期间返回 `50 cm/s²` 并封顶 `60 cm/s`，连续 3 帧同时满足灰度居中与实际航向对准（含 `wrap_angle_rad` 多圈解缠绕）后立即切入 `400 cm/s²` 快速提速；若出弯时即满足条件则零延迟直接快速提速。

## 4. 边界

- **未烧录、未实车复测**：参数 `50 cm/s²`、`60 cm/s`、`0.05 rad` 为依据本次现场与控制规律设定的初值，待烧录上车复测验证。
