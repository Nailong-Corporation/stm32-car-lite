# 2026-11-08 只读：第一次左转的起转里程（电机/编码器数据）

用户问题：读取电机数据，走了多少厘米开始左转。

## 现场与方式

- ST-Link 本次已枚举（`STM32 STLink`，VID:PID `0483:3748`，openocd 0.12.0，
  `adapter speed 1000`，`interface/stlink.cfg` + `target/stm32f1x.cfg`）。
- 短暂 halt 后用 `arm-none-eabi-gdb` 直读符号（`g_diagnostics`、`follow.route`、
  `follow.odometry`），并 dump SRAM `0x20000000..0x20005000` 与 Flash
  `0x08000000..0x0800E000`；读毕 `monitor resume` + detach，目标仍在跑。
- **未复位、未烧录、未请求 START、未写任何变量**；现场车处于 `LINE_STOPPED`
  （目标轮速 0），halt 期间电机输出为 0。
- 固件一致性：板上 Flash 前 51220 B 与本地 `firmware.elf`（10:57 构建）`objcopy -O binary`
  结果**逐字节相同**（差异 0 字节）。因此下面的结构体偏移/取值可用本地源码解释。
  （`.pio/build/.../firmware.bin` 是 09:12 的旧文件，与本 ELF 不一致，勿用它比对。）

## 本次运行的关键读数

路线：`ROUTE_SCHEME_SELECT=0`（调试 4 步），第 0 行 = `CUSTOM_TURN -90°`（左转 90°，
非滚动转弯），表内距离 100 cm，计数 1。

| 项目 | 读数 |
| --- | --- |
| START | 已接受（按键 1 次 / 请求 1 次），`LINE_START_ACCEPTED` |
| 末状态 | `LINE_STOPPED` / `LINE_STOP_ROUTE`，`ROUTE_FAILED` / `ROUTE_FAILURE_EXIT_LOST` |
| 路径索引 | 0（第 0 行仍失败），`junctions_seen=1` |
| **起转里程 `route.entry_cm`** | **95.71 cm**（EXECUTING 开始，pivot 起点） |
| 转弯前减速起点 `turn_approach_origin_cm` | 78.60 cm（比起转早 17.1 cm） |
| 转过的角度 | `actual_turn_rad = -1.5544 rad ≈ -89.1°`（左） |
| 停车时总里程 | 169.27 cm（停车快照内 168.53 cm） |
| 左右轮累计里程 | 左 146.04 cm / 右 192.49 cm（右外轮长 46.5 cm，符合左转） |
| 轮轴位姿（起点朝前的里程系） | x=113.64 cm，y=-64.16 cm（y 向右为正 → 向左偏 64 cm） |
| 停车时灰度 | `mask=0`（全白/全无线），`actual_turn_rad` 已到 -89.1° |
| 时序 | `task_duration_us=1104`，`overrun_peak_us=3666`，无计时故障 |
| 自动恢复/回调 | `auto_resume_count=0`，`route_stop_events=0` |

## 结论

- 本次运行**在里程表 95.7 cm 处开始左转**（表内标称 100 cm，提前约 4.3 cm）；
  从 78.6 cm 起就已经进入转弯减速段。
- 左转本体完成到 -89.1°（目标 -90°），但随后**完全丢线**（灰度 mask=0，
  持续 4430 ms 无可信线），触发 `EXIT_LOST`，在总里程 169.3 cm 处停车；
  没有进入下一行（index 仍 0），也没有回调停车。
- 里程按当前标定（轮径 4.8 cm、`COUNTS_PER_WHEEL_REV=780`、
  `ODOMETRY_DISTANCE_SCALE=1.5`）换算，属编码器里程，不是卷尺实测。

## 附件

- `ram.bin`：SRAM 20 KB 原始 dump（sha256 32fa77a0…）。
- `flash-head.bin`：板上 Flash 前 56 KB（sha256 a31e6b4a…）。
- 未保存 ELF（本地构建产物即可复现：`.pio/build/genericSTM32F103C8/firmware.elf`）。

## 追加：2026-11-08 11:2x 手转轮标定（同一次只读 ST-Link）

- 用户报告“实际 30 cm 左右就开始转向”，与 95.7 cm 的里程读数不符，故做编码器标定。
- 推车法（50 cm，卷尺）先测一次：`left_distance_cm` +106.8 cm、`right_distance_cm` +74.1 cm，
  左右轮增量严重不一致（打滑/偏转），判定不可用于定标。
- **架空手转左轮整 10 圈**（车已停、电机断输出）：`left_distance_cm` 233.470→542.055 cm，
  增量 308.585 cm；按当时每计数 0.0289993 cm 换算 = **10641 计数 → 1064 计数/圈**；
  16 位原始计数 57485→46843（左符号 -1）同样得到 10642 计数，两路一致。右轮未动（+0.26 cm 噪声）。
- 旧配置 `780 / 1.5` 等效 **520 计数/圈** → 里程与轮速**虚高 2.05 倍**；
  表内 100 cm 实际只走约 49 cm，所以第一段 100 cm 的转弯在里程 95.7 cm 时就执行了，
  物理上约 **46.8 cm**（不是 95.7 cm）。
- 修正：`COUNTS_PER_WHEEL_REV 780→1064`、`ODOMETRY_DISTANCE_SCALE 1.5→1.0`，
  新每计数 0.014173 cm，每输出轮一圈 15.08 cm；`pio run` SUCCESS（Flash 50928 B / RAM 10884 B）。
  **未烧录**；轮径 4.8 cm 只作几何值，贴地滚动周长仍待赛道实测。
