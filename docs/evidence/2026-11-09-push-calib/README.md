# 2026-11-09 手推 60 cm 里程标定（DAP 只读）

## 方式与边界

- 用户：DAP 已连接，手推车 60 cm，要求读取校准。
- 现场：CMSIS-DAPv2 `CH570RF0002`，SWD 1 MHz，OpenOCD 0.12 前台受管启动（用后关闭，无孤儿）。
  gdb `halt → 读 → resume → detach`；**未复位、未烧录、未写内存、未操作电机**。
- 实时读（target 运行时 `mdw`/`dump_image`）在该探针上返回**全零/错数据**，不可用；
  所有数值均来自 halt 态读数。

## 固件一致性（决定 RAM 能否用本地 ELF 解释）

- halt 态 dump 0x08000000 起 64 KB，与本地 `.pio/build/genericSTM32F103C8/firmware.bin`
  （21:34 构建，51900 B）比对：**0x0000–0xBFFF 逐字节相同**，0xC000 起（.rodata/路线表区）不同。
  → 板上镜像 ≠ 当前本地构建，但里程/编码器/控制这部分代码与本地一致。
- RAM 交叉验证：`follow.odometry.calibration.left_counts_per_rev = 1064`、
  `left_cm_per_count = 0.0141725997`、`calibration.confirmed = true`、`ready = true`，
  与 `include/motion_config.h` 当前值一致，说明本地 ELF 的结构体偏移可直接用。
- 本地 `firmware.elf` 的 `route[]` 位于 0x0800C5E4，正落在差异区内 → 板上路线表不是本地这份。

## 基线（22:12，车静止）

| 项 | 值 |
|---|---|
| `distance_cm` | 128.893646 |
| `left_distance_cm` / `right_distance_cm` | 131.931747 / 125.851677 |
| `odometry.previous.left` / `.right` | 56227 / 8880 |
| `left_cm_per_count` = `right_cm_per_count` | 0.0141725997（1064 计数/圈，π×4.8/1064） |
| `state` / `stop_reason` | `LINE_STOPPED` / `LINE_STOP_ENCODER`（locked 类，START 会被拒） |
| `left_delta` / `right_delta` | 0 / 0 |

`stop_snapshot`（更早一次真实运行）：`reason=LINE_STOP_ENCODER`、`state_before_stop=LINE_JUNCTION`、
`route_state=ROUTE_EXECUTING`、`sample_ms=11159`、`distance_cm=129.177`、轮速 -2.39 / 6.94 cm/s。

## 手推后（TIM 原始计数，22:19–22:22 两次读数稳定）

| 项 | 值 |
|---|---|
| TIM1 CNT（左，`0x40012C24`） | 52091（基线 56227，Δ **−4136**） |
| TIM4 CNT（右，`0x40000824`） | 12982（基线 8880，Δ **+4102**） |
| 换算轮程（0.0141726 cm/count） | 左 58.618 cm、右 58.136 cm |
| 轴中点里程（两轮平均） | **58.377 cm** |
| 航向变化 | (58.618−58.136)/14×0.641 = 0.0221 rad ≈ **1.26°**（基本直线） |

即：当前标定下，这次“60 cm”被记成 **58.38 cm**（−2.70%）。

若 60.0 cm 为准确参考：

- 真实每计数轮程 = 60/4119 = **0.0145667 cm/count**（当前 0.0141726）
- 修正系数 = 60/58.377 = **1.02780**
- 等价改法（三选一）：
  - `LEFT/RIGHT_COUNTS_PER_WHEEL_REV` 1064 → **1035.2**（≈13×4×20=1040 的 1:20 减速比，与 2026-11-08 备注的 2.3% 差吻合）
  - `LEFT/RIGHT_WHEEL_DIAMETER_CM` 4.8 → **4.933**
  - `ODOMETRY_DISTANCE_SCALE` 1.0 → **1.0278**

## 关键发现：里程被永久冻结（本次读数为什么停在 128.894）

- 手推的 4119 计数是**一个控制周期内到账的**（推测发生在调试 halt 窗口内，halt 期间 TIM 仍在计数，
  resume 后整段运动变成一个 delta），远超合理性上限
  `650×0.005 + 4×0.01417 = 3.31 cm/周期`。
- `odometry_update_with_heading()` 判 `false` → `line_follow_stop(LINE_STOP_ENCODER)` 并 **return 前不更新
  `previous`**；此后每周期 delta 仍是同一大值 → 永远失败，`previous` 永不重新同步。
  实测 `previous` 在 22:12→22:22 一直是 56227/8880，`distance_cm` 一直 128.893646，`left/right_delta=0`，
  而 TIM 计数已变 ≈4100 计数。
- 结论：**一次 >3.31 cm 的单周期跳变（调试 halt、打滑、编码器毛刺）会把里程永久冻死直到复位**；
  本次手推读数只能用 TIM 原始计数换算，`distance_cm` 本身已不可信。

## 结论与下一步

1. 当前比例按本次手推是**偏小 2.7%**（车走得比记的多）。但 60 cm 单次手推的参考精度有限，
   且这次运动没进里程统计（只靠原始计数换算），建议复测后再写回。
2. 复测协议（推荐）：断电重启（同时清 `LINE_STOP_ENCODER` 锁与计数）→ 我在推的过程中**不 halt**
   → 用户沿直尺推 **100 cm**（两次 50 cm 更好，取平均）→ 推完静止后我读一次 `distance_cm`。
   若读成 ≈97.3 cm 即确认 2.7%，再改 `motion_config.h`。
3. 未改任何项目文件；`firmware.bin` 未重烧。

## 追加：断电重启后复测（第二次 60 cm）

- 用户断电重启后确认：`control_count=6449`、`state=LINE_IDLE`、`stop_reason=LINE_STOP_NONE`、
  `distance_cm=0`、左右轮 `0/0`、`previous=0/0`、TIM1/TIM4 计数 `0x0` → 计数与锁均已清零。
- 手推后（本次里程正常积分，未冻结）：`distance_cm=61.4596`、`left=61.6086`、`right=61.3109`、
  `heading=0.01363 rad (0.78°)`、`previous=61189/4326`（左侧回绕：61189−65536 = **−4347**，
  与 `left_sign=-1` 一致）、TIM1 `0xEF05`=61189、TIM4 `0x10E6`=4326、`left/right_delta=0`。
- 换算：左 4347 计数 = 61.61 cm、右 4326 = 61.31 cm、轴中点 **61.46 cm**。
  即这次“60 cm”被记成 61.46 cm（**+2.4%**）。

## 两次合计的结论（修正前一节的单次结论）

| 次 | 左/右计数 | 轴中点里程 | 相对“60 cm” |
|---|---|---|---|
| A（23:1x，重启前） | 4136 / 4102 | 58.377 cm | −2.70% |
| B（23:3x，重启后） | 4347 / 4326 | 61.459 cm | +2.43% |
| **合计（120 cm）** | **8455.5** | **119.836 cm** | **−0.14%** |

- 单次 60 cm 手推的落点散布约 ±2.5%，两次方向相反；**合计 120 cm 只剩 −0.14% 误差**，
  隐含计数比例 1064×119.836/120 = **1062.6**，与当前 1064 差 0.14%（同一精度量级内）。
- → **不改 `motion_config.h`**：当前 1064 计数/圈 / 直径 4.8 cm / 系数 1.0 在 120 cm 尺度上
  已经对得上；上一节“偏小 2.7%”是单次手推落点误差，不成立。
- 左轮略大于右轮：两次左/右计数比 1.0083、1.0049（左轮多走 0.5–0.8%）。二阶项，
  若以后要压弯道误差可把 `LEFT_WHEEL_DIAMETER_CM` 调到 ≈4.82，暂不动。
- 若要 0.2% 级精度，需用地面两标记 + 卷尺的 200–300 cm 直线推（或电机匀速跑直线），
  单次 60 cm 手推的复现性不够。
