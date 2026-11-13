# 现场与回归证据索引

**归档范围：2026-11-05 及以后。** 2026-10 与 2026-11-01…04 的证据目录已在 2026-11-13 按归档规则删除
（结论保留在 [`CHANGELOG.md`](../../CHANGELOG.md)，原始日志可用 `git log -- docs/evidence/<date>-<slug>` 取回）。

约定：

- 每个目录是一次“现场只读 + 源码修复 + 回归”的最小证据包，通常含 `README.md`（结论与边界）、
  回归日志、`read-time.elf` 与原始 `*.bin/*.core`、以及被回退的源码快照（`route-before.c` 等）。
- 没有 `README.md` 的目录有两种，都在本表里标注模式：**夹具**（给 `test/run_*_tests.sh` 提供
  `--before` 源码或真实回放输入）与 **原始 dump**（只有 `ram/flash.bin`、读取时 ELF 与解码文本，
  结论写在上层文档或 `CHANGELOG.md`）。
- 校验和见 [`SHA256SUMS`](SHA256SUMS)（`sh tools/evidence_checksums.sh` 重新生成）。
- 二进制（`*.elf`、`*.bin`、`*.core`、`*.png`、`*.jpg`、`*.csv`）建议转 LFS 或发布附件：
  见 [`docs/EVIDENCE-LFS.md`](../EVIDENCE-LFS.md)，**本仓库工作树当前不启用 LFS 过滤器**，
  避免未安装 `git-lfs` 的环境无法 checkout。
- 证据不是规范。当前有效规则只看 [`AGENTS.md`](../../AGENTS.md) 与源码；本目录里的旧数值、
  旧状态机、已被反驳的“根因”一律不代表现在。

## 2026-11-12

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-12-dashed-axis-q4-approach`](2026-11-12-dashed-axis-q4-approach/README.md) | 回归 | 虚线整行固定航向；Q4 起转距离 `TURN_Q4_STRAIGHT_CM=15` 与方案 4/9 共用 |
| [`2026-11-12-dashed-gap`](2026-11-12-dashed-gap/README.md) | 现场+回归 | 虚线 5/5 cm 短划空白不再按丢线停车（3200 ms / 50 cm 放宽） |
| [`2026-11-12-dashed-resistor`](2026-11-12-dashed-resistor/) | 夹具 | 虚线行末端横杠判据（≥6 路）的现场输入 |
| [`2026-11-12-imu-midrun-live.txt`](2026-11-12-imu-midrun-live.txt) | 现场 | 运行期 IMU 采样状态的 SWD 文本快照 |
| [`2026-11-12-imu-sample-stability`](2026-11-12-imu-sample-stability/README.md) | 回归 | issue #9：`STALE` 不等于失效；I²C 连续 3 帧才降级 |
| [`2026-11-12-imu-single-burst`](2026-11-12-imu-single-burst/README.md) | 回归 | issue #10：每周期一次 15 字节连读，最坏阻塞 4→2 ms |
| [`2026-11-12-q16-fail`](2026-11-12-q16-fail/) | 夹具 | Q16 现场基线输入 |
| [`2026-11-12-q16-pivot-center`](2026-11-12-q16-pivot-center/README.md) | 现场+回归 | 三极管角点枢轴按“确认点”定位（16.85 cm 上限） |
| [`2026-11-12-q22-extra-junction`](2026-11-12-q22-extra-junction/) | 夹具 | Q22 多计节点现场输入与 `--before` 源码 |
| [`2026-11-12-q22-pivot-late`](2026-11-12-q22-pivot-late/) | 夹具 | Q22 枢轴晚起转现场输入 |
| [`2026-11-12-r17-corner-match`](2026-11-12-r17-corner-match/README.md) | 回归 | R17 后 95 cm 行保留前一弯出口方向位移 |
| [`2026-11-12-r17-live-exit`](2026-11-12-r17-live-exit/) | 夹具 | R17 出弯现场输入 |
| [`2026-11-12-r17-pivot-footprint`](2026-11-12-r17-pivot-footprint/) | 夹具 | R17 枢轴足迹现场输入与 `--before` 源码 |
| [`2026-11-12-r25-stop`](2026-11-12-r25-stop/) | 夹具 | R25 首次停车现场输入 |
| [`2026-11-12-r25-wide-exit`](2026-11-12-r25-wide-exit/README.md) | 现场+回归 | 宽线不算歧义；`capture_line_ms` 溢出是真 bug |
| [`2026-11-12-r25-wide-line`](2026-11-12-r25-wide-line/) | 夹具 | R25 宽线现场输入 |
| [`2026-11-12-status-led-runtime`](2026-11-12-status-led-runtime/README.md) | 回归 | PC13 每秒复查陀螺仪，异常 250 ms 闪烁 |
| [`2026-11-12-transistor-pivot-center`](2026-11-12-transistor-pivot-center/) | 夹具 | 三极管枢轴 `--before` 表快照 |

## 2026-11-11

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-11-ring-scheme8-entry`](2026-11-11-ring-scheme8-entry/README.md) | 现场+回归 | 方案 8 起跑锚点必须在环岛北侧 `(345,110)` 朝南 |
| [`2026-11-11-status-led`](2026-11-11-status-led/README.md) | 回归 | 上电后陀螺仪初始化成功常亮（已被运行期复查版取代） |
| [`2026-11-11-two-left-turns`](2026-11-11-two-left-turns/README.md) | 现场+回归 | 元件保持 / 相邻角点交接 / 30 cm 短连接偏边出口 |
| [`2026-11-11-upper-right-transistor`](2026-11-11-upper-right-transistor/README.md) | 现场+回归 | 电阻紧接转角：枢轴放到几何角点（用户授权特例） |

## 2026-11-10

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-10-bottom-right-left-turn`](2026-11-10-bottom-right-left-turn/README.md) | 现场+回归 | 方案 1 索引 7 段距 275→265 cm 校正门禁 |
| [`2026-11-10-count3-no-right`](2026-11-10-count3-no-right/README.md) | 现场+回归 | 185 cm 距离优先 + 到角后 12 cm/1200 ms 出口搜索 |
| [`2026-11-10-dap-upload`](2026-11-10-dap-upload/README.md) | 主机+工具 | 探针字符串描述符 stall 的判定与 `free_dap.sh --check` |
| [`2026-11-10-encoder-heading-scale`](2026-11-10-encoder-heading-scale/README.md) | 回归 | 编码器估角系数 0.641→0.748 |
| [`2026-11-10-positive90-left`](2026-11-10-positive90-left/) | 现场 | +90° 行实测左转的只读输入 |
| [`2026-11-10-q13-short-link-stop`](2026-11-10-q13-short-link-stop/README.md) | 现场+回归 | 短连接偏边出口 ±3 门限（普通仍 ±2） |
| [`2026-11-10-route-row1-no-turn`](2026-11-10-route-row1-no-turn/README.md) | 现场 | 第 1 行授权从未发生（门禁晚于灰度窗口） |
| [`2026-11-10-row2-turn-gate`](2026-11-10-row2-turn-gate/README.md) | 现场+回归 | `ROUTE_GATE_LOOKAHEAD_CM` 补杆半跨 = 27.85 cm |
| [`2026-11-10-row3-transistor-turn`](2026-11-10-row3-transistor-turn/) | 现场+夹具 | 索引 3 三极管处横线/分支现场图与输入 |
| [`2026-11-10-row5-turn-failure`](2026-11-10-row5-turn-failure/) | 夹具 | 索引 5 未转弯的 `--before` 源码与只读状态 |
| [`2026-11-10-row6-no-turn`](2026-11-10-row6-no-turn/) | 夹具 | 索引 6 未转弯的只读状态 |
| [`2026-11-10-transistor-bar-hold`](2026-11-10-transistor-bar-hold/README.md) | 回归 | 全排横线首帧锁航向、暂停灰度 PID |

## 2026-11-09

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-09-fast-reverse`](2026-11-09-fast-reverse/README.md) | 仿真 | 快速版路径与反向减速原型（默认仍关闭） |
| [`2026-11-09-four-new-routes`](2026-11-09-four-new-routes/README.md) | 仿真+生成 | 方案 4/5/6/7 加入路径表 |
| [`2026-11-09-push-calib`](2026-11-09-push-calib/README.md) | 现场 | 手推 60 cm 里程标定 |
| [`2026-11-09-speed-without-stability`](2026-11-09-speed-without-stability/README.md) | 仿真 | A1–A3 提速与环岛 28/45 |
| [`2026-11-09-turn-before-distance`](2026-11-09-turn-before-distance/README.md) | 现场+回归 | 非 90° 自定义角必须先走满段距、且转到设定角 |
| [`2026-11-09-turn-late-4cm`](2026-11-09-turn-late-4cm/README.md) | 现场+回归 | 方案 0 第 0 行段距 230→234（晚 4 cm） |

## 2026-11-08

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-08-black-line-oscillation`](2026-11-08-black-line-oscillation/README.md) | 现场+回归 | 混速器把共同欠速放大成差速（141→6 cm/s） |
| [`2026-11-08-braking-calibration`](2026-11-08-braking-calibration/README.md) | 手册 | `a_safe` 的两种测法与写回；滚弯上限 `sqrt(14.9·a)` |
| [`2026-11-08-left-turn-distance`](2026-11-08-left-turn-distance/README.md) | 现场 | 第一次左转的起转里程只读 |
| [`2026-11-08-rolling-turn`](2026-11-08-rolling-turn/README.md) | 仿真+回归 | 90° 改相切圆弧 R=13，单动作 1445→470 ms |
| [`2026-11-08-start-fix`](2026-11-08-start-fix/README.md) | 现场+回归 | 计时误锁：DWT 测量 + 连续 2 周期/单次 10 ms 才锁故障 |
| [`2026-11-08-start-left-turn`](2026-11-08-start-left-turn/README.md) | 现场+回归 | START 重锚航向零点；段长 0 行禁止位姿交棒 |
| [`2026-11-08-straight-gray-steer`](2026-11-08-straight-gray-steer/README.md) | 现场+回归 | 直行段由灰度 PID 主导，IMU 只做阻尼 |

## 2026-11-07

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-07-course-verify`](2026-11-07-course-verify/README.md) | 仿真工具 | 整圈 + 27 元件覆盖的独立验证与基线 |
| [`2026-11-07-motor-mg310-12v`](2026-11-07-motor-mg310-12v/README.md) | 硬件参数 | MG310 1:10/12 V：780 计数/圈、距离系数 1.525 |
| [`2026-11-07-oversteer`](2026-11-07-oversteer/README.md) | 现场+回归 | 位姿抢主控 → 灰度优先；出弯容差 3→8 cm |
| [`2026-11-07-pose-navigation`](2026-11-07-pose-navigation/README.md) | 仿真+回归 | 位姿 waypoint 链、环岛多边形、有界盲行 |
| [`2026-11-07-resistor-node`](2026-11-07-resistor-node/README.md) | 现场+回归 | 电阻首节点误转：计数 OR 距离 + 确认节点 |
| [`2026-11-07-scheme1-start`](2026-11-07-scheme1-start/) | 原始 dump | 方案 1 起跑只读（`ram/flash.bin` + 读取时 ELF，无文字结论） |
| [`2026-11-07-scheme12-start`](2026-11-07-scheme12-start/) | 原始 dump | 方案 1/2 起跑只读 + `trace.txt` |
| [`2026-11-07-speed`](2026-11-07-speed/README.md) | 仿真 | 提速与反向减速实验 |
| [`2026-11-07-speed-sweep`](2026-11-07-speed-sweep/README.md) | 仿真 | 234 组提速扫描与边界 |
| [`2026-11-07-start-on-black`](2026-11-07-start-on-black/) | 原始 dump | 黑线上的启动现场基线（无文字结论） |
| [`2026-11-07-step7`](2026-11-07-step7/README.md) | 仿真+回归 | 右下角段末回退 15 cm 与滑行式减速 |
| [`2026-11-07-top-left-stop`](2026-11-07-top-left-stop/) | 原始 dump | 左上角停车只读 + `decoded.txt` |
| [`2026-11-07-top-right-count`](2026-11-07-top-right-count/README.md) | 现场 | 右上角计数 9/11 与距离授权 |
| [`2026-11-07-turn-early-recheck`](2026-11-07-turn-early-recheck/README.md) | 现场 | 编码器估角 90.05° 实测只转 75° 的复查 |

## 2026-11-06

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-06-distance-margin`](2026-11-06-distance-margin/README.md) | 生成+仿真 | 表内距离 = 几何 −5 cm；生成器与 `--check` |
| [`2026-11-06-full-course`](2026-11-06-full-course/README.md) | 仿真 | 全程重标定第 1 轮基线 |
| [`2026-11-06-new-track`](2026-11-06-new-track/README.md) | 仿真 | 375×220 新赛道与首个完整闭合圈 |
| [`2026-11-06-official-route`](2026-11-06-official-route/README.md) | 仿真 | 正式赛道路径表写入与回放 |
| [`2026-11-06-q6-stop`](2026-11-06-q6-stop/README.md) | 仿真+回归 | Q4 `0x0f` 四路分支漏计与临时几何出口轴 |
| [`2026-11-06-short-link`](2026-11-06-short-link/) | 仿真夹具 | 30 cm 短连接与环岛入口的多轮日志 |
| [`2026-11-06-simulator-repair`](2026-11-06-simulator-repair/README.md) | 仿真+回归 | 首弯出口横移误计数（C/TS 共有缺口） |

## 2026-11-05

| 目录 | 模式 | 结论摘要 |
|---|---|---|
| [`2026-11-05-entry-loss`](2026-11-05-entry-loss/README.md) | 现场+回归 | 入口预算交接；速度合格无线转 RECOVERING |
| [`2026-11-05-junction-count`](2026-11-05-junction-count/README.md) | 现场 | `junctions_seen=4` 与三次 `ACTION_TIMEOUT` |
| [`2026-11-05-left-fail`](2026-11-05-left-fail/README.md) | 现场+回归 | 非目标过口 16 cm/s 限速与短段转弯限速 |
| [`2026-11-05-maneuver-loss`](2026-11-05-maneuver-loss/README.md) | 回归 | 普通动作/离口不因失线直接停车 |
| [`2026-11-05-race-review`](2026-11-05-race-review/) | 主机夹具 | 竞速审查回归日志 |
| [`2026-11-05-start-unable`](2026-11-05-start-unable/README.md) | 现场 | 在线无法启动的只读现场 |
