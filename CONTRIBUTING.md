# 协作指南

这个仓库是一台巡线小车的固件（C / STM32Cube HAL）+ 主机回归 + 现场证据归档。
**大部分“失败”不是崩溃，而是某个停车瞬间的判定不对**，所以协作的核心是：
先把现象、证据、根因、改动、验证、边界分清楚，再讨论代码。

先读：

1. [`AGENTS.md`](AGENTS.md) —— 当前生效的规则（授权链路、几何、限界）。**与源码冲突时以源码为准。**
2. [`README.md`](README.md) —— 现状、接线、控制说明。
3. [`CHANGELOG.md`](CHANGELOG.md) —— 历史结论，避免重复踩坑。
4. [`docs/evidence/README.md`](docs/evidence/README.md) —— 证据索引与归档规则。

---

## 1. 本地环境

```sh
# 工具链由 PlatformIO 管理，唯一环境 genericSTM32F103C8
pio run                      # 交叉构建
sh test/run_host_tests.sh    # 主机回归（ASan/UBSan）
git diff --check             # 空白检查
```

- 主机回归需要本机有 `cc`（clang 或 gcc）与 ASan/UBSan。
- 已知长期红测（不是本轮引入，见 `AGENTS.md` §0）：
  `run_pose_clear_anchor_tests.sh`、`run_q22_turn_origin_tests.sh`、`run_hexagon_entry_tests.sh`。
  聚合入口会在它们处中断——**报告时必须写清中断点，不能写“全绿”**。
- 可选开关：`ROUTE_NEW_ALGO_TESTS=1`、`ROUTE_GENERATOR_CHECK=1`、`ROUTE_OLD_ENCODER_TESTS=1`。

## 2. 绝对不要做的事

- **不要擅自烧录、复位、写内存、发 START、驱动电机。** 需要现场信息时只做只读读取
  （DAP halt → 读 → resume → detach），并记录“读取时 ELF”。
- **不要运行 `test/sync_new_track_routes.py`** —— `src/route_table.c` 已含手工实车标定，生成器会覆盖它。
- **不要为了修一行去改全局常数**（见 `AGENTS.md` §4）。三极管提前量、门禁前瞻这类常量牵一发动全身。
- 不要“顺手”放宽硬保护（堵转/反向/速度 PID/时序/俯仰/看门狗）。
- 不要删除或重排已有证据目录；证据过期就在索引里标注，不要静默改写。
- 不要声称渲染验证过 Mermaid、不要声称没跑过的检查通过。

## 3. 提交前检查清单

- [ ] 改动只解决本任务的问题，没夹带无关重构。
- [ ] 新行为的断言加在对应 `test/test_*.c` 与 `test/run_*_tests.sh` 里；**先证明旧代码失败**（`--before` 或回退快照）。
- [ ] `sh test/run_host_tests.sh` 的结果（含中断点）与 `pio run` 的内存占用写进说明。
- [ ] 同步文档：`README.md`（行为/图示）→ `AGENTS.md`（规则变了才改）→ `CHANGELOG.md`（归档结论）。
- [ ] 涉及现场的，证据目录含 `README.md`（现象/只读证据/根因/改动/回归/未验证边界），
      并在 `docs/evidence/README.md` 索引登记，`sh tools/evidence_checksums.sh` 更新 `SHA256SUMS`。
- [ ] 提交信息写清“改了什么 + 为什么”，不要只写“fix bug”。

## 4. 分支与提交

- 默认分支 `main`；开发用 `dev` 或 `fix/<slug>` 分支，PR 回到 `main`。
- 一个 PR 一个主题。涉及路径表数值的 PR 必须在描述里贴出**被改的行与理由**（这些数字是实车标定出来的）。
- CI 只跑 `pio run` + size；主机回归目前靠本地跑，PR 里必须贴结果。

## 5. 报告口径（非常重要）

分开报三件事，不要混：

1. **源码/文档状态**：改了什么、为什么、是否与规则一致。
2. **主机与交叉构建**：跑了什么命令、输出是什么（退出码、中断点、Flash/RAM）。
3. **实车验证**：有没有跑过、跑的是哪张表、读取时 ELF 是什么。**没跑就写“未烧录/未实车”。**

用这四个词区分证据强度：

| 词 | 含义 |
|---|---|
| 实测 | 真跑过命令/真读过硬件，有输出或 dump |
| 读码 | 源码或 HAL 事实 |
| 推断 | 由事实推导，未验证 |
| 未验证 | 完全没证据 |

## 6. 现场只读（DAP）

```sh
sh tools/free_dap.sh            # 列表 → 结束残留 openocd → adapter-only 验证
sh tools/read_route_state.sh    # 读 route/diagnostics 诊断区
sh tools/read_odometry.sh
```

- 探针“已枚举但字符串描述符 stall”不是端口占用问题（见 `docs/evidence/2026-11-10-dap-upload/`）。
- 未做整片 Flash 比对时，**不能宣称板上二进制与本地一致**；RAM 必须用读取时 ELF 解释。
- `g_diagnostics.stop_snapshot` 与 `navigation_trace` 只在 RAM，复位即丢。

## 7. 证据目录约定

```
docs/evidence/<YYYY-MM-DD>-<slug>/
├── README.md        # 现象 / 只读证据 / 根因 / 改动 / 回归结果 / 未验证边界
├── *.log            # 命令原始输出
├── read-time.elf    # 读取时固件（解释 RAM 用）
├── route-before.c   # 可选：回退快照，供 --before 对照
└── *.bin / *.core   # 原始 dump
```

- 只保留 **2026-11-05 及以后** 的证据；更早的结论进 `CHANGELOG.md`，原始文件用 git 历史取回。
- 没有 `README.md` 的目录只能是 `--before` 夹具，必须在索引里标“夹具”。
- 二进制转 LFS / 挂 Release 附件见 [`docs/EVIDENCE-LFS.md`](docs/EVIDENCE-LFS.md)。

## 8. Issue / PR

- Issue 用表单模板（`.github/ISSUE_TEMPLATE/*.yml`）：
  - **Bug report** —— 现场/回归问题：现象 → 复现条件 → 只读证据 → 轨迹 → 根因（未证实标“推断”）→ 建议改动 → 未验证边界；
  - **Feature request** —— 目标行为 → 动机与现状差距 → 影响范围 → 与现有规则冲突 → 验收方式 → 备选方案 → 已知边界。
- PR 用 `.github/PULL_REQUEST_TEMPLATE.md`：六个小节缺一不可（现场现象 / 只读证据 / 根因 / 只改了哪些常量 / 回归与结果 / 未验证边界）。
- 讨论时如果对“车应该怎么走”有分歧，回到 `AGENTS.md` §2 的授权链路与表内数值，不要凭印象调参。
