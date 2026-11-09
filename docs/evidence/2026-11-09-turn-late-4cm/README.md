# 2026-11-09 方案 0 第一步转弯晚 4 cm（出弯平行错线修复）

工作目录：`/Users/zhendong/Documents/PlatformIO/Projects/car_stm32`
仿真器：`/Users/zhendong/Documents/stm32car_simulator`（本轮只同步内嵌表与断言，未改控制律）
本目录产物：`README.md`

> 边界：**未烧录、未连板、未操作电机**。结论来自实车照片/用户描述 + 源码几何推导 + 主机/仿真回放；
> 实车效果需用户重烧后复测。

---

## 1. 现场与用户要求

- 用户实测 `ROUTE_SCHEME_SELECT=0`（当前调试表：第 0 行右转 90°，`corner_arc_enabled=true`）：
  **第一步转弯后，小车与出弯线平行但整体偏在线内侧约 4 cm**（照片 IMG_1103：右转后位于顶边
  下方、灰度杆压不到线），比赛规则下会判离线并提前停车。
- 用户给的修正：**“转弯前应再行驶 4 厘米”**，即把起转点整体后移 4 cm。

## 2. 几何与代码路径（为什么 +4 cm 是“角点后移”，不是改触发阈值）

方案 0 第 0 行（`src/route_table.c`）：`CUSTOM_TURN +90°`、`arc=true`、`segment_length_cm=230`。

- `route_start()` 的 waypoint 链：`waypoint[0] = start + (230 + ROUTE_WAYPOINT_MARGIN_CM 5) cm`
  → 修正前角点 **K = 235 cm**（车轴里程）。
- 滚动转弯几何（`corner_arc_update()`）：
  - 入弯切点 `E = K - R·u`，`R = CORNER_ARC_RADIUS_CM = 13`
  - 出弯切点 `X = K + R·o`（`o` = 入弯方向按转向旋转 90°）
  - 起转（`arc_active`）= 位姿 `proj = (K−p)·u ≤ R + CORNER_ARC_ENTER_TOL_CM(0.5)`
- 只要车在 `E` 之前就开始 90° 圆弧，整条圆弧与出弯切点 `X` 就整体沿入弯方向少走 δ：
  出弯后小车沿 `X` 的切线方向走，与真实出弯线（过物理角点）**平行错开 δ**。
  δ = 4 cm 与照片一致。
- 因此“转弯前再走 4 cm”= 把本行角点/waypoint 后移 4 cm：段距 `230 → 234`
  （表内约定“几何 − 5”，即物理段长 239 cm）。改一个数同时移动：
  - 距离判据 `d − origin ≥ segment_length_cm`（230 → 234）
  - 位姿角点 `K`、入弯切点 `E`（235 → 239，`E` 同步 +4）
  - 出弯切点 `X = K + R·o`（落回出弯线上）
- 说明：只改 `arc_active` 阈值不动 `K` 无效——期望航向是按**固定圆心 C** 的切线算的，
  晚触发会被位姿航向自洽拉回，横向残差只剩 δ²/(2R)≈0.6 cm；要消掉 4 cm 必须移动角点。

## 3. 改动

| 文件 | 改动 |
| --- | --- |
| `src/route_table.c`（方案 0 第 0 行） | `segment_length_cm` **230 → 234**（几何 239−5），注释记录原因 |
| `stm32car_simulator/src/sim/route_parser.ts` | 内嵌 `DEFAULT_ROUTE_TABLE_C` 同步为 234 |
| `stm32car_simulator/tests/firmware_sync.test.ts` | 断言 230 → 234 |

未改任何控制律 / 参数（`TURN_PIVOT_APPROACH_CM`、`CORNER_ARC_*`、`TARGET_RISE`、环岛、制动包络均未动）。

## 4. 验证

- **固件构建**：`pio run` SUCCESS（Flash 51624 B / RAM 10904 B；只改表常量，与改前同尺寸）。
- **角点/起转点核对**（主机小程序直接 `route_init/route_start` 读 waypoint）：
  - 修正后 `rows=2`、`row0.len=234.00`、`waypoint0=(0,-129)` → 距起点 **239.00 cm**（修正前 235 cm，`(0,-125)`）
  - 滚动转弯起转点（`proj = R+0.5`）由 **221.5 cm → 225.5 cm** 车轴里程：即转弯晚 4 cm。
- **仿真器**：`node tests/run.mjs` **52 PASS**（含 firmware sync、方案 1/2/3 整圈、环岛）；
  `npm run build` 成功、`dist/` 已重建（内嵌表同步）。
- **C/TS parity**：`node tests/firmware_parity.mjs` **七组全 PASS**（方案 1–7；方案 0 只在
  `PARITY_POSE_NAV=0` 的 legacy 组跑，默认不跑；本轮只改方案 0 表值，不影响其锁步）。
- **主机套件**：`test/test_route_schemes.c` 仍红，且**改动前就是红**：
  - HEAD 版本：`total_len` 断言失败（表内 4 行与测试期望 480 cm 不符）
  - 当前工作树（用户 WIP，2 行）：`count == expected_steps` 断言失败（2 ≠ 4）
  - 与本次段距改动无关；测试里的方案 0 期望值仍写着用户旧调试表，未随 WIP 表更新。

## 5. 边界与下一步（实车）

- 本轮 **未烧录**。重烧（`ROUTE_SCHEME_SELECT=0` 默认）后看第一步：车应在线内侧不再偏 4 cm、
  出弯后灰度能压到线。
- 这个数是**手搭调试赛道的距离标定**：若复测变成“转弯偏晚、出弯偏在线外侧”，把 234 回调
  **233 / 232**；每次 ±1 cm 微调，不要同时改 `CORNER_ARC_*` 或 `TURN_PIVOT_APPROACH_CM`。
- 正式方案（1–7）的表由 `test/new_track_routes.json` 生成，本轮未动。若正式赛道也出现
  “每条边都早转 4 cm”，那是**位姿里程/角点标定**或圆弧出弯动力学问题（不是本调试行的距离），
  应另立任务按“首个弯实测偏移”校准，而不是逐行改距离。
- 注意：`test/sync_new_track_routes.py` 目前仍按旧的 `debug_rows` 生成方案 0（cruise 200、4 行、
  无 arc），与工作树里手工调试表不一致；**不要在未先同步 `debug_rows` 的情况下运行该生成器**，
  否则会覆盖本行改动与用户 WIP 调试表。
