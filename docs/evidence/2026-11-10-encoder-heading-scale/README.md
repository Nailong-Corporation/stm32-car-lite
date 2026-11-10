# 2026-11-10 IMU 降级时 90° 转向过转到 ~105°：编码器估角系数偏小

## 0. 现场现象（用户 2026-11-10）

- 同一份固件、同一段赛道、同一条行：
  `{ 1, 28.0f, CUSTOM_TURN, 80, 90.0f, false, 105.0f, 0.0f, TURN_RIGHT_ANGLE_STRAIGHT_CM }`。
- **有时车体正好转 90°**；**有时车体在 105° 左右**才停/继续。
- 用户判断“可能是 IMU 初始化失败所致”，要求检查并修复编码器测算角度的算法。

## 1. 分支确认

两条路径的控制律完全相同，唯一差别是航向来源（`src/line_follow.c`）：

- IMU 正常：`odometry.heading_rad` 直接取 `mpu6050_update()` 的实测相对航向
  （`odometry_update_with_heading(..., use_imu=true, ...)`），`turn` 就是车体真值。
- IMU 初始化失败 / 运行中失效：`heading_source` 锁存为 `HEADING_ENCODER`，
  `turn = (Δl − Δr) / WHEEL_TRACK_CM × ODOMETRY_HEADING_SCALE`
  （`src/odometry.c:82`）。

所以“同一行有时 90°、有时 105°”只能是估角比例的问题：估角到 90° 时车体已经转到 105°，
即 `估计/真值 = 90/105 = 0.857`。

用 DIAG 也能确认走的是哪条路径（README:162）：
`heading_source`（0 编码器 / 1 IMU）、`heading_fallback_reason`、`imu_init_failure_stage`。

## 2. 根因：`ODOMETRY_HEADING_SCALE` 由 2026-11-07 的一次单点目测定成 0.641

历史链条（都在 `include/motion_config.h:141` 的注释里）：

1. 2026-10-29：`75° / 97.59° = 0.768` → 取 0.77。
2. 2026-11-07：ST-Link 读到“编码器测得 90.0528° 才进入出口找线”，用户目测实际约 75°，
   于是 `0.77 × 75/90.0528 ≈ 0.641`。
3. 2026-11-08 稳定性审计（`docs/analysis/2026-11-08-stability/01-hardware-io.md:502`）
   已把 0.641 标为“**单点目测**”，并预测“**IMU 失效后整轮转向角系统性偏小**”——
   转向角估小 → 车多转，正是本次现场现象。

本次修正用**差分实测**取代单点目测：两次运行只切换航向来源，其余（速度、赛道、行、
地面、电池）相同，因此 15° 的差就是估角误差：

```
新系数 = 旧系数 × 实测车体角 / 命令角 = 0.641 × 105/90 ≈ 0.748
```

等价地：真实打滑增益 k≈0.748（轮差只有约 75% 变成车体转角），
而 0.641 让估角只有真值的 0.857，二者之比正好是 15° 过转。

## 3. 代码改动

- `include/motion_config.h`：`ODOMETRY_HEADING_SCALE` **0.641f → 0.748f**，
  注释改为差分实测的来源、推导、现场标定步骤（用 `turn_exit[i].handoff_turn_rad`
  与量角器一次算出准确值）和合理区间 0.65~0.85。
- 未改 `WHEEL_TRACK_CM`、`ODOMETRY_DISTANCE_SCALE`、任何控制律/门限/路径表。
  只改“轮差 → 航向”的换算比例，IMU 正常时该系数不参与。

## 4. 回归 `test/test_encoder_heading_scale.c`

用一个显式的“车体真值”模型复现现场：

- 车轮按目标轮速一阶跟随（τ=40 ms），编码器计数由轮程产生（16 位量化）；
- **车体真实转角 = 0.748 × (Δl − Δr)/track**（0.748 即本次反推的实测打滑增益）；
- 同一条 90° 行跑两遍：一遍给 IMU 实测航向，一遍从第一帧起 `imu_valid=false`（降级编码器）。

断言：

1. `ODOMETRY_HEADING_SCALE` 与实测打滑增益之差 ≤0.06；
2. IMU 分支交棒角 = `90° − ROUTE_WAYPOINT_EXIT_ANGLE_RAD`（6.9°）±3°，即 ~83°；
3. 编码器分支交棒角与 IMU 分支之差 ≤4°（不允许再出现“有时 90°、有时 105°”）；
4. 编码器分支交棒角必须 <90°（交棒时已过转就再也回不来）；
5. 左右转向符号都必须正确。

修复前后：

| 系数 | 左转 IMU 车体角 | 左转编码器车体角 | 结果 |
|---|---|---|---|
| 0.641（修复前） | 82.0° | **95.8°** | 断言 3 失败（`regression-before-0.641.log`） |
| 0.748（修复后） | 82.0° | 82.0° | PASS（18103 checks） |

`docs/evidence/2026-11-10-encoder-heading-scale/regression-before-0.641.log` 是显式
`-DODOMETRY_HEADING_SCALE=0.641f` 复编译的失败记录。

修复后交棒角 82° 而不是 90° 是**设计如此**：`ROUTE_WAYPOINT_EXIT_ANGLE_RAD=0.12`
在角点附近提前交棒，剩余 ~7° 由离口灰度位置 PID 吃掉——IMU 分支实测正好 90° 就是这条链路的证据。

## 5. 验证

```sh
sh test/run_encoder_heading_scale_tests.sh     # PASS 18103 checks
pio run                                        # SUCCESS Flash 52884 B / RAM 11160 B
sh test/run_host_tests.sh                      # 本套件 PASS；聚合仍停在既有 test_hexagon.c:63
```

同时复跑并通过：`run_straight_gray_steer_tests`（11502 项）、
`run_pose_turn_distance_tests`（四配置）、`run_pose_exit_search_tests`（16 组）、
`run_pose_node_authorization_tests`、`run_route_capacity_tests`、`run_timing_guard_tests`。

## 6. 边界与后续

- **未烧录、未实车复测**。0.748 是由现场一次差分实测反推的，不是量角器标定值；
  地面/胎压/电池电压变化会改变打滑增益。改完后应复测同一条 90° 行，并用
  `turn_exit[i].handoff_turn_rad` + 量角器重算一次（步骤写在 `motion_config.h` 注释里）。
- 外部仿真器 `stm32car_simulator` 的 `src/sim/config.ts` 仍是
  `ODOMETRY_HEADING_SCALE = 0.641`（该仓库有未提交改动，本轮未触碰）。
  C/TS 同名常量一致性检查会因此报差，需要单独同步并重建 `dist/`。
- 该系数同时影响位姿 x/y 的积分（`odometry.c` 用同一个 `dh`）。对枢轴（位移小）影响可忽略，
  对**滚动圆弧行**（`corner_arc_enabled=true`）影响更直接：`route.c` 的
  `arc_diff_cm_s = v·track/(2R)` 是几何差速，打滑会让实际曲率小于规划值。
  当前生产表所有圆弧行都是 `false`，本轮不动；将来启用圆弧行时应另做一轮标定，
  不要直接把 0.748 除进差速（滚动打滑与原地枢轴打滑不是同一个量）。
- 若估角仍偏，先怀疑 `WHEEL_TRACK_CM`（用户提供 14 cm，未实测）与
  `ODOMETRY_DISTANCE_SCALE`（无负载滚动实测），再动这个系数。
