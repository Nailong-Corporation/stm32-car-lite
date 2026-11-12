# 2026-11-12 Q16/Q18 三极管角点：枢轴按“确认点”定位（实车迭代）

## 现场（只读 DAP，未复位/未烧录/未写变量）

- 方案 9（片上表 215/95/45/65 与手工后缀逐项一致）。两次停在 `index=5`（245 cm 顶边西行至 Q22），
  `LINE_STOP_ROUTE / ROUTE_FAILURE_EXIT_RECAPTURE`；最后一次 12 cm 出口搜索里 `raw=0xFF`
  （8 路全黑，无目标线），`reliable_age≈2.5 s`。
- 现场读数：`origin_cm=490.92`（表内该行角点 490，差 +0.9）、`entry_cm=734.05`
  （= origin+250−7）、`turn_approach_origin=710.57`、`turn_approach_cm=23.35`。
  即尾部几何是对的，但**从确认点到起转走了 23.35 cm**；按探头几何应为
  24(前伸)+3.85(半跨)−7(半个轮距)−4(V 臂) ≈ **16.85 cm**，多了约 6.5 cm，
  枢轴中心因此越过三极管中心，出弯与 x=95 平行偏开，探头始终压不到线（照片 IMG_1122）。
- 反推上一行（Q16）：`origin5 = pivot_start4 + ≈2.3` → Q16 枢轴起点 ≈488.6，
  比表内 `corner−7 = 483` 晚约 5.6 cm —— 与“严重超过路口”一致。

## 迭代中否掉的两个改法（用户实车反馈）

1. **三极管行统一提前 6 cm**：Q16/Q22 变好，但 **Q18 变成提前转**。固定提前量只会
   把误差从一行搬到另一行。
2. **把普通 90° 行的出口投影也扣进原点**（origin 改成角点语义）：Q16/Q22 变好，但
   **R19 处提前左转**。原点同时供“段距门禁”使用，原点整体前移把行内装饰件 R19
   拉进门禁窗口（`d + 27.85 − origin ≥ 65`）。

## 最终改法（固件）

`src/route.c: close_corner_approach_cm()`：三极管角点行（表内 45/245 cm 且第 9 列
= `TURN_TRANSISTOR_STRAIGHT_CM`，`include/motion_config.h: transistor_lead_row()`）
的枢轴改为**从确认点起算**：

```
pivot = min( corner − track/2 , d_confirm + TRANSISTOR_NODE_APPROACH_MAX_CM − TRANSISTOR_PIVOT_LEAD_CM )
```

- `TRANSISTOR_NODE_APPROACH_MAX_CM = 16.85 cm`（24 + 3.85 − 7 − 4），
  `TRANSISTOR_PIVOT_LEAD_CM = 0`（保留微调量）。
- 累积里程只作“上限”：确认点晚于几何起转点时仍立即起转（下一帧钳到 0）。
- **不动段距门禁/原点语义**，所以 R19 不会被提前授权；Q18（确认点约 24 cm 外，
  node 值 = corner−7.15）几乎不变；只有确认点偏早（现场 30 cm，累积里程漂移造成）
  的行被拉回几何值。

## 验证

- `pio run` SUCCESS，Flash 56212 B / RAM 11260 B。
- PASS：`run_q16_pivot_center_tests.sh`(10/10，确认点 14/20/25/30 cm 四种)、
  `run_transistor_corner_origin_tests.sh`(6/6)、`run_r17_turn_origin_tests.sh`(6/6)、
  `run_close_resistor_corner_tests.sh`(384)、`run_scheme9_start_tests.sh`(20)、
  `run_pose_turn_distance_tests.sh`(3794)。
- **未全绿**：`run_q22_turn_origin_tests.sh` 4/6。剩余失败是该夹具的**合成出口通道**
  按旧枢轴点标定（`|position| ≤ 3` 的偏边门限），枢轴提前后通道偏移 4 cm；属夹具
  模型待同步，不是枢轴落点/门禁断言失败。

## 边界

未烧录、未实车复测。`16.85 cm` 由探头几何与 V 臂 4 cm 推得，若实车仍偏，
只调 `-DTRANSISTOR_PIVOT_LEAD_CM=`（正=更早），**不要**再改原点/门禁语义，
否则会重现将 R19（或其他行内装饰件）当路口的旧问题。
