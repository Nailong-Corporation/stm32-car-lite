# 2026-11-12 R25（y40 西行空心电阻）：宽线不算歧义，出口搜索不再溢出停车

## 现场（只读 DAP，未复位/未烧录/未写变量）

- 左转进入 y40 行后“立即停车”：`LINE_STOP_ROUTE / ROUTE_FAILURE_EXIT_RECAPTURE`，
  `route_index=10`（下一行 145 cm = 过 R25 的西行行）、`route_progress=39.49`（行末 35）、
  `observation kind=GRAY_AMBIGUOUS`、`line_mask=0x7F`、`white_count=7`、`region_count=1`、
  `selected_mask=0`、`reliable_age=3075 ms`。
- 电阻的空心外框压在 8 路杆下就是一整条 5~7 路宽线：`route_is_narrow_line()` 为假，
  出口搜索认不出“窄线出口”，12 cm/1200 ms 耗尽 → EXIT_RECAPTURE。

## 本轮真正的 bug（上一次修复无效的原因）

第一次“宽线延长”写成 `p->capture_line_ms += COMPONENT_CROSS_MS;`
（同时把 `capture_line_cm` 也加了一段）。于是 `now < capture_line_ms`，
无符号相减 `(uint32_t)(now - capture_line_ms)` 溢出成巨大值 → **一看到电阻立刻判超时**，
比原来更快停车。现场“问题依旧/立即停车”正是这个。

## 固件改法

- `src/route.c: update_turn_exit_search()`：改为放宽**上限**而不是移动基准：
  `limit_ms = JUNCTION_EXIT_SEARCH_TIMEOUT_MS + (components? COMPONENT_CROSS_MS : 0)`，
  `limit_cm` 同理（+`COMPONENT_CROSS_MAX_CM`），一次性标记 `exit_component_extension_used`。
- 同一函数：`component_exit` —— 宽线/空心图形（`gray_is_component_pattern()`）且航向与
  出口轴对齐（≤`SHORT_LINK_MAX_HEADING_RAD`）时，按“出口已过”交棒进入 CLEARING，
  由巡线的元件穿越窗口继续走；**仅对该行（下一行 145 cm）生效**，Q13/Q22 的短连接
  现场回放判据不变。
- `src/route.c: enter_clear()` 的短连接枢轴提前量：进入 145 cm 行的那一弯再提前
  `SHORT_LINK_TURN_EARLY_CM=1.0f`（用户要求“提前 1 厘米”），其它短连接不变。

## 验证

- `pio run` SUCCESS：Flash **56832 B** / RAM 11260 B。
- 新增 `test/test_r25_wide_exit.c` + `run_r25_wide_exit_tests.sh`（已入 `run_host_tests.sh`）：
  宽线 0x7F + 航向对齐 → 进入 CLEARING；航向偏 0.6 rad → 仍留在出口搜索（不交棒）。
- 回归 PASS：`run_short_link_edge`(14)、`run_short_link_exit_capture`(12)、
  `run_two_turn_short_link`(10)、`run_q16_pivot_center`(10)、`run_dashed_hold`(269)。

## 边界

未烧录、未实车复测。宽线交棒只覆盖“下一行 145 cm（过 R25）”这一行；若其它行的
元件也压在出口杆下需要同样处理，应把规则推广到“任意元件图案 + 航向对齐”，
但必须先确认不会把真实窄线出口放过早。放宽上限是 1000 ms / 20 cm 一次性，
持续图形仍会停车。
