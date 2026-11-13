# test/ 目录说明

这里**不是** PlatformIO Test Runner 目录（没有 `unity` 依赖、`pio test` 不会跑这些用例）。
全部用例是脚本 + 独立 C 程序，由 `run_host_tests.sh` 直接调用 `cc` 编译并运行，
开启 `-Werror -pedantic` 与 ASan/UBSan。

```sh
sh test/run_host_tests.sh        # 聚合入口
sh test/run_r25_wide_exit_tests.sh   # 单个定向脚本
```

## 布局

| 路径 | 内容 |
|---|---|
| `run_host_tests.sh` | 聚合入口；按改动顺序调用所有已接入的定向脚本与 C 用例 |
| `run_*_tests.sh` | 定向脚本；多数接受 `--before` 用回退快照对照旧行为 |
| `test_*.c` | 独立用例，直接 `#include` 生产源码文件，不链 PlatformIO |
| `fakes/` | HAL / I2C 假件（`stm32f1xx_hal.h`、`stm32f1xx_hal_i2c.h` 等） |
| `fixtures/` | 小而稳定的回放输入（例如 `component-stop-trace.csv`） |
| `sync_new_track_routes.py` | 路径表生成器；**当前不要运行**，会覆盖手工实车标定 |
| `new_track_routes.json` | 图纸几何权威数据（生成器输入） |

## 约定

- 用例直接编译 `src/*.c`（而不是链接库），所以改固件源码必然影响测试；这是故意的。
- 新行为的断言要**先证明旧代码失败**：保留回退源码在 `docs/evidence/<date>-<slug>/`，
  用 `--before` 跑一遍并把两次输出都记进证据目录。
- 已知长期红测（见 `AGENTS.md` §0）：`run_pose_clear_anchor_tests.sh`、
  `run_q22_turn_origin_tests.sh`、`run_hexagon_entry_tests.sh`。
- 需要显式开关的：`ROUTE_NEW_ALGO_TESTS=1`、`ROUTE_GENERATOR_CHECK=1`、
  `ROUTE_OLD_ENCODER_TESTS=1`，以及未接入聚合入口的 `run_pending_rewrite_tests.sh`
  （夹具早于当前语义，失败属已知文档欠账）。
