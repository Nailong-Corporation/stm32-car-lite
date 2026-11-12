# issue #10：运行期 MPU6050 采样改成一次 15 字节连读（2026-11-12，dev 分支）

## 现象与根因

`src/mpu6050.c` 的 `mpu6050_update_sample()` 在**同一个 5 ms 控制周期**里做两次阻塞 I²C 事务：

```c
if (!runtime_read(imu, MPU_REG_INT_STATUS, burst, 1)) ...      /* 事务 1：状态位 */
...
if (!runtime_read(imu, MPU_REG_ACCEL_XOUT_H, sample, 14)) ...  /* 事务 2：载荷   */
```

运行期超时是 `MPU6050_I2C_TIMEOUT_MS = 2U`（`include/motion_config.h`），两次事务最坏
可占 **2×2 ms = 4 ms**，而 `CONTROL_PERIOD_MS = 5`；`timing_guard` 的预算是单周期 5 ms、
连续 2 周期超预算或单次 10 ms 即锁存 `LINE_STOP_FAULT`（永久停车，START 被
`REJECTED_FAULT` 拒绝，只能复位）。电机 PWM 干扰 I²C 时，任何一次事务重试都会把这个
周期推到超预算。

两个寄存器在 MPU6050 地址空间里相邻：`INT_STATUS = 0x3A`、`ACCEL_XOUT_H = 0x3B`，
寄存器地址自动递增（现有 14 字节连读本来就依赖这一点），因此一次 `0x3A` 起的
15 字节连读可以同时拿到 `DATA_RDY`、加速度 XYZ、温度、陀螺 XYZ。

## 修改

`src/mpu6050.c`

- 新增布局常量与编译期检查（越界读 `signed_word()` 编译器不会报错，必须自己守）：

  ```c
  #define MPU_BURST_ACCEL_OFFSET  (MPU_REG_ACCEL_XOUT_H - MPU_REG_INT_STATUS) /* 1 */
  #define MPU_BURST_GYRO_Z_OFFSET (MPU_REG_GYRO_ZOUT_H - MPU_REG_INT_STATUS)  /* 13 */
  #define MPU_RUNTIME_BURST_LEN   (MPU_BURST_GYRO_Z_OFFSET + 2U)              /* 15 */
  typedef char mpu_burst_layout_check[ (…==15 && …==1 && …==13) ? 1 : -1 ];
  ```

- 运行期只发一次 `runtime_read(MPU_REG_INT_STATUS, burst, 15)`；`burst[0] & 0x01` 判
  `DATA_RDY`，载荷 `burst[1..14]`。
  - `MPU6050_PITCH_STOP_ENABLED == 1`：加速度取 `burst[1..2]/[3..4]/[5..6]`，陀螺 Z 取
    `burst[13..14]`（原来是 `0x47` 两字节 + `0x3B` 十四字节两次事务）。
  - `MPU6050_PITCH_STOP_ENABLED == 0`：陀螺 Z 同样取 `burst[13..14]`，不再单独读 `0x47`。
- `signed_word()` 从 `#if MPU6050_PITCH_STOP_ENABLED` 块里提出来，供两个分支共用。
- **保留** 2 ms 运行期超时、`MPU6050_RUNTIME_READ_RETRIES` 有界重试（首帧 2 次尝试、
  故障链后续 1 次）、`raw == INT16_MIN/INT16_MAX`、角速度上限、`isfinite(rate/heading)`、
  俯仰保护、`STALE` 停摆升级等全部有效性检查与语义。
- 初始化路径（`0x3A` 状态、`0x47` 两字节、`0x3B` 十四字节重力基线）**未改**：那是电机
  待机、`MPU6050_INIT_I2C_TIMEOUT_MS = 25 ms` 的一次性流程，不占控制周期。

代价：`DATA_RDY` 未置位（`STALE`）时也把 14 字节载荷读回来丢弃，400 kHz 下约多
0.3 ms 总线占用；换来的是**每周期最多一次可能超时的事务**（最坏阻塞 4 ms → 2 ms）。

## 回归

`test/test_mpu6050.c` 的 fake I²C 层（issue 建议的第 3 点）

- `runtime_phase` 下断死 `reg == 0x3AU && count == 15U`：今后任何一次拆回多次读
  （1 字节状态、2 字节陀螺、14 字节载荷）都会直接断言失败。
- 新增 `update_one_burst()`：每次 `mpu6050_update()` 断言“本次恰好 1 次读事务”；
  末尾再断言 `runtime_read_transactions == update_calls`（事务数 == 周期数）与
  `imu.update_retry_count == 0`（本夹具无 I²C 失败，不该消耗重试）。
- fake 按新布局填 `burst[0]` 状态位、`burst[5] = 0x40`（`ACCEL_ZOUT_H` 1 g）、
  `burst[13..14]` 陀螺 Z。

`test/test_imu_sample_stability.c`（issue #9 夹具）同步为新事务模型：fake 只接受
`0x3AU`/15 字节，断言改为“有 DRDY 时 1 次事务”“`STALE` 仍只 1 次事务”“失败+同周期
重试 = 2 次事务”（原为 3 次，因为原来是两次读）。

## 验证结果

| 项目 | 结果 |
|---|---|
| `test_mpu6050.c`（默认俯仰=1，ASan/UBSan） | PASS，含每周期 1 次事务断言（`mpu6050.log`） |
| `test_mpu6050.c` 加 `-DMPU6050_PITCH_STOP_ENABLED=0` | PASS（`mpu6050.log`） |
| `run_imu_sample_stability_tests.sh`（俯仰 1/0 两构建） | 各 4 组全 PASS（`imu-sample-stability.log`） |
| `test_imu_heading.c`（编码器降级/连续转弯/俯仰门禁） | PASS（`imu-heading.log`） |
| `sh test/run_host_tests.sh` | 286 行 PASS 后仍停在**既有**红测 `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（`RESULT: PASS=14 FAIL=2`），该夹具不链接 `src/mpu6050.c`，本轮改不到它（`host-tests.log`） |
| `pio run` | SUCCESS，Flash **55936 B**（issue #9 后为 55988 B，−52 B）/ RAM **11224 B**（不变）（`pio-run.log`） |
| `git diff --check` | 通过 |

## 边界

- **未在真实硬件上测量事务耗时分布，未烧录、未实车复测。** 寄存器相邻性与地址自动
  递增是 MPU6050 的既有行为（现有 14 字节连读已依赖它），本轮没有新增硬件假设。
- 最坏阻塞从 4 ms 降到 2 ms 只覆盖“单次事务超时”；若 `task_duration_us` 仍报超预算，
  应按 `imu_retry_count` / `imu_fault_count` 判断是 I²C 重试还是别的阻塞源，不要放宽
  `timing_guard`。
- 只改运行期采样，不改变 `Mpu6050` 结构体布局；DAP 现场解释规则与 issue #9 一致。
- 外部仿真器不含 MPU6050 驱动，本轮未同步。
