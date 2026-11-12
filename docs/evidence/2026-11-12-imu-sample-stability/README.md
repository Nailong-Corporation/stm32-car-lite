# issue #9：无新样本不应永久降级编码器航向（2026-11-12，dev 分支）

## 现象与根因

`src/mpu6050.c` 旧实现把两种完全不同的事件都返回 `false`：

```c
if (!read_reg(imu, MPU_REG_INT_STATUS, &status, 1) || !(status & 0x01U))
    return false;
```

1. **本轮没有新样本**：MPU6050 1 kHz 采样、控制 200 Hz，`DATA_RDY` 相对控制周期的
   采样相位是随机的，偶尔尚未置位属于正常现象；
2. **数据不可信**：I²C 失败、角速度越界、非有限航向、俯仰保护。

`src/main.c` 把这个 `false` 直接当作 `imu_valid`，`src/line_follow.c` 对第一个
`imu_valid == false` 就永久锁定 `HEADING_ENCODER`。因此一次无害的相位抖动或单次 I²C
失败，就把整圈剩余路程交给精度更低的编码器估角（`ODOMETRY_HEADING_SCALE=0.748`）。

“首个无效航向永久锁定编码器”是用户 2026-10-30 明示授权的规则，本身不改；缺陷在于
**把“无更新”误判成“无效”**。

## 修改

- `include/mpu6050.h` / `src/mpu6050.c`
  - 新增 `Mpu6050Sample`：`OK / STALE / FAULT_I2C / FAULT_DATA`。
  - 新增 `mpu6050_update_sample()`；`mpu6050_update()` 保留为兼容包装（仅 `OK` 返回 true）。
  - `STALE` 时输出上一帧 `heading_rad`；连续 `MPU6050_STALE_TIMEOUT_MS=100` ms 没有任何
    新样本才升级为 `FAULT_DATA`（传感器停摆）。
  - 运行期 I²C 读取有界重试 `MPU6050_RUNTIME_READ_RETRIES=1`：只在“故障链第一帧”重试，
    持续超时退化为每周期一次 2 ms 尝试，不在 5 ms 控制周期上叠加阻塞。
  - 诊断计数：`update_ok/stale/fault/retry_count`、`update_fail_streak`。
- `include/line_follow.h` / `src/line_follow.c`
  - 新增 `HeadingSample` 与 `line_follow_update_heading_sample()`；旧 bool 接口保留，
    `false` 等价于 `FAULT_DATA`（沿用既有“首个无效航向立即降级”语义，105 处旧夹具不变）。
  - `STALE` 保持 IMU、继续沿用上一帧航向；`FAULT_I2C` 须连续
    `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级（`HEADING_FALLBACK_I2C`）；`FAULT_DATA`
    仍立即降级。`STALE` 不计失败也不清零失败链，避免“失败/无样本”交替时永不确认。
  - 无可用上一帧航向时（如初始化失败后的第一帧）立即降级，保持旧行为。
  - 新增字段 `imu_sample_state / imu_fault_streak / imu_heading_last_rad / imu_heading_last_valid`。
- `src/main.c`：改用 `mpu6050_update_sample()`；`imu_ready` 仍只在拿到新样本时为 true；
  显式映射到 `HeadingSample`，并发布新增诊断。
- `include/motion_config.h`：`MPU6050_RUNTIME_READ_RETRIES`、`MPU6050_HEADING_FAULT_FRAMES`、
  `MPU6050_STALE_TIMEOUT_MS`。

## 验证

- 新增 `test/test_imu_sample_stability.c` + `test/run_imu_sample_stability_tests.sh`
  （已接入 `test/run_host_tests.sh`，放在既有红测之前），ASan/UBSan，
  `MPU6050_PITCH_STOP_ENABLED` 两种构建各 4 组断言全 PASS：
  - DATA_RDY 单帧缺失 → `STALE`，航向保持，控制器仍 `HEADING_IMU`；
  - 单次 I²C 失败 → 同周期重试恢复为 `OK`，无故障帧；
  - 持续 I²C 失败 → 首帧 2 次尝试、后续 1 次；控制器连续 3 帧才降级（reason=I2C）；
  - 失败/无样本交替 → 仍能累计到降级；
  - INT16 极值、越界角速度、NaN 航向 → 立即降级（reason=DATA）；
  - 连续无新样本超过 100 ms → 升级为数据失效；
  - 降级后不自动恢复。
- 回归：`test_mpu6050.c`、`test_imu_heading.c`、`run_straight_gray_steer_tests.sh`
  （11486 项）、`run_encoder_heading_scale_tests.sh`（18103 项）、
  `run_pose_turn_distance_tests.sh`（4×3794 项）全 PASS。
- `sh test/run_host_tests.sh`：新增套件两配置 PASS 后，仍停在**既有**红测
  `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（改前源码同样失败），
  不能宣称完整主机套件全绿。
- `pio run` SUCCESS：Flash 55988 B / RAM 11224 B（RAM +44 B，来自新增诊断/状态字段）。
  `git diff --check` 通过。

## 边界

- **未烧录、未实车复测**；本轮只做主机构建与逻辑回归。
- 重试次数与降级帧数（1 次 / 3 帧 / 100 ms）是未实车标定的初值；若现场仍有
  `HEADING_FALLBACK_I2C`，先看 `imu_fault_count`、`imu_retry_count` 与 `task_duration_us`
  再决定是否调整，不要回退成“无新样本即降级”。
- `Mpu6050` / `LineFollow` / `ControlDiagnostics` 均新增字段；DAP 解释旧现场必须使用
  读取时 ELF。
- 外部仿真器不包含 MPU6050 驱动与 tri-state 采样，本轮未同步。
