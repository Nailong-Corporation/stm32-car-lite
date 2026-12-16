"""复算 finals_dynamics.h 的关扇现场模型。运行 python3 test/calibrate_finals_field.py [ram.bin]

2026-12-16 06:39 DAP，读取时 ELF SHA256
e3577f9a3dbcf2e8141e9d59388b767b98c0fe60d295776f0003f4ac59165336
Flash SHA256 2155bad617036b360ca0dbef5e164b5a46a5244869dbcb53e4eba1af3cb21bd4
Flash 与读取时 ELF 不一致。依 ELF 的 follow.turn_trace 布局提取，
时间、目标与阶段吻合。仅保留复算用的 ms、相对转角、左/右滤波轮速、
右轮目标。传入原 RAM 时逐项核对。弧尾 [30] 和枢轴 [31] 之间不插值。
每段留出末尾减速样本，不是独立实车圈。仅辨识轮差到陀螺的等效动态，
无法分离滑移、轮速滤波、陀螺延迟或标定真实地面位移。启扇、其他
速度与路段均未经验证。零目标拟合另假设内轮 PWM 为零，未记录 PWM。
"""
import hashlib
import math
import struct
import sys
from pathlib import Path

RAM_SHA256 = "c44188f25d6321a447c1a1f0f7107e41155af3a4d459d86b877b157d0216a318"
TRACE = [
    (28857, 0.53243351, 158.531967, 56.1475601, 61.9647636),
    (28877, 0.628846169, 151.043228, 63.178154, 62.5397034),
    (28897, 0.723022461, 149.343338, 63.5247498, 63.3777657),
    (28917, 0.814581871, 155.107483, 58.992527, 64.2700195),
    (28937, 0.908273697, 155.355652, 55.4941101, 64.898735),
    (28957, 1.00086784, 149.164856, 66.1534195, 65.8434753),
    (28977, 1.09136772, 142.072678, 65.6322632, 66.5671692),
    (28997, 1.17613506, 146.453369, 64.390564, 70.8491364),
    (29017, 1.25590611, 141.21373, 71.9549866, 78.2193298),
    (29037, 1.33012009, 131.854385, 75.5889359, 87.0019226),
    (29057, 1.39405918, 118.534065, 84.9180603, 90.6107101),
    (29077, 1.44706821, 108.483337, 90.3983078, 94.7257462),
    (29097, 1.49223518, 101.690331, 94.3919983, 99.8587494),
    (29117, 1.52698994, 98.9412231, 94.2583542, 106),
    (29625, -0.0072851181, 84.2191467, 79.2956619, 84.9125824),
    (29645, -0.00307369232, 92.3228455, 62.5898628, 0),
    (29665, 0.019493103, 88.1429749, 33.0303764, 0),
    (29685, 0.0578632355, 88.6114807, 13.5458727, 0),
    (29705, 0.111927986, 89.1210632, 5.84101772, 0),
    (29725, 0.178152084, 88.8803711, 5.7022543, 0),
    (29745, 0.252356529, 85.7136459, 4.70614719, 0),
    (29765, 0.333687782, 85.4931946, 1.61488485, 0),
    (29785, 0.42115593, 85.7047195, 0.731509864, 0),
    (29805, 0.514668465, 84.5915298, 0.177937821, 0),
    (29825, 0.611310005, 86.1199036, 0.617755651, 0),
    (29845, 0.710870743, 84.6284866, 0.0918633342, 0),
    (29865, 0.814493179, 83.6764603, 0.0856568962, 0),
    (29885, 0.918806076, 73.1795578, -0.00443178834, 0),
    (29905, 1.01188183, 53.1163292, 7.90118313, 34.8128166),
    (29925, 1.07249737, 33.0564423, 32.8738937, 60.1201553),
    (29945, 1.09526253, 21.4936428, 39.7624321, 56.3406754),
    (29965, 1.09270382, 19.3004646, 38.3981628, 48.7150612),
]


def verify_ram(path):
    ram = Path(path).read_bytes()
    assert hashlib.sha256(ram).hexdigest() == RAM_SHA256
    rows = sorted(struct.unpack_from("<I7f", ram, 0x1108 + 40 * i) for i in range(32))
    for row, expected in zip(rows, TRACE):
        for i, value in zip((0, 2, 6, 7, 5), expected):
            assert math.isclose(row[i], value, rel_tol=1e-8)


def mse(errors):
    return sum(e * e for e in errors) / len(errors)


def replay(rows, omega, slow, fast, tau):
    # 20 ms 分段均值输入时，一阶响应的解析积分。tau=0 为原 SCALED。
    angle = rows[0][1]
    errors = [0.]
    for prev, cur in zip(rows, rows[1:]):
        dt = (cur[0] - prev[0]) / 1000
        assert dt == .020
        left = (prev[2] + cur[2]) / 2
        right = (prev[3] + cur[3]) / 2
        fraction = min(1, max(0, (abs(left + right) / 2 - 42.5) / (106 - 42.5)))
        target = (slow + fraction * (fast - slow)) * (left - right) / 12
        dw = (target - omega) * (1 - math.exp(-dt / tau)) if tau else 0
        angle += target * dt - dw * tau
        omega += dw
        errors.append(angle - cur[1])
    return errors


def coast(rows, cap, tau):
    assert all(r[4] == 0 for r in rows)
    speed = rows[0][3]
    errors = []
    for row in rows[1:]:
        for _ in range(10):
            speed -= min(cap * .002, speed * (1 - math.exp(-.002 / tau)))
        errors.append(speed - row[3])
    return errors


def fit():
    # 弧段起始角速度取首个差分，枢轴由直行进入。两段等权。
    pivot = TRACE[14:]
    runs = [("arc", TRACE[1:14], (TRACE[1][1] - TRACE[0][1]) / .02, 9),
            ("pivot", pivot, 0, 13)]

    def objective(params):
        return sum(mse(replay(rows[:n], w, *params)) for _, rows, w, n in runs)

    grid = ((s / 100, f / 100, t / 1000) for s in range(50, 91)
            for f in range(50, 81) for t in range(10, 81, 5))
    params = min(grid, key=objective)
    print("yaw slow, fast, tau(s)", params)
    assert params == (.68, .60, .035)
    for name, rows, w, n in runs:
        for model, p in [("SCALED", (.748, .748, 0)), ("FIELD", params)]:
            errors = replay(rows, w, *p)
            print(f"{name} {model} held-out {rows[n][0]}..{rows[-1][0]} ms "
                  f"RMSE={math.sqrt(mse(errors[n:])):.5f} rad")
    grid = ((c, t / 1000) for c in range(500, 2401, 10) for t in range(5, 61))
    brake = min(grid, key=lambda p: mse(coast(pivot[1:7], *p)))
    print("inside wheel cap(cm/s²), tau(s)", brake)
    assert brake == (1550, .026)
    for model, p in [("original", (700, .045)), ("FIELD", brake)]:
        errors = coast(pivot[1:13], *p)
        print(f"{model} held-out {pivot[7][0]}..{pivot[12][0]} ms "
              f"RMSE={math.sqrt(mse(errors[5:])):.3f} cm/s")


if __name__ == "__main__":
    if len(sys.argv) > 1:
        verify_ram(sys.argv[1])
    fit()
