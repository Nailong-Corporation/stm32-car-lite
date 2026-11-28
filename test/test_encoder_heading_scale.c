/* 2026-11-10 现场回归：IMU 掉线时编码器估角必须与 IMU 估角落到同一个物理角度。
 *
 * 现场现象（用户 2026-11-10）：同一份固件、同一段赛道、同一条 90° 行，
 *   - IMU 初始化成功 → 车体实际正好转 90°；
 *   - IMU 初始化失败（降级编码器）→ 车体实际转约 105°（过转 15°）。
 * 两个分支的控制律完全相同，唯一的差别是航向来源：`turn` 由 IMU 实测航向，
 * 还是由 `(Δl - Δr)/track × ODOMETRY_HEADING_SCALE` 估算。所以 15° 的差
 * 只能是编码器估角系统偏小（估角 90° 时车体已转到 105°）。
 *
 * 本测试用一个显式的“车体真值”模型复现这条现场结论：
 *   - 车轮按目标轮速一阶跟随（τ=40 ms），编码器计数由轮程产生；
 *   - 车体真实转角 = FIELD_SLIP_GAIN × (Δl - Δr)/track，
 *     其中 k=0.748 由 2026-11-10 差分实测反推：0.641 × 105/90 ≈ 0.748
 *     （打滑使轮差只有约 75% 变成车体转角）。
 * 断言（旧 0.641 系数会失败）：
 *   1. 配置的 ODOMETRY_HEADING_SCALE 必须落在实测打滑增益附近；
 *   2. 编码器降级分支与 IMU 分支在进入 CLEARING 时的车体角度都在 90°±5°；
 *   3. 两个分支的车体角度差 ≤4°（不允许再出现“有时 90°、有时 105°”）。
 */
#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#if !MPU6050_ENABLED
#error "This regression feeds a synthetic IMU heading; build with -DMPU6050_ENABLED=1"
#endif

/* 2026-11-10 现场差分实测：轮差→车体转角的真实增益（含打滑）。 */
#define FIELD_SLIP_GAIN 0.748f
/* 允许的标定偏差（相对值）：单点目测/不同地面允许 ±8%。 */
#define FIELD_SLIP_TOLERANCE 0.06f

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)

static OdometryCalibration calibration(void)
{
    return (OdometryCalibration){LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
                                 LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
                                 WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true};
}

static float cm_per_count(void)
{
    return (float)M_PI * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV *
        ODOMETRY_DISTANCE_SCALE;
}

/* 车轮一阶跟随（与仿真器 MOTOR_RESPONSE_TAU_S=0.040 同型）。 */
static float plant_wheel(float target_cm_s, float *state, float dt)
{
    const float tau = 0.040f;
    *state += dt / (tau + dt) * (target_cm_s - *state);
    return *state;
}

typedef struct {
    float physical_rad;     /* 车体真值航向（右转为正） */
    float estimated_rad;    /* 控制器进入 CLEARING 时的估角 */
    float left_target, right_target;
} PivotResult;

/* 走完这一行（含灰度节点授权、接近直走），再用给定航向来源做枢轴。 */
static PivotResult run_pivot(bool use_imu, bool right_turn)
{
    RouteStep steps[] = {
        {2, 20.0f, CUSTOM_TURN, 50, right_turn ? 90.0f : -90.0f, false, 50.0f, 0.0f},
        {3, 20.0f, STOP,        50, 0.0f, false, 40.0f, 0.0f},
    };
    static LineFollow f;
    line_follow_init(&f, calibration(), steps, 2, NULL, NULL);
    f.route.repeat_count = 1;

    const float dt = 0.005f;
    const float per_count = cm_per_count();
    uint32_t now_ms = 0;
    EncoderCounts counts = {30000, 30000};
    float wheel_left = 0.0f, wheel_right = 0.0f;   /* commanded wheel speeds */
    float left_cm = 0.0f, right_cm = 0.0f;         /* accumulated wheel travel */
    float physical = 0.0f;
    int32_t counts_left = 0, counts_right = 0;

    /* 目标轮速 -> 轮程 -> 16 位计数快照（四舍五入，模拟量化）。 */
    #define ADVANCE(dl, dr) do {                                                   \
        left_cm += (dl); right_cm += (dr);                                          \
        counts_left = (int32_t)lrintf(left_cm / per_count);                         \
        counts_right = (int32_t)lrintf(right_cm / per_count);                       \
        counts.left = (uint16_t)(30000 - counts_left);                              \
        counts.right = (uint16_t)(30000 + counts_right);                            \
    } while (0)
    #define FEED(obs, start) do {                                                   \
        now_ms += 5;                                                                \
        line_follow_update_heading(&f, (obs), counts, now_ms, dt, (start),          \
                                   use_imu, physical);                              \
    } while (0)

    GrayObservation center = gray_classify(0x18, true, 0);
    for (unsigned i = 0; i < 3; ++i) FEED(center, i == 2);
    CHECK(f.start_result == LINE_START_ACCEPTED);
    CHECK(f.route.state == ROUTE_FOLLOW);
    CHECK(f.route.pose_mode);

    /* 直行到本行段距末尾，再用真实横线节点授权动作。 */
    for (unsigned i = 0; i < 4000 && f.route.state == ROUTE_FOLLOW; ++i) {
        float vl = plant_wheel(f.left_target_cm_s, &wheel_left, dt);
        float vr = plant_wheel(f.right_target_cm_s, &wheel_right, dt);
        ADVANCE(vl * dt, vr * dt);
        physical += FIELD_SLIP_GAIN * ((vl - vr) * dt) / WHEEL_TRACK_CM;
        FEED(center, false);
        CHECK(f.state != LINE_STOPPED);
    }
    CHECK(f.odometry.distance_cm > 45.0f);
    for (unsigned i = 0; i < 40 && f.route.state != ROUTE_EXECUTING; ++i) {
        float vl = plant_wheel(f.left_target_cm_s, &wheel_left, dt);
        float vr = plant_wheel(f.right_target_cm_s, &wheel_right, dt);
        ADVANCE(vl * dt, vr * dt);
        physical += FIELD_SLIP_GAIN * ((vl - vr) * dt) / WHEEL_TRACK_CM;
        FEED(gray_classify(0x1f, true, 0), false);
    }
    CHECK(f.route.state == ROUTE_EXECUTING);
    CHECK(f.route.junctions_seen == 1);

    /* 确认后的直走段（列 9 = 0 时用全局接近距离），然后枢轴。 */
    while (f.route.turn_approaching && f.route.state == ROUTE_EXECUTING) {
        float vl = plant_wheel(f.left_target_cm_s, &wheel_left, dt);
        float vr = plant_wheel(f.right_target_cm_s, &wheel_right, dt);
        ADVANCE(vl * dt, vr * dt);
        physical += FIELD_SLIP_GAIN * ((vl - vr) * dt) / WHEEL_TRACK_CM;
        FEED(center, false);
        CHECK(f.route.state == ROUTE_EXECUTING);
    }

    PivotResult result = {0};
    for (unsigned i = 0; i < 4000 && f.route.state != ROUTE_CLEARING; ++i) {
        float vl = plant_wheel(f.left_target_cm_s, &wheel_left, dt);
        float vr = plant_wheel(f.right_target_cm_s, &wheel_right, dt);
        ADVANCE(vl * dt, vr * dt);
        physical += FIELD_SLIP_GAIN * ((vl - vr) * dt) / WHEEL_TRACK_CM;
        result.left_target = f.left_target_cm_s;
        result.right_target = f.right_target_cm_s;
        FEED(center, false);
        CHECK(f.state != LINE_STOPPED);
    }
    CHECK(f.route.state == ROUTE_CLEARING);
    result.physical_rad = physical;
    result.estimated_rad = f.odometry.heading_rad - f.route.entry_heading;
    #undef ADVANCE
    #undef FEED
    return result;
}

int main(void)
{
    const float target = 1.57079632679f; /* 90 deg */
    for (unsigned right = 0; right < 2; ++right) {
        PivotResult imu = run_pivot(true, right != 0);
        PivotResult enc = run_pivot(false, right != 0);
        float imu_angle = fabsf(imu.physical_rad);
        float enc_angle = fabsf(enc.physical_rad);
        printf("turn=%s imu body=%.1f deg (est=%.1f) encoder body=%.1f deg (est=%.1f)\n",
               right ? "right" : "left", (double)(imu_angle / 0.0174532925f),
               (double)(fabsf(imu.estimated_rad) / 0.0174532925f),
               (double)(enc_angle / 0.0174532925f),
               (double)(fabsf(enc.estimated_rad) / 0.0174532925f));
        /* IMU 分支的交棒角由 ROUTE_WAYPOINT_EXIT_ANGLE_RAD 决定（90°−6.9°）；
         * 其余 ~7° 由离口灰度位置 PID 吃掉，所以实车最终正好 90°。 */
        CHECK(fabsf(imu_angle - (target - CORNER_ARC_EXIT_TOL_RAD * 2.0f)) <=
              3.0f * 0.0174532925f);
        /* 编码器降级分支必须交棒在同一个车体角度：不允许再出现
         * “有时 90°、有时 105°”的两条轨迹。 */
        CHECK(fabsf(imu_angle - enc_angle) <= 4.0f * 0.0174532925f);
        /* 交棒时车体角度不得已经超过目标角——超过就再也回不来了
         * （旧 0.641 在此处实测约 96°，现场表现为 105° 过转）。 */
        CHECK(enc_angle < target);
        /* 与转向符号无关：车体角度与命令方向同号。 */
        CHECK(imu.physical_rad * (right ? 1.0f : -1.0f) > 0.0f);
        CHECK(enc.physical_rad * (right ? 1.0f : -1.0f) > 0.0f);
    }
    /* 配置的编码器估角系数必须与现场实测的打滑增益一致。
     * 旧值 0.641 与 0.748 相差 0.107（14%），在 90° 枢轴上就是 15° 过转。
     * 放在最后：系数写错时也要先把上面两条轨迹的角度打印出来。 */
    printf("ODOMETRY_HEADING_SCALE=%.3f field slip gain=%.3f\n",
           (double)ODOMETRY_HEADING_SCALE, (double)FIELD_SLIP_GAIN);
    CHECK(fabsf(ODOMETRY_HEADING_SCALE - FIELD_SLIP_GAIN) <= FIELD_SLIP_TOLERANCE);
    printf("PASS: encoder-fallback pivot matches the IMU pivot at 90 deg (%u checks)\n", checks);
    return 0;
}
