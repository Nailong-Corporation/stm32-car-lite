/* 对比 IMU 和编码器降级模式下的转弯交接角。 */
#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#if !MPU6050_ENABLED
#error "This regression feeds a synthetic IMU heading; build with -DMPU6050_ENABLED=1"
#endif

/* 轮差到实际转角的模型增益。 */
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
        { 50.0f, 2, CUSTOM_TURN, 50, 20.0f, right_turn ? 90.0f : -90.0f, false, 0.0f },
        { 40.0f, 3, STOP, 50, 20.0f, 0.0f, false, 0.0f },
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
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * counts_left);          \
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * counts_right);       \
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
        /* IMU 允许在出口角度容差内交接。 */
        CHECK(fabsf(imu_angle - (target - CORNER_ARC_EXIT_TOL_RAD * 2.0f)) <=
              3.0f * 0.0174532925f);
        /* 编码器降级分支必须交棒在同一个车体角度：不允许再出现
         * “有时 90°、有时 105°”的两条轨迹。 */
        CHECK(fabsf(imu_angle - enc_angle) <= 4.0f * 0.0174532925f);
        /* 交接时不得超过目标转角。 */
        CHECK(enc_angle < target);
        /* 与转向符号无关：车体角度与命令方向同号。 */
        CHECK(imu.physical_rad * (right ? 1.0f : -1.0f) > 0.0f);
        CHECK(enc.physical_rad * (right ? 1.0f : -1.0f) > 0.0f);
    }
    /* 编码器估角系数应与模型增益一致。 */
    printf("ODOMETRY_HEADING_SCALE=%.3f field slip gain=%.3f\n",
           (double)ODOMETRY_HEADING_SCALE, (double)FIELD_SLIP_GAIN);
    CHECK(fabsf(ODOMETRY_HEADING_SCALE - FIELD_SLIP_GAIN) <= FIELD_SLIP_TOLERANCE);
    printf("PASS: encoder-fallback pivot matches the IMU pivot at 90 deg (%u checks)\n", checks);
    return 0;
}
