/* 2026-11-08 现场回归：位姿导航的直行段必须用灰度位置 PID 纠偏。
 *
 * 旧实现把“位姿线段”当作控制对象，灰度只以 POSE_GRAY_TRIM=25% 的权重微调横偏，
 * 于是 position=3（约 2.2 cm 偏线）只产生约 0.16 cm/s 的轮速半差——等于不纠偏；
 * 位姿一旦漂移，gray_plausible() 还会把可见窄线判成“不可信”，车按航向直行直到丢线
 * （现场：route_index=0、pose_cross≈-16.5 cm、mask=0x04、state_before_stop=GAP_HOLD）。
 *
 * 本测试锁三件事：
 *  1. 直行段可见窄线的轮速半差由位置 PID 决定（>=3 cm/s），方向随 position 符号；
 *  2. 位姿横偏已经很大（> ROUTE_WAYPOINT_GATE_CM）时，可见窄线仍被采信并纠偏
 *     （位姿漂移不能否决真线；位姿仍在线段上时保留否决权，见 gray_plausible）；
 *  3. 只有灰度不可用（完全丢线）时才回到位姿/航向保持。
 */
#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#if !MPU6050_ENABLED
#error "This regression feeds a synthetic IMU heading; build with -DMPU6050_ENABLED=1"
#endif

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)

static OdometryCalibration calibration(void)
{
    return (OdometryCalibration){LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
                                 1560, 1560, WHEEL_TRACK_CM, -1, 1, true};
}
static const RouteStep route_steps[] = {
    {4, 28.0f, CUSTOM_TURN, 160, 90.0f, false, 1000.0f, 0.0f},
    {1, 28.0f, STOP,         60,  0.0f, false, 105.0f, 0.0f},
};
static LineFollow follow;
static uint32_t now_ms;
static EncoderCounts counts;
static float imu_heading;

static void feed(GrayObservation obs, bool start, float left_delta_cm, float right_delta_cm)
{
    /* counts are wheel encoder ticks; convert a desired axle travel to ticks via
     * the production cm/count so a synthetic heading integrates real distances. */
    float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM / 1560.0f * ODOMETRY_DISTANCE_SCALE;
    int left = (int)(left_delta_cm / cm_per_count);
    int right = (int)(right_delta_cm / cm_per_count);
    counts.left = (uint16_t)(counts.left - left);
    counts.right = (uint16_t)(counts.right + right);
    now_ms += 5;
    line_follow_update_heading(&follow, obs, counts, now_ms, 0.005f, start, true, imu_heading);
}
static void start_driving(void)
{
    line_follow_init(&follow, calibration(), route_steps, 2, NULL, NULL);
    follow.route.repeat_count = 1;
    counts = (EncoderCounts){30000, 30000};
    imu_heading = 0.0f;
    now_ms = 0;
    GrayObservation center = gray_classify(0x18, true, 0);
    CHECK(center.kind == GRAY_VALID && fabsf(center.position) < 0.01f);
    for (unsigned i = 0; i < 3; ++i) feed(center, i == 2, 0.0f, 0.0f);
    CHECK(follow.state == LINE_TRACKING);
    CHECK(follow.route.state == ROUTE_FOLLOW);
    CHECK(follow.route.pose_mode);
    /* Drive at low speed for longer than the 1 s start envelope (and the
     * jerk-limited braking envelope) so the wheel targets sit at row cruise
     * before anything is measured. */
    for (unsigned i = 0; i < 320; ++i) feed(center, false, 0.1f, 0.1f);
    /* Let feedback and the governed acceleration ramp settle at row cruise
     * before measuring steady steering. The long row avoids a junction handoff. */
    for (unsigned i = 0; i < 200; ++i) feed(center, false, 0.9f, 0.9f);
    CHECK(fmaxf(follow.left_target_cm_s, follow.right_target_cm_s) > 150.0f);
    CHECK(fminf(follow.odometry.left_speed_cm_s, follow.odometry.right_speed_cm_s) > 150.0f);
}
static float differential(void)
{
    return follow.left_target_cm_s - follow.right_target_cm_s;
}

static void test_user_row_requires_grey_junction(void)
{
    for(unsigned arc=0;arc<2;++arc) {
        RouteStep steps[]={{2,20,CUSTOM_TURN,50,90,arc!=0,50,0},
                           {3,20,STOP,50,90,false,40,0}};
        line_follow_init(&follow,calibration(),steps,2,NULL,NULL);
        follow.route.repeat_count=1;
        counts=(EncoderCounts){30000,30000};imu_heading=0;now_ms=0;
        GrayObservation center=gray_classify(0x18,true,0);
        for(unsigned i=0;i<3;++i) feed(center,i==2,0,0);
        CHECK(follow.start_result==LINE_START_ACCEPTED);
        for(unsigned i=0;i<1200;++i) {
            feed(center,false,.08f,.08f);
            CHECK(follow.state==LINE_TRACKING);
            CHECK(follow.route.state==ROUTE_FOLLOW);
            CHECK(follow.route.junctions_seen==0);
            CHECK(fabsf(differential())<.1f);
        }
        CHECK(follow.odometry.distance_cm>80);
        for(unsigned i=0;i<4;++i) feed(gray_classify(0x1f,true,0),false,.08f,.08f);
        CHECK(follow.route.state==ROUTE_EXECUTING);
        CHECK(!follow.route.passing_junction && follow.route.junctions_seen==1);
    }
    puts("PASS: user 50 cm row stays straight beyond 80 cm until a grey junction, arc off/on");
}

/* A transverse entry line authorizes the action; transistor strokes must not
 * steer during the configured straight approach, including non-90 degree turns. */
static void test_transistor_approach_holds_heading(void)
{
    for(unsigned left=0;left<2;++left) {
        RouteStep steps[]={{2,28,CUSTOM_TURN,80,left?-110.0f:110.0f,false,135,0,14},
                           {1,28,STOP,80,0,false,100,0,0}};
        line_follow_init(&follow,calibration(),steps,2,NULL,NULL);
        follow.route.repeat_count=1;
        counts=(EncoderCounts){30000,30000};imu_heading=0;now_ms=0;
        GrayObservation center=gray_classify(0x18,true,0);
        for(unsigned i=0;i<3;++i) feed(center,i==2,0,0);
        CHECK(follow.start_result==LINE_START_ACCEPTED);
        for(unsigned i=0;i<2000 && follow.odometry.distance_cm<120.0f;++i)
            feed(center,false,.08f,.08f);
        CHECK(follow.route.state==ROUTE_FOLLOW);
        for(unsigned i=0;i<8 && follow.route.state!=ROUTE_EXECUTING;++i)
            feed(gray_classify(0xff,true,0),false,.08f,.08f);
        CHECK(follow.route.state==ROUTE_EXECUTING);
        CHECK(follow.route.turn_approaching);
        CHECK(!follow.route.passing_junction && follow.route.junctions_seen==1);
        float origin=follow.route.turn_approach_origin_cm;
        unsigned approach_samples=0;
        const uint8_t masks[]={0xff,0x04,0x20,0x00,0x23,0x18};
        for(unsigned i=0;i<300 && follow.route.turn_approaching;++i) {
            imu_heading=(i==8 || i==9)?.05f:0.0f;
            feed(gray_classify(masks[i%6],true,0),false,.08f,.08f);
            CHECK(follow.state==LINE_JUNCTION && follow.route.state==ROUTE_EXECUTING);
            CHECK(follow.route.index==0 && follow.route.junctions_seen==1);
            if(follow.route.turn_approaching) {
                if(imu_heading>0) CHECK(differential()<-.1f);
                /* Returning the heading input to zero still leaves filtered
                 * yaw: damping must decay before equal-wheel steady state. */
                else if(i<8 || i>80) CHECK(fabsf(differential())<.1f);
                else CHECK(differential()>=-.1f && differential()<8.0f);
                CHECK(follow.odometry.distance_cm-origin<14.0f);
                ++approach_samples;
            }
        }
        CHECK(approach_samples>100);
        CHECK(!follow.route.turn_approaching);
        CHECK(follow.odometry.distance_cm-origin>=14.0f);
        CHECK(follow.odometry.distance_cm-origin<14.1f);
        if(left) CHECK(differential()<-1.0f);
        else CHECK(differential()>1.0f);
    }
    puts("PASS: +/-110 degree turns hold entry heading for 14 cm across transistor strokes");
}

int main(void)
{
    test_transistor_approach_holds_heading();
    test_user_row_requires_grey_junction();
    /* 1) 直行段：灰度位置 PID 必须真正纠偏（旧实现约 0.16 cm/s，几乎为 0）。 */
    for (unsigned side = 0; side < 2; ++side) {
        start_driving();
        GrayObservation off = side ? gray_classify(0x04, true, 0)   /* S2, position -3 */
                                   : gray_classify(0x20, true, 0);  /* S5, position +3 */
        CHECK(fabsf(off.position - (side ? -3.0f : 3.0f)) < 0.01f);
        for (unsigned i = 0; i < 5; ++i) feed(off, false, 0.9f, 0.9f);
        CHECK(follow.state == LINE_TRACKING);
        CHECK(follow.route.state == ROUTE_FOLLOW);
        float diff = differential();
        /* position>0 = line right of centre -> left target faster (car turns right). */
        if (side) CHECK(diff <= -3.0f);
        else      CHECK(diff >=  3.0f);
        CHECK(fabsf(diff) >= 3.0f);
        /* Centred line must not keep a stale differential. */
        for (unsigned i = 0; i < 20; ++i) feed(gray_classify(0x18, true, 0), false, 0.9f, 0.9f);
        CHECK(fabsf(differential()) <= 2.0f);
    }

    /* 2) 位姿横偏已很大时，可见窄线仍必须被采信并纠偏。
     *    先让车头偏 0.25 rad 再保持直行，位姿横偏会累积到 >12 cm；
     *    旧实现在这里把 mask=0x04 判成不可信并进入 GAP_HOLD（按位姿反向打舵）。 */
    start_driving();
    for (unsigned i = 1; i <= 10; ++i) {
        imu_heading = 0.25f * (float)i / 10.0f;
        feed(gray_classify(0x18, true, 0), false, 0.9f, 0.9f);
    }
    for (unsigned i = 0; i < 90; ++i) {
        imu_heading = 0.25f;
        feed(gray_classify(0x18, true, 0), false, 0.9f, 0.9f);
    }
    CHECK(follow.route.pose_mode && follow.route.pose_cross_valid);
    CHECK(fabsf(follow.route.pose_cross_cm) > ROUTE_WAYPOINT_GATE_CM);
    now_ms += 5; /* one measuring frame with the line visible off-centre */
    line_follow_update_heading(&follow, gray_classify(0x20, true, 0), counts, now_ms, 0.005f,
                               false, true, imu_heading);
    CHECK(follow.state == LINE_TRACKING);
    CHECK(!follow.abnormal);
    CHECK(differential() >= 3.0f);

    /* Slow wheel feedback must not turn a small grey correction into a large
     * target differential. Exercise both pose and grey-only straight branches,
     * including digital quantisation switching between S3 and S4. */
    for (unsigned pose = 0; pose < 2; ++pose) {
        start_driving();
        follow.route.pose_mode = pose != 0;
        for (unsigned i = 0; i < 40; ++i)
            feed(gray_classify(0x18, true, 0), false, 0.1f, 0.1f);
        CHECK(follow.odometry.left_speed_cm_s < 25.0f);
        CHECK(fmaxf(follow.left_target_cm_s, follow.right_target_cm_s) <=
              fmaxf(follow.odometry.left_speed_cm_s, follow.odometry.right_speed_cm_s) +
              TRACKING_SPEED_LEAD_CM_S + 0.01f);
        float previous_diff = differential();
        float peak = 0.0f;
        for (unsigned i = 0; i < 40; ++i) {
            GrayObservation one = gray_classify(i % 2 ? 0x08 : 0x10, true, 0);
            feed(one, false, 0.1f, 0.1f);
            float diff = differential();
            CHECK(follow.state == LINE_TRACKING);
            if (fabsf(diff) >= 6.1f) fprintf(stderr, "pose=%u frame=%u diff=%f position=%f speed=%f targets=%f/%f\n",
                pose, i, diff, one.position, follow.odometry.left_speed_cm_s,
                follow.left_target_cm_s, follow.right_target_cm_s);
            CHECK(fabsf(diff) < 6.1f);
            CHECK(diff * one.position > 0.0f);
            CHECK(fabsf(diff - previous_diff) < 12.0f);
            peak = fmaxf(peak, fabsf(diff));
            previous_diff = diff;
        }
        printf("PASS: pose=%u slow-feedback +/-1 grey jitter peak target difference %.3f cm/s\n",
               pose, peak);
        for (unsigned i = 0; i < 30; ++i)
            feed(gray_classify(0x18, true, 0), false, 0.1f, 0.1f);
        CHECK(fabsf(differential()) < 0.1f);
    }

    /* 3) 完全丢线才允许回到位姿/航向保持。 */
    start_driving();
    for (unsigned i = 0; i < 3; ++i) feed(gray_classify(0, true, 0), false, 0.9f, 0.9f);
    CHECK(follow.state == LINE_GAP_HOLD);
    CHECK(!follow.component_cross_latched);

    /* 4) 全黑必须独立 arm 有界丢线窗口并停车，不能依赖位姿横偏超门限。
     *    旧实现只在 |pose_cross| > ROUTE_WAYPOINT_GATE_CM 时置 abnormal，
     *    于是位姿仍自认在线上（cross≈0）时 8 路全黑会一直按航向巡航，
     *    永远不触发 gray_loss_expired —— 实车表现为直接开出赛道、比赛提前结束。
     *    这里让位姿横偏保持 0（理想直行），只给全黑，验证窗口仍被 arm 并在
     *    POSE_BOUNDED_LOSS_MS / POSE_BOUNDED_LOSS_CM 内停车。 */
    start_driving();
    for (unsigned i = 0; i < 240; ++i) feed(gray_classify(0x18, true, 0), false, 0.9f, 0.9f);
    CHECK(follow.route.pose_mode && follow.route.state == ROUTE_FOLLOW);
    CHECK(follow.state == LINE_TRACKING);
    CHECK(!follow.abnormal);
    CHECK(fabsf(follow.route.pose_cross_cm) < 0.5f);
    float distance_before_black = follow.odometry.distance_cm;
    bool armed = false;
    bool stopped = false;
    for (unsigned i = 0; i < 600; ++i) { /* 3 s of blank bar */
        feed(gray_classify(0x00, true, 0), false, 0.9f, 0.9f);
        if (follow.abnormal) armed = true;
        if (follow.state == LINE_STOPPED) { stopped = true; break; }
    }
    CHECK(armed);
    CHECK(stopped);
    CHECK(follow.stop_reason == LINE_STOP_LOST);
    /* The window is time OR distance, whichever comes first: the run must end
     * within the bounded budget, not at an arbitrary later point. */
    float black_travel = follow.odometry.distance_cm - distance_before_black;
    CHECK(black_travel < POSE_BOUNDED_LOSS_CM + 8.0f);
    CHECK(black_travel > 0.0f);

    /* 5) 表内没有动作的折线：线滑到前视杆边沿（3 路、position ±5）时仍必须由
     *    灰度位置 PID 纠偏。旧实现用“与位姿期望位置相差≤4 权重”否决窄线，
     *    于是差速为 0、车按位姿航向直行，随后线离开探头在 35.1 cm 后停车
     *    （换到有 45°/圆弧弯的赛道就是直线冲出）。 */
    for (unsigned side = 0; side < 2; ++side) {
        start_driving();
        GrayObservation edge = gray_classify(side ? 0x07 : 0xE0, true, 0);
        CHECK(edge.kind == GRAY_VALID && edge.region_count == 1 && edge.white_count == 3);
        CHECK(fabsf(edge.position) > 4.5f);
        for (unsigned i = 0; i < 8; ++i) feed(edge, false, 0.9f, 0.9f);
        CHECK(follow.state == LINE_TRACKING);
        CHECK(!follow.abnormal);
        float diff = differential();
        if (side) CHECK(diff <= -3.0f);   /* line left of centre -> right wheel faster */
        else      CHECK(diff >=  3.0f);
        /* The line must not be followed as if it were a junction: only passing
         * state, the route row must not advance. */
        CHECK(follow.route.state == ROUTE_FOLLOW);
        CHECK(follow.route.index == 0);
    }

    printf("PASS: blank bar arms the bounded loss window without pose help "
           "(stopped after %.1f cm) and straight-line steering is owned by the "
           "grey position PID, pose drift cannot veto a visible line (%u checks)\n",
           black_travel, checks);
    return 0;
}
