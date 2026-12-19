/* 决赛全程闭环。直接调用实际编译的灰度、里程、路径表、控制器和风扇斜坡。
 * 轨道用 A 的坐标描述，B 的传感器、轮速与陀螺镜像。绝不把仿真位姿传入固件。
 * 计时从发车框中开始驱动到程序报完赛，风扇已预充。 */
#include "line_follow.h"
#include "esc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
_Static_assert(GRAY_CHANNEL_COUNT == 16 && CONTROL_PERIOD_MS == 2, "16 sensors at 500 Hz");
#define DT 0.002
#define M (ROUTE_SCHEME_IS_B ? -1.0 : 1.0)
#define PI 3.14159265358979323846
#define JX (375.0 + 120 * 1.4142135623730951 + 30)
#define TX (JX + 87.4)
#define CX (TX + 100)
#define CY (65 + 76.94208842938134)
#define FX (51.8128 + 15)
#define FY (CY + 76.94208842938134 + 15)
#define U0X (CX - 20 * 1.7320508075688772 + 16.94208842938134 * 1.7320508075688772)
static double clamp(double x, double a, double b) { return x < a ? a : x > b ? b : x; }
typedef struct {
    double x, y, dx, dy, inv, minx, maxx, miny, maxy;
    int dash;
} Strip;
static Strip tape[128];
static int nt;
static void line(double x, double y, double u, double v, int dash)
{
    double a = u - x, b = v - y;
    assert(nt < 128 && a * a + b * b > 0);
    tape[nt++] = (Strip){
        x,   y, a, b, 1 / (a * a + b * b), fmin(x, u) - 8, fmax(x, u) + 8, fmin(y, v) - 8, fmax(y, v) + 8,
        dash};
}
static void solid(double x, double y, double u, double v) { line(x, y, u, v, 0); }
/* 赛道实线尺寸保持不变。虚线端点来自 A/B 照片的角点投影估计，单位 cm。
 * 三边分别独立铺设，末条虚线越过折角。注意第一段与后两段的虚线在车身异侧。 */
static void layout(double gap_shift, double phase, double finish_y)
{
    nt = 0;
    double sx = 225 + 27.4 / sqrt(3) - 178.4 - 15 / sqrt(2);
    double sy = 97.6 + 15 / sqrt(2) + 50;
    solid(sx - 15, sy, sx + 15, sy);
    solid(sx - 15, sy, sx - 15, sy + 40);
    solid(sx + 15, sy, sx + 15, sy + 40);
    solid(sx - 15, sy + 40, sx + 15, sy + 40);
    solid(sx, sy, sx, sy - 50);
    sx += 15 / sqrt(2);
    solid(sx - 15 / sqrt(2), sy - 50, sx, 97.6);
    solid(sx, 97.6, sx + 30, 97.6);
    solid(sx + 30, 97.6, sx + 30, 157.6);
    solid(sx + 90, 97.6, sx + 90, 157.6);
    solid(sx + 30, 157.6, sx + 90, 157.6);
    for (int i = 0; i < 60; i += 4)
        line(sx + 30 + i, 127.6, sx + 32 + i, 127.6, 1);
    double x = 225 + 27.4 / sqrt(3);
    solid(sx + 90, 97.6, x + 50, 97.6);
    solid(x + 50, 97.6, x + 25, 97.6 - 25 * sqrt(3));
    solid(x + 25, 97.6 - 25 * sqrt(3), 225, 125);
    solid(225, 125, 375, 125);
    for (int i = 0; i <= 120; i += 40)
        for (int j = -1; j <= 1; j += 2)
            solid(375 + i / sqrt(2), 125 + i * j / sqrt(2), 375 + (i + 120) / sqrt(2),
                  125 + (i - 120) * j / sqrt(2));
    solid(JX - 30, 125, JX, 125);
    solid(JX, 125, JX, 205);
    solid(JX, 205, TX, 205);
    solid(TX, 205, TX, 65);
    static const double photo_a[][2] = {{-1, 18}, {27, 46},  {53, 73},  {5, 23},  {31, 44},
                                        {52, 66}, {72, 86},  {-5, 10},  {19, 34}, {44, 61},
                                        {69, 82}, {90, 106}, {116, 133}};
    static const double photo_b[][2] = {{-1, 14}, {22, 36}, {44, 58}, {62, 70},   {7, 19},
                                        {32, 45}, {53, 65}, {73, 86}, {-5, 8},    {17, 31},
                                        {40, 53}, {60, 73}, {80, 93}, {100, 112}, {121, 134}};
    const int b = M < 0;
    const double (*interval)[2] = b ? photo_b : photo_a;
    int first = b ? 4 : 3;
    for (int k = 0; k < (b ? 15 : 13); k++) {
        double d = interval[k][0] + phase, e = interval[k][1] + phase;
        double gap = gap_shift + (k < first ? 5.0 : k < first + 4 ? 4.8 : b ? 4.0 : 3.5);
        if (k < first)
            line(JX + gap, 125 + d, JX + gap, 125 + e, 1);
        else if (k < first + 4)
            line(JX + d, 205 + gap, JX + e, 205 + gap, 1);
        else
            line(TX + gap, 205 - d, TX + gap, 205 - e, 1);
    }
    /* 八字斜边直接接到上下实线端点，保留底部 15 cm 短接线。 */
    solid(TX, 65, CX + 25, 65);
    for (int j = -1; j <= 1; j += 2) {
        double y = CY + j * (CY - 65), u = CX - 20 * sqrt(3);
        solid(U0X, y, u, CY + 60 * j);
        solid(u, CY + 60 * j, u, CY + 20 * j);
        solid(u, CY + 20 * j, CX, CY);
        double px = CX + 50 * cos(PI / 5), py = CY + j * 50 * sin(PI / 5);
        solid(CX, CY, px, py);
        solid(px, py, CX + 25, y);
        if (j > 0)
            solid(U0X, y, CX + 25, y);
    }
    solid(CX + 25, FY - 15, CX + 25, finish_y);
    solid(CX + 25, finish_y, FX, finish_y);
    solid(FX, finish_y - 5, FX, finish_y + 5);
}
static uint16_t read_tape(double x, double y, double h, double width)
{
    double c = cos(h), s = sin(h), r = width * .5;
    x += GRAY_FORWARD_OFFSET_CM * c;
    y += GRAY_FORWARD_OFFSET_CM * s;
    uint16_t mask = 0;
    for (int n = 0; n < nt; n++) {
        const Strip *p = &tape[n];
        if (x < p->minx || x > p->maxx || y < p->miny || y > p->maxy)
            continue;
        double u = x - p->x, v = y - p->y;
        double tmid = (u * p->dx + v * p->dy) * p->inv, dt = (-s * p->dx + c * p->dy) * p->inv;
        for (unsigned i = 0; i < 16; i++) {
            double side = M * (i * .8 - 6);
            double t = tmid + dt * side;
            if ((t < 0 || t > 1) && p->dash)
                continue;
            t = clamp(t, 0, 1);
            double a = u - s * side - t * p->dx, b = v + c * side - t * p->dy;
            if (a * a + b * b <= r * r)
                mask |= 1U << i;
        }
    }
    return mask;
}
#include "finals_dynamics.h"
static double wheel(double v, double pwm, bool drive, double throttle, double gain)
{
    double tau = !drive ? .350 : pwm == 0 ? .045 : .040;
    double nv = drive ? pwm * gain * VEHICLE_MAX_SPEED_CM_S / 255.0 : 0;
    return fmax(0, v + clamp((nv - v) * (1 - exp(-DT / tau)), -(700 + 220 * throttle) * DT, 1200 * DT));
}
/* 每条路径的 19 个格点（含起点、重访及需直穿的交点），十位 r、个位 c。 */
static const unsigned grid[][19] = {
    {0, 1, 11, 10, 0, 1, 11, 12, 2, 3, 13, 12, 22, 32, 31, 21, 22, 32, 33},
    {0, 10, 11, 21, 20, 10, 11, 12, 2, 3, 13, 12, 22, 23, 33, 32, 22, 23, 33},
    {0, 10, 11, 21, 20, 10, 11, 1, 2, 12, 11, 21, 22, 32, 31, 21, 22, 23, 33},
    {0, 1, 11, 21, 20, 10, 11, 21, 22, 12, 13, 23, 22, 32, 31, 21, 22, 32, 33}};

enum { SCALED, ROLLING, FRICTION, FIELD };
typedef struct {
    int model, seed;
    bool drift, glare, last_gap, last_arm;
    bool early_corner, shifted_corner, slow_eight_yaw;
    int obstruction; /* [25] 门禁至授权期间的传感器遮挡场景，0 为原图。 */
    double width, offset, yaw;
    double gap_shift, phase, return_offset, exit_slip, exit_bias;
    double lower_slip; /* 下环结束时轮轴向外平移，保留原始里程计和惯导航向。 */
    bool wide_lower, second_run;
    bool check_direct;
    double scale, lag, bias, mismatch;
} Trial;

typedef struct {
    unsigned count, failures, slowest, fastest, fallback;
    double time, grid_ms, jog_ms, eight_ms, max_grid, max_jog, max_cross, max_exit, max_outer, max_capture;
} Scores;

static double grid_distance(int point, double x, double y)
{
    int r = point / 10, c = point % 10;
    return hypot(375 + (r + c) * 40 / sqrt(2) - x, 125 + (r - c) * 40 / sqrt(2) - y);
}

static void simulate(Trial trial, Scores *scores)
{
    int model = trial.model, seed = trial.seed;
    double finish_y = FY + trial.return_offset;
    layout(trial.gap_shift, trial.phase, finish_y);
    const float launch = ESC_ENABLED ? ESC_PRECHARGE_THROTTLE : 0.0f;
    EscRamp fan = {.active = true, .precharge_done = true, .throttle = launch};
    Body b = {.x = 51.8128 + trial.offset, .y = 158.2066 + 23, .h = -PI / 2 + trial.yaw};
    prepare(&b, launch, seed);
    double vl = 0, vr = 0, dl = 0, dr = 0;
    OdometryCalibration cal = {LEFT_WHEEL_DIAMETER_CM,
                               RIGHT_WHEEL_DIAMETER_CM,
                               LEFT_COUNTS_PER_WHEEL_REV,
                               RIGHT_COUNTS_PER_WHEEL_REV,
                               WHEEL_TRACK_CM,
                               ENCODER_LEFT_SIGN,
                               ENCODER_RIGHT_SIGN,
                               true};
    LineFollow f;

    assert(route_count == 33);
    line_follow_init(&f, cal, route, route_count, NULL, NULL);
    GraySensor gray;
    gray_sensor_init(&gray);
    EncoderCounts counts = {0};
    double imu = 0, gyro = 0, omega = 0;
    for (unsigned t = 2; t <= 10; t += 2)
        line_follow_update_heading_sample(&f, gray_classify(0, true, 0), counts, t, DT, t == 10,
                                          HEADING_SAMPLE_OK, 0);
    assert(f.start_line_seeking);
    int prev = -1;
    unsigned tt[33] = {0};
    int mode = ROUTE_SCHEME_SELECT >= 7 ? 3 : (ROUTE_SCHEME_SELECT - 1) % 3;
    int skip = (int[]){18, 12, 22, 8}[mode];
    double near[19], jog[4], cross = INFINITY, branch = INFINITY, exit_err = INFINITY;
    for (int i = 0; i < 19; i++)
        near[i] = INFINITY;
    for (int i = 0; i < 4; i++)
        jog[i] = INFINITY;
    int t;
    int order_ok = 1;
    unsigned obscured = 0;
    bool ins_seen = false, shifted = false;
    LineFollow shadow;
    bool checking_return = false;
    unsigned ins_steps = 0;
    double outer = 0, capture = INFINITY;
    const bool trace = getenv("EIGHT_TRACE") && trial.width == 2.5 && !trial.offset && !trial.yaw && seed <= 1;
    uint16_t mask = 0;
    for (t = 12; t <= 60010; t += 2) {
        RoutePlanner *p = &f.route;
        /* 模拟首弯在 31 cm 或 40 cm 附近扫到横臂。只挪仿真车轴，保留控制器里程。 */
        if (trial.early_corner && !shifted && p->index == 25 &&
            f.odometry.distance_cm - p->origin_cm >= (trial.shifted_corner ? 27.f : 36.f)) {
            b.y = 183;
            shifted = true;
        }
        /* 假设末弯实车比里程领先，探头在 110 cm 左右经过横臂。 */
        if (trial.last_arm && !shifted && p->index == 27 &&
            f.odometry.distance_cm - p->origin_cm >= 104.f) {
            b.y = 88;
            shifted = true;
        }
        if (trial.wide_lower && !shifted && p->index == 31) {
            b.y += trial.lower_slip;
            shifted = true;
        }
        /* 只偏移物理车轴，模拟末弧已在长直线外侧而惯导仍报内侧。 */
        if (trial.exit_slip && !shifted && p->index == 31 && p->state == ROUTE_CLEARING) {
            b.y += trial.exit_slip;
            shifted = true;
        }
        /* 独立于惯导，在末弧到角时将车轴置于长直线两侧半轮距处。 */
        if (trial.exit_bias && !shifted && p->index == 31 && p->state == ROUTE_CLEARING) {
            b.y = finish_y + trial.exit_bias;
            shifted = true;
        }
        mask = read_tape(b.x, b.y, b.h, trial.width);
        /* DAP 多次缺 S9。持续遮挡及附加左偏为压力假设，不是真值。 */
        if (trial.drift && p->index >= 24 && p->index <= 28 && !p->return_axis_valid)
            mask &= ~(M > 0 ? 0x0200 : 0x0040);
        /* 视频中 U0 前有斜亮带。47.35 cm 的掩码来自 DAP，
         * 持续宽度按 2～3 cm 压测，不假定现场持续时间。 */
        if (trial.glare && p->index == 28) {
            float progress = f.odometry.distance_cm - p->origin_cm;
            if (progress >= 47 && progress < 47 + trial.width)
                mask = M > 0 ? 0xFD07 : 0xE0BF;
        }
        if (trial.last_arm && p->index == 27 && (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE)) {
            float progress = f.odometry.distance_cm - p->origin_cm;
            if (progress >= 109.f) mask = progress < 112.f ? (M > 0 ? 0xFDC0 : 0x03BF) : 0;
        }
        /* 现场第 27 步从 114 cm 到确认一直为空。保留真实轮速和惯导。 */
        if (trial.last_gap && p->index == 27 &&
            (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE) &&
            f.odometry.distance_cm - p->origin_cm >= 114.f)
            mask = 0;
        /* 在滤波之前替换观测，不写路径状态。即使始终有笔直中心线也必须转弯。 */
        if (trial.obstruction && p->index == 25 &&
            (p->state == ROUTE_FOLLOW || p->state == ROUTE_CANDIDATE) &&
            f.odometry.distance_cm - p->origin_cm >= 46.f) {
            const uint16_t masks[] = {0, 0, 0x0180, M > 0 ? 0x0007 : 0xe000, GRAY_MASK_ALL};
            mask = masks[trial.obstruction];
            obscured++;
        }
        GrayObservation o = gray_sensor_update(&gray, GRAY_INVERT_ENABLED ? (uint16_t)~mask : mask,
                                               line_follow_have_recent_position(&f, t), f.reliable_position);
        counts.left = (uint16_t)((int)(dl / f.odometry.left_cm_per_count) * ENCODER_LEFT_SIGN);
        counts.right = (uint16_t)((int)(dr / f.odometry.right_cm_per_count) * ENCODER_RIGHT_SIGN);
        /* 对照车与原车共用轮速和惯导，从入口确认到长直线只替换灰度输入。 */
        if (p->return_axis_valid) {
            if (!checking_return) {
                shadow = f;
                checking_return = true;
            }
            const uint16_t stripes[] = {0, 0xFFFF, 0x0180, 0x0030, 0x0C00};
            bool capture_window = p->index == 31 && p->state == ROUTE_CLEARING;
            /* 弧内一直对比两车的轮速和 PWM。到角以后给对照车相同的搜线依据。 */
            if (capture_window) shadow.route.return_inner_path = p->return_inner_path;
            GrayObservation alt = capture_window ? o : gray_classify(stripes[(t / 20) % 5], true, 0);
            line_follow_set_imu_yaw_rate(&shadow, true, gyro * M);
            line_follow_update_heading_sample(&shadow, alt, counts, t, DT, false, HEADING_SAMPLE_OK, imu * M);
        }
        line_follow_set_imu_yaw_rate(&f, true, gyro * M);
        line_follow_update_heading_sample(&f, o, counts, t, DT, false, HEADING_SAMPLE_OK, imu * M);
        int i = (int)p->index;
        if (trace && i >= 28 && prev < 32)
            printf("T %d %d %d %d %d %.3f %.3f %.3f %.3f %.3f\n", model, seed, t, i, p->state,
                   b.x - CX, b.y - 65, remainder(b.h - PI, 2 * PI) * 180 / PI,
                   p->return_pos, p->ins_trigger_progress_cm);

        assert(i >= 0 && i < 33);
        /* 按物理车轴连续检查出口，不能在越线后绕回再以交接点冒充直达。 */
        if (i == 31 && (p->state == ROUTE_EXECUTING || p->state == ROUTE_CLEARING)) {
            outer = fmax(outer, b.y - finish_y);
            if (trial.check_direct && p->state == ROUTE_CLEARING)
                assert(fabs(b.y - finish_y) <= WHEEL_TRACK_CM * .5);
            if (p->return_line_visible)
                capture = fmin(capture, f.odometry.distance_cm - p->clear_cm);
        }
        if (checking_return) {
            assert(shadow.route.index == p->index && shadow.route.state == p->state);
            if (i >= 28 && i <= 31) {
                assert(p->return_axis_valid);
                if (ESC_ENABLED && i == 31 && p->state == ROUTE_CLEARING &&
                    f.odometry.distance_cm - p->clear_cm >= EIGHT_ALIGN_CM)
                    assert(fabs(.5 * (f.left_target_cm_s + f.right_target_cm_s) - 150) < .01);
                ins_steps |= 1U << (i - 28);
                assert(shadow.left_target_cm_s == f.left_target_cm_s && shadow.right_target_cm_s == f.right_target_cm_s);
                assert(shadow.command.left == f.command.left && shadow.command.right == f.command.right);
            } else {
                if (trial.exit_slip)
                    assert(shifted && p->return_sweeping && p->return_scan_mask && p->return_line_visible);
                if (trial.wide_lower) {
                    assert(shifted && p->return_lead_cm > (trial.second_run ? 5.5 : 6) && p->return_cut_cm > 5);
                    assert(p->ins_trigger_progress_cm < 7 && p->return_line_visible);
                    if (trial.lower_slip >= 21) {
                        /* 宽线可能在搜线门槛附近已被捕获。此时直接对准。 */
                        assert(!p->return_inner_path && (p->return_sweeping || capture < 3));
                        assert(outer < trial.lower_slip - 11 && capture < 32);
                    }
                } else if (trial.check_direct || trial.slow_eight_yaw) {
                    assert(p->return_cut_cm == 0);
                }
                assert(i == 32 && !p->return_axis_valid && ins_steps == 15 && p->ins_trigger_by_distance &&
                       p->ins_trigger_progress_cm >= EIGHT_RETURN_MIN_CM - p->return_cut_cm &&
                       p->ins_trigger_progress_cm < EIGHT_RETURN_CM &&
                       (p->return_pos >= EIGHT_RETURN_PROJECTION_CM - p->return_lead_cm -
                                        EIGHT_TIGHT_ADVANCE_GAIN * p->return_cut_cm ||
                        (!ESC_ENABLED && p->ins_trigger_progress_cm >= EIGHT_LINK_MIN_CM &&
                         p->ins_trigger_progress_cm >= EIGHT_RETURN_CM -
                            (p->return_pos >= EIGHT_LINK_MIN_PROJ_CM ? EIGHT_LINK_LEAD_GAIN : EIGHT_LINK_BASE_GAIN) * p->return_lead_cm)) &&
                       p->return_lead_cm >= 0 && p->return_lead_cm <= 7 &&
                       f.odometry.distance_cm - p->clear_cm >= EIGHT_ALIGN_CM &&
                       fabs(f.odometry.heading_rad - p->line_exit_heading_rad) <=
                           EIGHT_RETURN_CAPTURE_ANGLE_RAD && route_centered(&o) &&
                       shadow.route.ins_trigger_progress_cm == p->ins_trigger_progress_cm);
                if (trial.check_direct || trial.exit_bias) {
                    scores->max_outer = fmax(scores->max_outer, outer);
                    scores->max_capture = fmax(scores->max_capture, capture);
                    if (trial.check_direct)
                        assert(!p->return_sweeping && outer <= 6 && capture <= 6);
                    else
                        assert(shifted && isfinite(capture) && fabs(b.y - finish_y) < 3);
                }
                checking_return = false;
            }
        }
        if (i == 25 && p->state == ROUTE_EXECUTING && !ins_seen) {
            const TurnExitDiagnostics *record = &f.turn_exit[25];
            ins_seen = p->last_confirmed_kind == JUNCTION_EVIDENCE_INS && record->inertial_entry &&
                       record->confirm_progress_cm >= (trial.shifted_corner ? 30.f : trial.early_corner ? 40.f : 52.f) &&
                       (!trial.early_corner || record->confirm_progress_cm < (trial.shifted_corner ? 35.f : 44.f)) &&
                       record->confirm_progress_cm <= DASH_INS_TRIGGER_CM + DASH_INS_WINDOW_CM &&
                       !p->passing_junction && route_uses_corner_arc(p);
        }
        /* 首弯不能借终点长直线绕行。提前扫到真角时另检查 6 cm 横偏。 */
        if ((i == 25 || i == 26) && b.y >= (trial.early_corner ? 211 : FY - 15))
            order_ok = 0;
        if (i >= 25 && i <= 27) {
            const float latest[] = {DASH_INS_TRIGGER_CM, DASH_INS_MIDDLE_CM, DASH_INS_LAST_CM};
            if (i == 27 && p->state == ROUTE_EXECUTING &&
                (f.turn_exit[i].confirm_progress_cm < (trial.last_arm ? 110.f : DASH_INS_LAST_MIN_CM) ||
                 (trial.last_arm && f.turn_exit[i].confirm_progress_cm >= 111.f) ||
                 (trial.last_gap && f.turn_exit[i].confirm_progress_cm >= 118.f)))
                order_ok = 0;
            if (!p->dash_ins_armed || (p->state == ROUTE_EXECUTING &&
                (p->passing_junction || !route_uses_corner_arc(p) ||
                 f.turn_exit[i].confirm_progress_cm > latest[i-25] + DASH_INS_WINDOW_CM)))
                order_ok = 0;
        }
        if (i == 28 && (p->dash_ins_armed || (p->return_axis_valid && f.turn_exit[28].valid &&
            f.turn_exit[28].confirm_progress_cm < 57.0f)))
            order_ok = 0;
        if (i != prev) {
            if (i != prev + 1)
                order_ok = 0;
            tt[i] = t - 10;
            if (i == 32) {
                double exit_yaw_limit = ESC_ENABLED ? .14 : .12;
                if (ins_steps != 15 || fabs(remainder(b.h - PI, 2 * PI)) > exit_yaw_limit)
                    order_ok = 0;
                exit_err = fabs(b.y - finish_y);
            }
            prev = i;
        }
        /* 独立按车轴的物理真值验路线。按顺序检查直穿点和目标点，防止跳格。
         * 0..32 行必须逐一通过，车在 T 杠处停车才算成功。 */
        if (i >= 6 && i <= 23) {
            int k = i - 6 + (i >= skip);
            if (i == skip) {
                near[k - 1] = fmin(near[k - 1], grid_distance(grid[mode][k - 1], b.x, b.y));
                if (near[k - 1] > 11 && grid_distance(grid[mode][k], b.x, b.y) < 11)
                    order_ok = 0;
            }
            near[k] = fmin(near[k], grid_distance(grid[mode][k], b.x, b.y));
        }
        if (i >= 24 && i < 28) {
            const double px[] = {JX, JX, TX, TX}, py[] = {125, 205, 205, 65};
            jog[i - 24] = fmin(jog[i - 24], hypot(b.x - px[i - 24], b.y - py[i - 24]));
        }
        /* 实体分叉和探头输入不变，枢轴目标沿入环直线提前 5 cm。 */
        if (i == 28)
            branch = fmin(branch, hypot(b.x - (U0X - 5), b.y - 65));
        if (i == 30 || i == 29)
            cross = fmin(cross, hypot(b.x - CX, b.y - CY));
        if (f.state == LINE_STOPPED || p->state == ROUTE_RECOVERING || p->failure ||
            (!AUTO_STOP_ENABLED && p->state == ROUTE_FINISHED))
            break;
        bool drive = f.command.enabled && (f.command.left != 0 || f.command.right != 0);
        double throttle = esc_ramp_update(&fan, ESC_ENABLED, line_follow_recommended_esc_throttle(&f),
                                          ESC_PRECHARGE_THROTTLE, ESC_PRECHARGE_TIME_S, ESC_SLEW_PER_S, DT);
        /* 现场数据只覆盖关扇八字。其余路段沿用摩擦模型。 */
        bool field_active = model == FIELD && p->return_axis_valid;
        double nl = (field_active ? field_wheel : wheel)(vl, f.command.left, drive, throttle, 1 + trial.mismatch),
               nr = (field_active ? field_wheel : wheel)(vr, f.command.right, drive, throttle, 1 - trial.mismatch);
        double l = (vl + nl) * .5 * DT, r = (vr + nr) * .5 * DT;
        dl += l;
        dr += r;
        if (field_active) {
            omega = field_advance(&b, M > 0 ? vl : vr, M > 0 ? nl : nr, M > 0 ? vr : vl, M > 0 ? nr : nl);
        } else if (model >= FRICTION) {
            omega = advance(&b, M > 0 ? vl : vr, M > 0 ? nl : nr, M > 0 ? vr : vl, M > 0 ? nr : nl, throttle,
                            seed);
        } else {
            double speed = .5 * (l + r) / DT;
            double roll = M * (l - r) / (DT * WHEEL_TRACK_CM) * (model == ROLLING ? 1 : ODOMETRY_HEADING_SCALE);
            /* 假设八字三弧偏航响应只有正常的七成，另加 40 ms 滞后。 */
            if (trial.second_run && i >= 29 && i <= 31)
                roll = omega + (roll * .592 - omega) * DT / (DT + .017);
            else if (trial.wide_lower && i >= 29 && i <= 31)
                roll = omega + (roll * .563 - omega) * DT / (DT + .0235);
            else if (trial.slow_eight_yaw && i >= 29 && i <= 31)
                roll = omega + (roll * .70 - omega) * DT / (DT + .040);
            omega = roll;
            b.x += speed * DT * cos(b.h + omega * .5 * DT);
            b.y += speed * DT * sin(b.h + omega * .5 * DT);
            b.h += omega * DT;
        }
        gyro += (omega * trial.scale + trial.bias - gyro) * DT / (DT + trial.lag);
        imu += gyro * DT;
        if (trial.drift && i >= 24 && i <= 27) imu -= .011 * DT;
        vl = nl;
        vr = nr;
    }

    double grid_error = 0, jog_error = 0;
    for (int i = 0; i < 19; i++)
        grid_error = fmax(grid_error, near[i]);
    for (int i = 0; i < 4; i++)
        jog_error = fmax(jog_error, jog[i]);
    scores->count++;
    bool completed = f.route.state == ROUTE_FINISHED && f.state == LINE_STOPPED &&
        f.stop_reason == LINE_STOP_ROUTE_COMPLETE && !f.command.enabled;
    if ((trial.early_corner && !shifted) || !ins_seen || (trial.obstruction && obscured < 3) || !order_ok ||
        !completed || prev != 32 || f.route.failure ||
        f.route.navigation_recoveries || grid_error > 11 || jog_error > 10 || branch > 14 || cross > 10 ||
        exit_err > (trial.slow_eight_yaw ? 3.5 : 6) || fabs(b.y - finish_y) > 5 || fabs(b.x - FX - 11) > 4) {
        if (scores->failures++ < 5)
            fprintf(stderr,
                    "FAIL scheme=%d fan=%d model=%d seed=%d scene=%d ins=%d width=%g offset=%g yaw=%g gap=%g "
                    "phase=%g gain=%g lag=%g bias=%g drive=%g return_offset=%g step=%d stop=%d failure=%d ms=%d xy=%.1f,%.1f "
                    "mask=%04x grid=%.1f jog=%.1f fork=%.1f center=%.1f exit=%.1f\n",
                    ROUTE_SCHEME_SELECT, ESC_ENABLED, model, seed, trial.obstruction, ins_seen, trial.width,
                    trial.offset, trial.yaw, trial.gap_shift, trial.phase, trial.scale, trial.lag, trial.bias,
                    trial.mismatch, trial.return_offset, prev, f.stop_reason, f.route.failure, t - 10, b.x, b.y, mask, grid_error,
                    jog_error, branch, cross, exit_err);
        return;
    }
    unsigned ms = t - 10;
    scores->time += ms;
    scores->grid_ms += tt[24] - tt[6];
    scores->jog_ms += tt[28] - tt[24];
    scores->eight_ms += tt[32] - tt[28];
    if (!scores->fastest || ms < scores->fastest)
        scores->fastest = ms;
    if (ms > scores->slowest)
        scores->slowest = ms;
    scores->fallback += f.route.return_pos < EIGHT_RETURN_PROJECTION_CM - f.route.return_lead_cm;
    scores->max_grid = fmax(scores->max_grid, grid_error);
    scores->max_jog = fmax(scores->max_jog, jog_error);
    scores->max_cross = fmax(scores->max_cross, cross);
    scores->max_exit = fmax(scores->max_exit, exit_err);
}

/* 第二次 DAP 离弧后 56 cm 全空。在已回正、角速度为零时直接检查差速方向，
 * 既覆盖现场收紧量，也覆盖重新规划的最大收紧量。 */
static void check_blind_return_direction(void)
{
#if !ROUTE_FORK_ENABLED
    RoutePlanner disabled;
    const RouteStep fork[] = {ROUTE_FORK_RIGHT(30, 50, 40), ROUTE_STOP(50, 50, 40)};
    route_init(&disabled, fork, 2, NULL, NULL);
    assert(!disabled.valid && disabled.failure == ROUTE_FAILURE_INVALID);
#endif
    OdometryCalibration cal = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true};
    LineFollow seed;
    line_follow_init(&seed, cal, route, route_count, NULL, NULL);
    EncoderCounts counts = {30000, 30000};
    for (unsigned i = 1; i <= 5; i++)
        line_follow_update_heading_sample(&seed, gray_classify(0x0180, true, 0), counts,
                                          2*i, DT, i == 5, HEADING_SAMPLE_OK, 0);
    seed.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    seed.route.index = 31;
    seed.route.state = ROUTE_CLEARING;
    seed.route.return_axis_valid = seed.route.ins_trigger_by_distance = true;
    seed.route.ins_trigger_mask = M > 0 ? 0x00f8 : 0x1f00;
    seed.route.return_lead_cm = 5.6325717f;
    seed.route.line_exit_confirmed = true;
    seed.route.hexagon.state = HEXAGON_DONE;
    seed.base = EIGHT_SPEED_CM_S;
    for (int k = 0; k < 2; k++) {
        for (int d = 3; d <= (LINE_LOSS_STOP_ACTIVE ? 32 : 56); ++d) {
            LineFollow f = seed;
            f.route.return_cut_cm = k ? EIGHT_TIGHT_MAX_CM : 3.397715f;
            f.route.return_d = -(EIGHT_RETURN_AXIS_CM - 2*f.route.return_cut_cm + 5.8284f);
            f.route.clear_cm = -d;
            line_follow_set_imu_yaw_rate(&f, true, 0);
            line_follow_update_heading_sample(&f, gray_classify(0, false, 0), counts,
                                              12, DT, false, HEADING_SAMPLE_OK, 0);
            assert(f.route.index == 31 && f.route.return_sweeping && !f.route.return_scan_mask);
            assert(M * (f.left_target_cm_s - f.right_target_cm_s) > 0);
        }
    }
}

/* DAP：出弯 12 cm 时开始正常巡线，但缺少回程白线。 */
static void check_eight_return_capture(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 31;
    p.state = ROUTE_CLEARING;
    p.return_axis_valid = p.ins_trigger_by_distance = p.post_turn_slow = true;
    p.return_dy = M;
    p.return_d = 0;
    p.line_exit_heading_rad = 0;
    route_set_speed(&p, 150, 150);

    const float line_y = M * EIGHT_RETURN_AXIS_CM;
    const GrayObservation blank = gray_classify(0, true, 0);
    const GrayObservation full_bar = gray_classify(GRAY_MASK_ACTIVE, true, 0);
    const GrayObservation center = gray_classify(0x0180, true, 0);
    RoutePlanner biased = p;
    float inside_estimate_y = line_y - M * 9.0f;
    float before_handoff = EIGHT_RETURN_STEER_MIN_CM + .1f;
    route_update_pose(&biased, center, before_handoff, 0, CONTROL_PERIOD_MS, 0, inside_estimate_y);
    assert(biased.return_line_visible && !biased.exit_count && biased.index == 31);
    for (unsigned frame = 1; frame <= LINE_CONFIRM_SAMPLES; ++frame)
        route_update_pose(&biased, center, EIGHT_ALIGN_CM + .3f * frame, 0,
                          (frame + 1U) * CONTROL_PERIOD_MS, 0, inside_estimate_y);
    assert(biased.index == 32 && biased.return_scan_mask == center.line_mask);

    uint32_t now = 0;
    for (unsigned frame = 1; frame <= 80; ++frame) {
        now += CONTROL_PERIOD_MS;
        float distance = .3f * frame;
        /* 短接线的居中掩码，以及走到长直线附近时的空白或全排。 */
        bool short_link = frame <= 52;
        GrayObservation obs = short_link ? center : (frame % 2 ? blank : full_bar);
        route_update_pose(&p, obs, distance, 0, now, 0, line_y - M * (short_link ? 15 : 0));
        assert(p.index == 31 && p.state == ROUTE_CLEARING && !p.return_line_visible && p.exit_count == 0);
    }

    /* 现场 0x001F 只证明扫到 S0..S4。用估计横偏和合成连续帧覆盖续接。 */
    const GrayObservation edge = gray_classify(M > 0 ? 0xf800 : 0x001f, true, 0);
    float edge_y = line_y - M * 4.8159f;
    RoutePlanner recaptured = p;
    recaptured.last_sample_ms = now;
    route_update_pose(&recaptured, edge, 31.2f, M * .20f, now + 2U, 0, edge_y);
    assert(recaptured.return_line_visible && !recaptured.exit_candidate_pending);
    RoutePlanner isolated = recaptured;
    route_update_pose(&isolated, blank, 32.1f, M * .20f, now + 4U, 0, edge_y);
    assert(isolated.state == (LINE_LOSS_STOP_ACTIVE ? ROUTE_FAILED : ROUTE_CLEARING));
    route_update_pose(&recaptured, edge, 31.5f, M * .20f, now + 4U, 0, edge_y);
    route_update_pose(&recaptured, blank, 32.1f, M * .20f, now + 6U, 0, edge_y);
    assert(recaptured.state == ROUTE_CLEARING && recaptured.return_line_visible &&
           recaptured.previous_line_position == edge.position && !recaptured.exit_count);
    RoutePlanner expired = recaptured;
    route_update_pose(&expired, blank, 39.6f, M * .20f, now + 8U, 0, edge_y);
    assert(expired.state == (LINE_LOSS_STOP_ACTIVE ? ROUTE_FAILED : ROUTE_CLEARING) && expired.index == 31);
    for (unsigned frame = 1; frame <= LINE_CONFIRM_SAMPLES; ++frame)
        route_update_pose(&recaptured, center, 32.1f + .3f * frame, M * .08f,
                          now + (frame + 3U) * 2U, 0, edge_y);
    assert(recaptured.index == 32 && recaptured.state == ROUTE_FOLLOW);

    RoutePlanner lost = p;
    float beyond_blind_limit = EIGHT_RETURN_CAPTURE_MAX_CM + .1f;
    route_update_pose(&lost, center, beyond_blind_limit, EIGHT_RETURN_CAPTURE_ANGLE_RAD + .02f,
                      now + CONTROL_PERIOD_MS, 0, line_y);
    assert(lost.index == 31 && lost.state == ROUTE_CLEARING && !lost.exit_count);
    route_update_pose(&lost, blank, beyond_blind_limit + .3f, 0,
                      now + 2 * CONTROL_PERIOD_MS, 0, line_y);
    if (LINE_LOSS_STOP_ACTIVE) {
        assert(lost.index == 31 && lost.state == ROUTE_FAILED && lost.failure == ROUTE_FAILURE_EXIT_LOST);
        assert(!route_recover_navigation(&lost, beyond_blind_limit + .3f, 0, now + 6U));
    } else {
        assert(lost.index == 31 && lost.state == ROUTE_CLEARING);
        RoutePlanner timed_out = lost;
        float after_window = EIGHT_RETURN_VISIBLE_MAX_CM + .1f;
        route_update_pose(&lost, blank, after_window, -.2f, now + 6U, 0, line_y);
        route_update_pose(&timed_out, blank, beyond_blind_limit + .3f, -.2f,
                          JUNCTION_CLEAR_TIMEOUT_MS + now, 0, line_y);
        assert(lost.index == 32 && lost.state == ROUTE_FOLLOW && !lost.return_axis_valid);
        assert(lost.failure == ROUTE_FAILURE_NONE && lost.origin_cm == p.clear_cm && lost.post_turn_slow);
        /* 第 31 步的无线不带入冲刺确认，进入第 32 步仍无线也要停车。 */
        assert(!lost.sprint_loss_confirmed);
        for (unsigned frame = 1; frame <= 12; ++frame) {
            route_update_pose(&lost, blank, after_window + .5f * frame, 0,
                              now + 6U + frame * CONTROL_PERIOD_MS, 0, line_y);
            assert(lost.sprint_loss_confirmed == (frame >= 11));
            assert(lost.state != ROUTE_FINISHED && !lost.stop_pending);
        }
        assert(timed_out.index == 32 && timed_out.state == ROUTE_FOLLOW &&
               timed_out.failure == ROUTE_FAILURE_NONE);
    }

    for (unsigned frame = 1; frame <= LINE_CONFIRM_SAMPLES; ++frame) {
        now += CONTROL_PERIOD_MS;
        route_update_pose(&p, center, 24 + .3f * frame, 0, now, 0, line_y);
        assert(p.index == (frame < LINE_CONFIRM_SAMPLES ? 31 : 32));
    }
    assert(p.state == ROUTE_FOLLOW && route_is_stop_sprint(&p));
}

/* 单路中心线必须独立走满 1 cm，中断及非中心单路不能拼接。 */
static void check_triangle_center_entry(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 3;
    p.origin_cm = 63;
    route_set_speed(&p, 65, 65);
    for (unsigned i = 0; i <= 20; ++i) {
        uint16_t mask = i == 9 ? 0x0400 : 0x0100;
        route_update_pose(&p, gray_classify(mask, false, 0), 113 + .1f*i, 0, 2*i+2, 0, 0);
        if (i < 20 || !GRAY_IGNORE_S9) assert(p.state == ROUTE_FOLLOW);
    }
    if (GRAY_IGNORE_S9) assert(p.state == ROUTE_EXECUTING && !p.triangle_x_corrected);
}

/* 第 5 步到达实车的约 30 cm 失线边界。关停开关后仍要先捕线再重锚。 */
static void check_triangle_exit_loss_switch(void)
{
    RoutePlanner p;
    route_init(&p, route, route_count, NULL, NULL);
    route_start(&p, 0, 0);
    p.index = 5;
    p.line_exit_heading_rad = 0;
    route_set_speed(&p, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S);
    const GrayObservation blank = gray_classify(0, false, 0);
    const GrayObservation center = gray_classify(0x0180, false, 0);
    RoutePlanner recovery = p;
    recovery.state = ROUTE_RECOVERING;
    route_update_pose(&recovery, blank, NAVIGATION_RECOVERY_CM + .1f, 0,
                      NAVIGATION_RECOVERY_MS + 2U, 0, 0);
    assert(recovery.state == (LINE_LOSS_STOP_ACTIVE ? ROUTE_FAILED : ROUTE_RECOVERING));
    route_update_pose(&p, blank, POSE_BOUNDED_LOSS_CM + .1f, 0,
                      POSE_BOUNDED_LOSS_MS + 2U, 0, 0);
    if (LINE_LOSS_STOP_ACTIVE) {
        assert(p.state == ROUTE_FAILED && p.failure == ROUTE_FAILURE_EXIT_LOST);
        return;
    }
    assert(p.index == 5 && p.state == ROUTE_FOLLOW && p.failure == ROUTE_FAILURE_NONE);
    float captured = POSE_BOUNDED_LOSS_CM + .1f;
    for (unsigned frame = 1; frame <= LINE_CONFIRM_SAMPLES; ++frame) {
        captured += .16f;
        route_update_pose(&p, center, captured, 0, POSE_BOUNDED_LOSS_MS + 2U * (frame + 1U), 0, 0);
        assert(p.index == 5);
    }
    assert(p.state == ROUTE_CLEARING);
    route_update_pose(&p, center, captured + 2.1f, 0, POSE_BOUNDED_LOSS_MS + 30U, 0, 0);
    assert(p.index == 6 && p.state == ROUTE_FOLLOW && p.origin_cm == captured);
}

void test_triangle_exit_recovery(void);

int main(int argc, char **argv)
{
    bool blind = argc > 1 && !strcmp(argv[1], "blind");
    bool drift = argc > 1 && !strcmp(argv[1], "drift");
    bool shifted_corner = argc > 1 && !strcmp(argv[1], "shifted");
    bool early = shifted_corner || (argc > 1 && !strcmp(argv[1], "early"));
    bool glare = argc > 1 && !strcmp(argv[1], "glare");
    bool last_gap = argc > 1 && !strcmp(argv[1], "last_gap");
    bool last_arm = argc > 1 && !strcmp(argv[1], "last_arm");
    bool full = last_arm || last_gap || glare || drift || early || blind || (argc > 1 && !strcmp(argv[1], "full"));
    bool field = argc > 1 && !strcmp(argv[1], "field");
    if (field && ESC_ENABLED) return 2;
    full |= field;
    bool eight_exit = argc > 1 && !strcmp(argv[1], "eight_exit");
    bool triangle = argc > 1 && !strcmp(argv[1], "triangle");
    if (triangle || eight_exit) {
        test_triangle_exit_recovery();
        if (triangle) {
            printf("PASS triangle link and exit scheme=%d fan=%d ignore_s9=%d\n",
                   ROUTE_SCHEME_SELECT, ESC_ENABLED, GRAY_IGNORE_S9);
            return 0;
        }
        Scores recovery = {0};
        for (int model = SCALED; model <= FRICTION; ++model)
            for (int w = 0; w < 3; ++w)
                for (int side = -1; side <= 1; side += 2)
                    simulate((Trial){.model = model, .width = 2 + .5*w, .scale = 1,
                                     .exit_bias = side * 6.0}, &recovery);
        printf("half-track scheme=%d fan=%d laps=%u/%u max_exit=%.2f outer=%.2f capture=%.2f\n",
               ROUTE_SCHEME_SELECT, ESC_ENABLED, recovery.count - recovery.failures, recovery.count,
               recovery.max_exit, recovery.max_outer, recovery.max_capture);
        if (recovery.failures) return 1;
        if (!ESC_ENABLED) return 0;
        check_blind_return_direction();
        /* 近似 DAP 的下环外扩和短接距离。横移取假设值，检查整个出口和首次见线。
         * 无横移时另验现用固件能找回外侧的线，不拿超窗交接冒充捕线。 */
        Scores wide = {0};
        for (int run = 0; run <= 1; run++)
            for (int w = 0; w < 3; w++)
                for (int slip = LINE_LOSS_STOP_ACTIVE ? 12 : 0; slip <= (LINE_LOSS_STOP_ACTIVE ? 18 : 27); slip++)
                    simulate((Trial){.model = ROLLING, .width = 2 + .5*w, .scale = 1, .wide_lower = true,
                                     .second_run = run, .lower_slip = slip,
                                     .check_direct = slip >= 12 && slip <= 18}, &wide);
        printf("wide lower scheme=%d laps=%u/%u outer=%.2f capture=%.2f\n", ROUTE_SCHEME_SELECT,
               wide.count-wide.failures, wide.count, wide.max_outer, wide.max_capture);
        if (wide.failures) return 1;
        for (int i = 29; i <= 31; ++i)
            assert(route[i].cruise_speed == 150 && route[i].turn_speed == 150);
        check_eight_return_capture();
        check_triangle_center_entry();
        check_triangle_exit_loss_switch();
    }
    bool stress = argc > 1 && !strcmp(argv[1], "stress");
    if (argc > 1 && !full && !stress && !eight_exit && strcmp(argv[1], "smoke"))
        return 2;
    int failed = 0;
    int first_model = eight_exit ? ROLLING : field ? FIELD : stress ? FRICTION : SCALED;
    int last_model = eight_exit ? ROLLING : field || (drift && !ESC_ENABLED) ? FIELD : FRICTION;
    for (int model = first_model; model <= last_model; model++) {
        Scores a = {0};
        if (stress) {
            /* 组合误差与不同地面种子。仅改变物理模型和传感器数据。 */
            for (int i = 0; i < 1792; i++) {
                Trial t = {.model = model,
                           .seed = i + 1,
                           .width = 2 + .5 * (i % 3),
                           .offset = i % 5 * .5 - 1,
                           .yaw = ((i / 5) % 3 - 1) * .03,
                           .gap_shift = (i % 4 - 1) * .25,
                           .phase = (i % 7 - 3) * .75,
                           .scale = 1 + ((i / 3) % 3 - 1) * .01,
                           .lag = .003,
                           .bias = (i % 2 ? -.005 : .005),
                           .mismatch = (i / 2 % 2 ? -.01 : .01)};
                simulate(t, &a);
            }
        } else {
            int n = full || eight_exit ? 1 : 0;
            for (int width = 0; width < 3; width++)
                for (int offset = -n; offset <= n; offset++)
                    for (int yaw = -n; yaw <= n; yaw++)
                        for (int j = 0; j <= (eight_exit ? (LINE_LOSS_STOP_ACTIVE ? 4 : 7) : full && model >= FRICTION ? 2 : 0); j++) {
                            Trial t = {.model = model,
                                       .check_direct = argc <= 1 || !strcmp(argv[1], "full") ||
                                                       !strcmp(argv[1], "smoke"),
                                       .last_gap = last_gap, .last_arm = last_arm,
                                       .glare = glare,
                                       .slow_eight_yaw = eight_exit,
                                       .return_offset = eight_exit && j <= 4 ? (j - 3) * 3 : 0,
                                       .exit_slip = eight_exit && j > 4 ? (j - 1) * 3 : 0,
                                       .drift = drift,
                                       .early_corner = early,
                                       .shifted_corner = shifted_corner,
                                       .seed = full || eight_exit ? j : width,
                                       .width = 2 + .5 * width,
                                       .offset = n ? offset : width - 1,
                                       .yaw = n ? yaw * .03 : (1 - width) * .03,
                                       .scale = 1};
                            if (blind) {
                                for (t.obstruction = 1; t.obstruction <= 4; t.obstruction++)
                                    simulate(t, &a);
                            } else
                                simulate(t, &a);
                        }
        }
        unsigned ok = a.count - a.failures;
        if (a.failures)
            failed = 1;
        double n = ok ? ok * 1000. : 1.;
        printf("%s suite=%s scheme=%d fan=%d model=%d laps=%u/%u mean=%.3f range=%.3f..%.3f grid=%.3f "
               "jog=%.3f eight=%.3f fallback=%u max_grid=%.2f max_jog=%.2f max_cross=%.2f max_exit=%.2f outer=%.2f capture=%.2f\n",
               a.failures ? "FAIL" : "PASS", argc > 1 ? argv[1] : "smoke", ROUTE_SCHEME_SELECT, ESC_ENABLED,
               model, ok, a.count, a.time / n, a.fastest * .001, a.slowest * .001, a.grid_ms / n,
               a.jog_ms / n, a.eight_ms / n, a.fallback, a.max_grid, a.max_jog, a.max_cross, a.max_exit, a.max_outer, a.max_capture);
    }
    return failed;
}
