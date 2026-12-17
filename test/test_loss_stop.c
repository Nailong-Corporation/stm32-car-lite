#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void tick(LineFollow *f, EncoderCounts *c, uint32_t *now, uint8_t line, bool start)
{
    c->left += 3; c->right += 3; *now += 5;
    line_follow_update(f,gray_classify(line,true,0),*c,*now,.005f,start);
}
int main(void)
{
    const RouteStep route_steps[]={{ 0.0f, 1, STOP, 12, 6.0f, 0.0f, true, 0.0f }};
    OdometryCalibration cal={1.0f/(3.14159265359f*ODOMETRY_DISTANCE_SCALE),
        1.0f/(3.14159265359f*ODOMETRY_DISTANCE_SCALE),100,100,10,1,1,true};
    LineFollow f; EncoderCounts c={0}; uint32_t now=0;
    line_follow_init(&f,cal,route_steps,1,NULL,NULL);
    /* 灰度总线故障仍拒绝启动；方框内无线发车进入直行捕线并保持距离为 0。 */
    line_follow_set_gray_health(&f,false);
    tick(&f,&c,&now,0,true); assert(!f.command.enabled && f.state==LINE_IDLE);
    line_follow_set_gray_health(&f,true);
    tick(&f,&c,&now,0,true);
    assert(f.command.enabled && f.start_line_seeking && f.state==LINE_GAP_HOLD);
    assert(f.odometry.distance_cm==0.0f);
    for (unsigned i=0;i<LINE_CONFIRM_SAMPLES;++i)
        tick(&f,&c,&now,0x18,false);
    assert(f.state==LINE_TRACKING && !f.start_line_seeking);
    for (unsigned i=0;i<210;++i) tick(&f,&c,&now,0x18,false);
    #if !ENCODER_CONTROL_ENABLED
    f.correction=10.0f; /* 超时后历史差值必须衰减至零，不可变成负值。 */
#endif
    for (unsigned i=0;i<360 && f.state!=LINE_STOPPED;++i)
        tick(&f,&c,&now,i%2 ? 0 : 0xff,false);
#if LINE_LOSS_STOP_ACTIVE
    assert(f.state==LINE_STOPPED && f.stop_reason==LINE_STOP_LOST);
    assert(f.stop_snapshot.valid);
#else
    /* 超过 400 ms；编码器模式也超过 15 cm；NONE/AMBIGUOUS 切换不会影响开关语义。 */
    assert(f.state==LINE_GAP_HOLD && f.command.enabled);
    assert(isfinite(f.correction));
#if !ENCODER_CONTROL_ENABLED
    assert(fabsf(f.correction)<.001f);
#endif
    for(unsigned i=0;i<LINE_CONFIRM_SAMPLES;++i) tick(&f,&c,&now,0x18,false);
    assert(f.state==LINE_TRACKING && f.command.enabled);
    /* 自动停车关闭时，路径故障、完赛和俯仰请求均由低速接管。 */
#if !AUTO_STOP_ENABLED
    const LineStopReason events[] = {LINE_STOP_ROUTE, LINE_STOP_ROUTE_COMPLETE, LINE_STOP_TILT,
                                    LINE_STOP_ENCODER, LINE_STOP_IMU, LINE_STOP_CALIBRATION};
    for (unsigned i = 0; i < sizeof events / sizeof events[0]; ++i) {
        LineFollow trial = f;
        EncoderCounts trial_counts = c;
        uint32_t trial_now = now;
        line_follow_stop(&trial, events[i]);
        assert(trial.bypassed_stop_reason == events[i] && trial.state != LINE_STOPPED);
        tick(&trial, &trial_counts, &trial_now, 0x18, false);
        assert(trial.command.enabled && trial.state == LINE_TRACKING && trial.stop_reason == LINE_STOP_NONE);
    }
#endif
    line_follow_update(&f,gray_classify(0x18,true,0),c,now+20,.020f,false);
#if AUTO_STOP_ENABLED
    assert(f.state==LINE_STOPPED && f.stop_reason==LINE_STOP_FAULT);
#else
    assert(f.state != LINE_STOPPED && f.bypassed_stop_reason == LINE_STOP_FAULT);
    now += 20U;
    tick(&f, &c, &now, 0x18, false);
    assert(f.command.enabled && f.state == LINE_TRACKING);
    LineFollow manual = f;
    line_follow_stop(&manual, LINE_STOP_REQUEST);
    assert(manual.state == LINE_STOPPED && !manual.command.enabled);
#if ENCODER_CONTROL_ENABLED
    MotorCommand motor;
    assert(speed_control_update(&f.speed, 24, 24, -7, -7, .005f, &motor) && motor.enabled);
    for (unsigned i = 0; i < 180 && f.state != LINE_STOPPED; ++i) {
        now += 5U;
        line_follow_update(&f, gray_classify(0x18, true, 0), c, now, .005f, false);
    }
    assert(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_ENCODER && !f.command.enabled);
#endif
#endif
#endif
#if PRESET_ROUTE_ENABLED && !AUTO_STOP_ENABLED
    /* 末圈冲刺独立停车。短缝、横杠和总线故障均不得累计成全丢线。 */
    const RouteStep sprint[] = {ROUTE_STOP_SPRINT(680, 12)};
    line_follow_init(&f,cal,sprint,1,NULL,NULL);
    for (unsigned i=0;i<4;++i) tick(&f,&c,&now,0x18,i==3);
    assert(f.state == LINE_TRACKING);
    for (unsigned i=0;i<100;++i) tick(&f,&c,&now,0,false);
    tick(&f,&c,&now,0xff,false);
    line_follow_set_gray_health(&f,false);
    for (unsigned i=0;i<200;++i) tick(&f,&c,&now,0,false);
    assert(f.state != LINE_STOPPED && !f.route.sprint_loss_confirmed);
    line_follow_set_gray_health(&f,true);
    for (unsigned i=0;i<100;++i) tick(&f,&c,&now,0,false);
    assert(f.state != LINE_STOPPED);
    for (unsigned i=0;i<100 && f.state!=LINE_STOPPED;++i) tick(&f,&c,&now,0,false);
    assert(f.state == LINE_STOPPED && f.stop_reason == LINE_STOP_LOST);
    assert(!f.command.enabled && !f.route.stop_pending && f.route.state != ROUTE_FINISHED);
    tick(&f,&c,&now,0x18,false);
    assert(f.state == LINE_STOPPED);
#endif
    puts("PASS: loss stop switch, blind-start gate, prolonged loss and recovery/fault");
    return 0;
}
