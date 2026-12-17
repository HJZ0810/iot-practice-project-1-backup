#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
static line_output_t tick(line_follower_t *f,int mask,float yaw,int fast,int valid) {
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=valid,.traveled_mm=5,.wheel_delta_mm=yaw*.013526f,
        .gyro_valid=valid,.yaw_dps=yaw,.sprint=fast,.race_patch=true};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
    assert(isfinite(o.steering) && o.left_duty<=100 && o.right_duty<=100);
    return o;
}
static void check(int side){
    line_follower_t f={0};
    for(int i=0;i<500;i++)tick(&f,24,0,1,1);
    for(int i=0;i<100;i++)tick(&f,side>0?48:12,62*side,1,1);
    assert(!f.sway_s && !f.yaw_flip_s);
    for(int i=0;i<35;i++)tick(&f,24,-68*side,1,1);
    assert(!f.sway_s && f.yaw_flip_s>0 && f.duty>99);
    for(int i=0;i<28;i++)tick(&f,24,64*side,1,1);
    printf("yaw side %+d, second reversal, PWM %.2f, remaining %.3f\n",side,f.duty,f.sway_s);
    fflush(stdout);
    assert(f.sway_s>0 && f.duty>=89.95f && f.duty<99);
    line_follower_t copy=f;
    uint8_t center[5]={24,24,24,24,24};
    line_feedback_t bend={.odometry_valid=true,.traveled_mm=5,.gyro_valid=true,
        .yaw_dps=64*side,.sprint=true,.race_patch=true,.pace_lock=true,
        .course_curvature=.16f*side,.road_dps=64*side};
    line_follow_with_feedback(&copy,&c,24,center,5,.005f,100,true,bend);
    assert(!copy.sway_s && !copy.yaw_flip_s);
    copy=f;
    tick(&copy,24,0,1,0);
    assert(!copy.sway_s && !copy.yaw_flip_s);
    copy=f;tick(&copy,255,0,1,1);
    assert(!copy.sway_s && !copy.yaw_flip_s);
    copy=f;tick(&copy,24,0,0,1);
    assert(!copy.sway_s && !copy.yaw_flip_s);
    for(int i=0;i<160;i++)tick(&f,24,0,1,1);
    assert(!f.sway_s && f.duty>99);
    // Reproduce an edge sweep shortly after returning from the opposite side.
    for(int i=0;i<18;i++)tick(&f,side>0?(i<6?48:i<12?96:192):(i<6?12:i<12?6:3),60*side,1,1);
    f.last_search_side=-side;f.since_return_s=.11f;
    line_follower_t single=f;
    single.last_search_side=side;
    line_output_t o={0};
    int k=0;
    for(;k<1200 && !o.exhausted;k++){
        float before=f.loss_s;
        o=tick(&f,0,-70*side,1,1);
        line_output_t same=tick(&single,0,-70*side,1,1);
        assert(same.exhausted==o.exhausted);
        if(k<999)assert(!o.exhausted);
        if(o.exhausted){
            assert(before<5.0f && f.loss_s>=5.0f && f.loss_s<5.006f);
            assert(!o.left_duty && !o.right_duty);
        }
    }
    assert(o.exhausted);
    printf("loss protection after %.3f s of loss (%d ms including crossing)\n",f.loss_s,k*5);
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.imu_gain_pct=100;c.track_diff_assist_pct=30;
    check(1);check(-1);
    puts("PASS alternating yaw, single turn, gyro and patch veto, mapped bend veto, 5 s loss timeout");
}
