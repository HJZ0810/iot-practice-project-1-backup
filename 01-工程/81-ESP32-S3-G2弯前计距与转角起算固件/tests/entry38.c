#include "course.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
static car_config_t c;
static course_profile_t profile;

static line_output_t tick(line_follower_t *f,int mask,int yaw,float split,int map,int side,bool gyro)
{
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.traveled_mm=5,.wheel_delta_mm=.013526f*yaw,.yaw_dps=yaw,
        .gyro_valid=gyro,.odometry_valid=true,.sprint=true,.race_patch=true,.unmapped_sprint=!map,
        .course_locked=map==1,.pace_lock=map==2,.course_curvature=map?.18f*side:0,
        .course_steer=map?.38f*side:0,.road_dps=map?65*side:0,.map_blend=map?.84f:0,
        .entry_pulse=split!=0,.tail_split=split};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
    float peak=fmaxf(o.left_duty,o.right_duty);
    assert(peak<=100 && fminf(o.left_duty,o.right_duty)>=.58f*peak-.001f);
    assert(!o.exhausted && isfinite(o.steering));
    if (!gyro || !split || !mask || mask==255 || o.bridging || o.recovering) assert(!o.tail_active);
    return o;
}
static void run(int side,int map)
{
    line_follower_t f={0};
    course_run_t r={0};
    int edge=side>0?192:3;
    for(int i=0;i<460;i++)tick(&f,24,0,0,0,side,true);
    int pulses=0,first=-1,last=-1;
    float peak=0;
    for(int i=0;i<84;i++){
        line_observation_t line=line_observe(&c,edge,0,false);
        course_guidance_t g={.speed=100,.locked=map==1,.blend=map?.84f:0,.curvature=map?.18f*side:0};
        if(map) g=course_tail(&r,g,true,true,.005f,line,f.steering,1000,true);
        else g=course_guidance(&r,&profile,100,true,true,.005f,5,0,line,f.steering,1000);
        line_follower_t saved=f;
        line_output_t a=tick(&saved,edge,38*side,0,map,side,true);
        line_output_t b=tick(&f,edge,38*side,g.split,map,side,true);
        assert(a.steering==b.steering && a.brake==b.brake);
        assert(fabsf(fmaxf(a.left_duty,a.right_duty)-fmaxf(b.left_duty,b.right_duty))<.001f);
        if(b.tail_active){
            if(!pulses)first=i;
            pulses++;last=i;
            assert(side*b.tail_delta>.01f && side*b.tail_delta<=.1901f);
            peak=fmaxf(peak,fabsf(b.tail_delta));
        }
    }
    printf("side %+d map %d first %d last %d active %d peak %.3f\n",side,map,first,last,pulses,peak);
    fflush(stdout);
    assert(pulses>0 && last-first<38 && first>=(map?3:5));
    for(int i=0;i<30;i++){
        line_output_t hot=tick(&f,edge,125*side,.19f*side,map,side,true);
        if(i>6)assert(!hot.tail_active);
    }
    assert(!tick(&f,side>0?48:12,100*side,.19f*side,map,side,true).tail_active);
    tick(&f,edge,25*side,.19f*side,map,side,false);
    tick(&f,255,20*side,.19f*side,map,side,true);
    tick(&f,0,20*side,.19f*side,map,side,true);
}
static void cooldown(void)
{
    course_run_t r={0};
    for(int i=0;i<160;i++){
        int mask=i<18?6:i<28?3:i==28?0:i<54?24:3;
        line_observation_t line=line_observe(&c,mask,0,false);
        course_guidance_t g=course_guidance(&r,&profile,100,mask!=0,true,.005f,5,0,line,mask==24?0:-.38f,1000);
        if(i<18 || (i>=28 && i<122))assert(g.split==0);
        if(i==24 || i==136)assert(g.split<0);
        if(i==28)assert(!r.tail_armed);
    }
}
static void recatch(int side)
{
    line_follower_t f={0};
    int edge=side>0?128:1;
    for(int i=0;i<450;i++)tick(&f,24,0,0,0,side,true);
    for(int i=0;i<30;i++)tick(&f,edge,60*side,0,0,side,true);
    for(int i=0;i<35;i++)tick(&f,0,90*side,0,0,side,true);
    for(int i=0;i<10;i++)tick(&f,edge,100*side,0,0,side,true);
    assert(f.catch_s>0 && f.catch_yaw>85);
    line_follower_t same=f,fast=f;
    line_output_t a={0},b={0},h={0};
    for(int i=0;i<16;i++){
        same.catch_yaw=30;
        a=tick(&f,edge,38*side,0,0,side,true);
        b=tick(&same,edge,38*side,0,0,side,true);
        h=tick(&fast,edge,110*side,0,0,side,true);
    }
    printf("side %+d return steer %.3f vs %.3f, high %.3f\n",side,a.steering,b.steering,h.steering);
    fflush(stdout);
    assert(f.catch_s>0 && side*(a.steering-b.steering)>.025f);
    assert(side*((a.left_duty-a.right_duty)-(b.left_duty-b.right_duty))>1);
    assert(side*(a.steering-h.steering)>0);
}
int main(void){
    settings_defaults(&c);c.track_diff_assist_pct=30;c.tail_peak_pct=75;c.imu_gain_pct=100;
    c.track_tight_steer_pct=100;c.track_accel_pct_s=50;c.track_steer_rate=560;
    cooldown();
    for(int s=-1;s<=1;s+=2){
        for(int m=0;m<3;m++)run(s,m);
        recatch(s);
    }
    puts("PASS timed differential on both sides, locked and blended maps, cooldown, return, dropout and gyro fallback");
}
