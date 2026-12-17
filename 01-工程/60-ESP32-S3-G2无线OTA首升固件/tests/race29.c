#include "race_nav.h"
#include "mission.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
static car_config_t c;
static line_output_t step(line_follower_t *s,int mask,float speed,float yaw,int req,int race){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.race_patch=race,.sprint=race && req>=80,.odometry_valid=true,
        .gyro_valid=true,.yaw_dps=yaw,.traveled_mm=.005f*speed,.wheel_delta_mm=.013526f*yaw};
    line_output_t o=line_follow_with_feedback(s,&c,mask,raw,5,.005f,req,true,fb);
    assert(isfinite(o.left_duty) && isfinite(o.right_duty));
    assert(o.left_duty<=req+.01f && o.right_duty<=req+.01f);
    return o;
}
static void settle(line_follower_t *s,int req){
    for(int i=0;i<500;i++)step(s,24,980,0,req,1);
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.track_diff_assist_pct=30;c.imu_gain_pct=100;
    c.track_width_channels=2;c.track_width_tolerance=2;c.gate_max_mm=600;
    line_follower_t f={0};settle(&f,100);
    int bridges=0;
    for(int i=0;i<30;i++){
        int mask=i<10?255:i<12?24:i<14?128:255;
        line_output_t out=step(&f,mask,1000,0,100,1);
        bridges+=out.bridging;
    }
    printf("Double stripe, 10 ms centre and 10 ms edge: %d/30 bridge frames\n",bridges);
    f=(line_follower_t){0};settle(&f,100);bridges=0;
    for(int i=0;i<28;i++){
        int mask=i<10?255:i<12?24:i==12?128:255;
        line_output_t out=step(&f,mask,1000,0,100,1);
        bridges+=out.bridging;
    }
    printf("Double stripe, 15 ms mixed gap: %d/28 bridge frames, PWM %.1f\n",bridges,f.duty);
#ifndef BASELINE
    assert(bridges==28 && f.duty>99);
#endif
    for(int i=0;i<20;i++)step(&f,24,1000,0,100,1);
    assert(!f.patch_active);
    for(int i=0;i<15;i++)step(&f,128,1000,80,100,1);
    assert(!step(&f,0,1000,80,100,1).bridging);
    f=(line_follower_t){0};settle(&f,100);
    f.duty=65;f.rejoin_pending=true;f.rejoin_boost=true;f.center_credit=0;f.boost_ready_s=0;
    int count=0;
    while(f.duty<99.9f && count<200){step(&f,24,970,0,100,1);count++;}
    printf("Settled rejoin 65 to 100: %d ms\n",count*5);
#ifndef BASELINE
    assert(count*5<305);
#endif
    for(int req=90;req<=100;req+=10){
        f=(line_follower_t){0};settle(&f,req);
        float speed=1000,high=0;
        for(int i=0;i<500;i++){
            line_output_t o=step(&f,24,speed,0,req,1);
            float v=.5f*(o.left_duty+o.right_duty)*11.35f;
            speed+=.05f*(v-speed);
            high=fmaxf(speed,high);
        }
        printf("Straight model %d%%: peak %.1f final %.1f mm/s, PWM %.2f\n",req,high,speed,f.duty);
#ifndef BASELINE
        if(req==100)assert(speed>=1085 && speed<=1114);
        else assert(f.duty>=89.95f && f.straight_trim==0);
#endif
        for(int i=0;i<200;i++)step(&f,24,980,0,req,1);
        assert(f.duty>=req-.05f);
    }
#ifndef BASELINE
    for(int i=0;i<100;i++)step(&f,24,1140,0,100,1);
    assert(f.straight_trim>0);
    step(&f,192,1100,65,100,1);
    assert(f.straight_trim==0);
    puts("PASS stripe boundary, real loss, settled acceleration, speed trim and corner release");
#endif
}
