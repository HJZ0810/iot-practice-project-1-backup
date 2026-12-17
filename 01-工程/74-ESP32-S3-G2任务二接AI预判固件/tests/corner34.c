#include "line_follow.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
static line_output_t tick(line_follower_t *f,int mask,float yaw,int request,int mode){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=mode!=2,.traveled_mm=5.25f,
        .wheel_delta_mm=.013526f*yaw,.gyro_valid=mode!=1,.yaw_dps=yaw,
        .race_patch=true,.sprint=mode!=3,.pace_lock=mode==4,.road_dps=yaw};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,request,true,fb);
    assert(isfinite(o.steering) && fabsf(o.steering)<=1.001f);
    assert(o.left_duty>=0 && o.left_duty<=request && o.right_duty>=0 && o.right_duty<=request);
    return o;
}
static void check(int side,int mode,int request){
    line_follower_t f={0};
    for(int i=0;i<450;i++)tick(&f,24,0,request,mode);
    assert(f.duty>=request-.1f);
    for(int i=0;i<15;i++)tick(&f,side>0?48:12,15*side,request,mode);
    for(int i=0;i<17;i++)tick(&f,side>0?96:6,45*side,request,mode);
    for(int i=0;i<24;i++)tick(&f,side>0?192:3,68*side,request,mode);
    float corner=f.duty;
    printf("side %+d mode %d request %d corner %.2f\n",side,mode,request,corner);
    fflush(stdout);
    line_follower_t exit=f;
    for(int i=0;i<120;i++)tick(&exit,24,0,request,mode);
    assert(exit.duty>=request-.1f);
    if(mode!=0){assert(corner>request-.1f);return;}
    line_follower_t low=f;
    line_output_t a={0},b={0};
    for(int i=0;i<31;i++){
        a=tick(&f,0,side*119,request,mode);
        b=tick(&low,0,side*55,request,mode);
        assert(!a.exhausted && !b.exhausted && a.recovering && b.recovering);
    }
    printf("high yaw steering %.3f split %.2f, low yaw %.3f split %.2f\n",
      side*a.steering,side*(a.left_duty-a.right_duty),side*b.steering,side*(b.left_duty-b.right_duty));
    fflush(stdout);
    assert(fabsf(corner-fminf(96,request))<.1f);
    assert(side*a.steering>.20f && side*a.steering<side*b.steering-.15f);
    assert(side*(a.left_duty-a.right_duty)>0 && side*(a.left_duty-a.right_duty)<side*(b.left_duty-b.right_duty));
    line_follower_t edge=f;
    line_output_t o=tick(&edge,side>0?128:1,119*side,request,mode);
    assert(side*o.steering<=side*a.steering+.001f);
    for(int i=31;i<90;i++)a=tick(&f,0,side*119,request,mode);
    assert(side*a.steering>.55f);
}
int main(void){
    settings_defaults(&c);c.track_diff_assist_pct=30;c.track_accel_pct_s=50;
    c.track_decel_pct_s=80;c.track_tight_steer_pct=100;c.imu_gain_pct=100;
    for(int side=-1;side<=1;side+=2){
        for(int mode=0;mode<=4;mode++)check(side,mode,100);
        check(side,0,96);
    }
    puts("PASS fast bend ceiling, straight recovery, turn direction, search release and fallback");
}
