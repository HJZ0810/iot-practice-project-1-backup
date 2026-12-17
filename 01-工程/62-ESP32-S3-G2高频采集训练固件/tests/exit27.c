#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <assert.h>
#include <math.h>
static car_config_t c;
static line_output_t tick(line_follower_t *f,int mask,float yaw,int sprint){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=4.6f,.wheel_delta_mm=yaw*.013526f,
        .gyro_valid=true,.yaw_dps=yaw,.sprint=sprint,.race_patch=true};
    return line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
}
static void release(int side){
    line_follower_t f={0};
    for(int k=0;k<500;k++)tick(&f,24,0,1);
    for(int k=0;k<40;k++)tick(&f,side>0?96:6,65*side,1);
    float change=0,prev=f.steering,rear=f.split_cmd,peak=0;
    for(int i=0;i<55;i++){
        int mask=i<5?(side>0?48:12):i<11?24:i<20?(side>0?12:48):i<34?24:i<44?(side>0?16:8):24;
        line_output_t o=tick(&f,mask,(i<12?70-5*i:i<28?-18:4)*side,1);
        float wheel=(o.left_duty-o.right_duty)/100;
        change+=fabsf(o.steering-prev)+fabsf(wheel-rear);
        prev=o.steering;rear=wheel;
        peak=fmaxf(peak,-side*o.steering);
        assert(!o.brake && o.left_duty<=100 && o.right_duty<=100);
    }
    assert(change<1.45f && peak<.18f);
    printf("exit %+d variation %.4f reverse %.4f\n",side,change,peak);
}
static void boost(void){
    line_follower_t f={0};
    for(int k=0;k<500;k++)tick(&f,24,0,1);
    f.duty=65;f.rejoin_pending=true;f.rejoin_boost=true;f.center_credit=0;f.boost_ready_s=0;
    int steps=0;
    while(f.duty<99.9f && steps<200){tick(&f,24,0,1);steps++;}
    assert(steps*5<=365 && steps*5>=200);
    printf("settled rejoin 65 to 100 = %dms\n",steps*5);
}
int main(void){
    settings_defaults(&c);c.track_accel_pct_s=50;c.imu_gain_pct=100;c.track_diff_assist_pct=30;
    release(-1);release(1);boost();
}
