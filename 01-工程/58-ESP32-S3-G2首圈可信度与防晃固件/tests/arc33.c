#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <assert.h>
#include <math.h>
static car_config_t c;
static line_output_t tick(line_follower_t *f, int mask, float yaw, int mode){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=5.25f,.wheel_delta_mm=yaw*.013526f,
        .gyro_valid=mode!=1,.yaw_dps=yaw,.sprint=true,.race_patch=true};
    if(mode==2) {fb.pace_lock=true;fb.course_curvature=.17f;fb.road_dps=70;}
    if(mode==3) fb.hint=(line_hint_t){.mask=mask,.direction=1};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
    assert(isfinite(o.steering) && fabsf(o.steering)<=1.001f && !o.exhausted);
    assert(o.left_duty<=100 && o.right_duty<=100 && o.left_duty>=0 && o.right_duty>=0);
    return o;
}
static void bend(int side, int mode) {
    line_follower_t f={0};
    for(int i=0;i<500;i++) tick(&f,24,0,mode);
    for(int i=0;i<50;i++) tick(&f,side>0?192:3,side*90,mode);
    for(int i=0;i<20;i++) tick(&f,side>0?48:12,side*(91-i*1.65f),mode);
    for(int i=0;i<14;i++) tick(&f,side>0?48:12,side*(58-i*1.6f),mode);
    printf("arc %+d mode %d retained %.3f split %.3f duty %.1f\n",side,mode,side*f.steering,side*f.split_cmd,f.duty);
    fflush(stdout);
    if(mode==0 || mode==3){
        assert(side*f.steering>.075f && side*f.steering<.20f);
        assert(side*f.split_cmd>.035f && f.duty>99);
    }
    for(int i=0;i<65;i++)tick(&f,24,i<10?side*(35-i*3):0,mode);
    assert(fabsf(f.steering)<.065f && fabsf(f.split_cmd)<.045f);
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.imu_gain_pct=100;c.track_diff_assist_pct=30;
    for(int mode=0;mode<4;mode++){bend(1,mode);bend(-1,mode);}
    puts("PASS long arc, steady shoulder, centre release, with and without hint, map and sensor fallback");
}
