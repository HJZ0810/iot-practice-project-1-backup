#include "race_nav.h"
#include "mission.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
static car_config_t c;
static void tick(line_follower_t *f,int mask,float v,float yaw,int req,int race,int valid){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.race_patch=race,.sprint=race && req>=80,.odometry_valid=valid,
        .gyro_valid=valid,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw,.yaw_dps=yaw};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,req,true,fb);
    assert(isfinite(o.left_duty)&&isfinite(o.right_duty)&&o.left_duty<=req+.01f&&o.right_duty<=req+.01f);
}
static void launch_case(int race,int request,int model){
    line_follower_t f={0};
    float v=model?0:1000;
    int top=0,mid=0;
    for(int i=1;i<=500;i++){
        tick(&f,24,v,0,request,race,1);
        if(model)v+=.05f*(fmaxf(0,(f.duty-10)*12.5f)-v);
        if(!mid && f.duty>=request*.5f)mid=5*i;
        if(!top && f.duty>=request-.1f)top=5*i;
    }
    printf("race=%d request=%d speed_model=%d half=%d ms full=%d ms\n",race,request,model,mid,top);
    fflush(stdout);
    assert(top>0);
#ifndef BASELINE
    if(race && request==100)assert(top>=390 && top<=570 && f.launch_spent);
    if(race && request==100 && model){
        f.duty=65;f.rejoin_pending=true;f.rejoin_boost=true;f.center_credit=0;f.boost_ready_s=0;
        for(int i=0;i<110;i++){tick(&f,24,970,0,100,1,1);assert(f.launch_spent);}
    }
#endif
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.track_diff_assist_pct=30;c.imu_gain_pct=100;
    launch_case(1,100,1);launch_case(1,100,0);launch_case(1,60,1);launch_case(0,100,1);
#ifndef BASELINE
    for(int mode=0;mode<6;mode++){
        line_follower_t s={0};
        for(int i=0;i<50;i++)tick(&s,i<20?24:mode==0?255:mode==1?0:mode==2?192:24,
            mode==5?0:500,mode==3 && i>=20?50:0,100,1,mode!=4 || i<20);
        assert(s.launch_spent);
        for(int i=0;i<50;i++){tick(&s,24,800,0,100,1,1);assert(s.launch_spent);}
    }
    puts("PASS one launch per start, stripe, loss, edge, yaw, invalid sensors and stalled encoder");
#endif
}
