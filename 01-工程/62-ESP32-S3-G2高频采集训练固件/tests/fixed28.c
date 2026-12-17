#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <assert.h>
#include <math.h>
static car_config_t c;
static void tick28(line_follower_t *f,int mask,float yaw,int sprint){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=5,.wheel_delta_mm=yaw*.013526f,
        .gyro_valid=true,.yaw_dps=yaw,.sprint=sprint,.race_patch=true};
    line_output_t o=line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
    assert(o.left_duty<=100 && o.right_duty<=100);
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.imu_gain_pct=100;c.track_diff_assist_pct=30;
    for(int fast=0;fast<2;fast++){
        line_follower_t f={0};
        int t=0;
        while(f.duty<99.9f && t<3000){tick28(&f,24,0,fast);t+=5;}
        assert(t<3000);
        printf("sprint %d launch 0 to 100 = %d ms\n",fast,t);
        for(int i=0;i<30;i++)tick28(&f,24,0,fast);
        for(int i=0;i<15;i++)tick28(&f,i<5?48:i<10?96:192,70,fast);
        for(int i=0;i<10;i++)tick28(&f,0,70,fast);
        float low=f.duty;
        for(int i=0;i<120;i++){
            tick28(&f,i<3?96:i<8?48:24,i<10?70-6*i:0,fast);
            low=fminf(low,f.duty);
        }
        printf("50ms loss then centered: minimum %.1f, final %.1f\n",low,f.duty);
    }
#ifndef OLD_VERSION
    course_profile_t p={.id=13,.verified=true,.marked=true,.start_mm=265,.count=99,
        .patch_count=2,.patches={{2734,'B'},{7700,'A'}}};
    for(int i=0;i<99;i++){
        int j=i%50;
        p.turn[i]=(j>=13 && j<25)||(j>=31 && j<42)?46:0;
    }
    race_nav_t s;
    race_nav_start(&s,&p);
    s.sprint=true;
    assert(s.seeded && s.direction==1 && s.position==265);
    course_run_t r={.mode=TRACK_MAP};
    int locks=0,curves=0;
    for(int i=0;i<3960;i++){
        int k=((265+i*5)%9900)/100;
        float yaw=p.turn[k]*1000.f/230/2.70526f;
        course_guidance_t g=race_nav_update(&s,&r,&p,100,true,.005f,5,
            nav_turn_mm(5,yaw*.013526f,yaw,.005f,true),(line_observation_t){.mask=24,.width=2},1000);
        if(r.phase==COURSE_LOCKED)locks++;
        if(g.pace_lock && g.blend>.2f && g.road_dps>30)curves++;
        assert(s.direction==1 && s.position>=0 && s.position<9900);
    }
    printf("marked origin 265 mm: locked %d/3960, active curve %d, finish %.1f mm\n",locks,curves,s.position);
    assert(locks>3300 && curves>900 && fabsf(s.position-265)<180);
    for(int i=0;i<45;i++){
        course_guidance_t g=race_nav_update(&s,&r,&p,100,false,.005f,0,0,(line_observation_t){0},1000);
        assert(!g.blend && !g.pace_lock);
    }
    assert(!s.seeded && !s.direction && !s.confidence);
    p.marked=false;
    race_nav_start(&s,&p);
    assert(!s.seeded && !s.direction);
    puts("PASS two laps, invalid odometry releases fixed start, unmarked start remains free");
#endif
}
