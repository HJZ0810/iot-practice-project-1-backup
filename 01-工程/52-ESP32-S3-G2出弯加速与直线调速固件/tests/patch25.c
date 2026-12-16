#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
static line_output_t step(line_follower_t *f,int mask,int diff,int duty,int test){
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=4,.gyro_valid=true,.sprint=diff && duty>=80};
    fb.race_patch=test;
    return line_follow_with_feedback(f,&c,mask,raw,5,.005f,duty,diff,fb);
}
static int run(int diff,int duty,int white,int test){
    line_follower_t f={0};
    for(int i=0;i<550;i++)step(&f,24,diff,duty,test);
    float low=f.duty;
    int brake=0;
    for(int i=0;i<43;i++){
        int mask=i>=40?24:white?0:i<14?252:i<33?255:0;
        line_output_t o=step(&f,mask,diff,duty,test);
        low=fminf(low,fmaxf(o.left_duty,o.right_duty));
        brake+=o.brake;
    }
    printf("diff=%d request=%d %s race=%d min_outer=%.1f brake_frames=%d\n",diff,duty,white?"white":"black+white",test,low,brake);
    return !brake && low>duty-1;
}
int main(void){
    settings_defaults(&c);
    c.track_accel_pct_s=50;c.track_width_channels=2;c.track_width_tolerance=2;c.gate_max_mm=600;
    for(int laps=1;laps<=8;laps++) {
        c.race_laps=laps;c.lap_length_mm=9900;
        mission_t m;mission_reset(&m);
        m.first_white=m.race_through=true;
        mission_race_start(&m);
        for(int x=0;x<=9900*laps;x+=5) {
            int d=x%9900;
            mission_count_race_lap(&m,&c,(mission_input_t){.distance_mm=x,.ms=x,
                .imu_ok=true,.course_turn_deg=x*360.f/9900,.track=d<120||d>9700?0:d>2700&&d<2900?255:24});
            assert(!m.parking && m.lap_count==(unsigned)(x/9900));
            assert(m.phase==(x==9900*laps ? CAR_FINISHED:CAR_FOLLOW));
        }
    }
    course_profile_t p={.verified=true,.id=13,.count=99,.patch_count=2,.patches={{2734,'B'},{7700,'A'}}};
    race_nav_t n={.direction=1,.position=2620,.confidence=80,.sprint=true};
    race_nav_stripe(&n,&p,24,true,5);
    race_nav_stripe(&n,&p,255,true,5);
    assert(n.correction==0);
    race_nav_stripe(&n,&p,255,true,5);
    assert(n.correction>0 && n.correction<=75);
    n.position=5400;n.correction=0;
    race_nav_stripe(&n,&p,24,true,900);
    race_nav_stripe(&n,&p,255,true,9);
    assert(!n.correction);
    puts("PASS lap 1..8 incl. patch at finish, bounded mark correction");
    for(int side=0;side<2;side++){
        line_follower_t g={0};
        for(int i=0;i<550;i++)step(&g,24,1,100,1);
        int bridge=0;
        for(int i=0;i<48;i++){
            int mask=i<6?255:i==6?(side?128:1):i<27?0:255;
            line_output_t o=step(&g,mask,1,100,1);
            bridge+=o.bridging;
        }
        printf("stripe + 5ms edge + blank: active %d/48 outer %.1f\n",bridge,g.duty);
        fflush(stdout);
        if (bridge<48 || g.duty<99)return 2;
        for(int i=0;i<15;i++)step(&g,24,1,100,1);
        for(int i=0;i<20;i++)step(&g,side?128:1,1,100,1);
        assert(!step(&g,0,1,100,1).bridging);
    }
    int ok=1;
    for(int i=0;i<2;i++)for(int j=0;j<2;j++)for(int k=0;k<2;k++)
        ok&=run(i,j?100:50,k,1);
    assert(!run(1,100,0,0));
    if(!ok)return 1;
    line_follower_t f={0};
    for(int i=0;i<500;i++)step(&f,24,1,100,1);
    for(int i=0;i<1200;i++)step(&f,(i%2)?0:255,1,100,1);
    line_output_t out=step(&f,0,1,100,1);
    assert(out.brake || out.exhausted);
    puts("PASS short patches, practice isolation, sustained loss");
    return 0;
}
