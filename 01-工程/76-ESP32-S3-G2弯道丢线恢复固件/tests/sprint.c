#include "mission.h"
#include "race_nav.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
static line_output_t tick(line_follower_t *f,int mask,float yaw,int trusted,int fast) {
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=5,.wheel_delta_mm=yaw*.013526f,
        .gyro_valid=true,.yaw_dps=yaw};

    fb.sprint=fast;
    fb.pace_lock=trusted;
    fb.road_dps=trusted?70:0;

    return line_follow_with_feedback(f,&c,mask,raw,5,.005f,100,true,fb);
}

static void geometry(int dir){
    course_profile_t p={.verified=true,.id=13,.count=99,.turn={0,2,2,2,1,1,1,1,1,1,1,5,18,44,44,44,48,49,48,48,48,48,46,40,25,5,4,4,5,12,24,50,50,50,53,53,45,45,53,53,42,40,16,4,4,4,4,2,2,2,0,0,0,0,1,1,1,1,0,0,2,10,32,42,43,43,43,52,52,52,52,52,48,31,13,6,6,6,6,14,44,44,44,49,49,49,49,53,53,52,40,25,14,6,4,3,2,0,0}};
    race_nav_t n;
    race_nav_start(&n,&p);
    n.sprint=true;
    course_run_t r={.mode=TRACK_MAP};
    int active=0,bend=0,straight=0;
    for(int i=0;i<5940;i++){
        int k=((dir>0?17:81)+dir*(i/20)+3*99)%99;
        float delta=dir*5.f*p.turn[k]/230.f;
        course_guidance_t g=race_nav_update(&n,&r,&p,100,true,.005f,5,delta,
            (line_observation_t){.mask=24,.width=2},1000);
        if (!g.pace_lock) continue;
        active++;
        if (fabsf(g.road_dps)>40) {assert(dir*g.road_dps>0);bend++;}
        if (fabsf(g.road_dps)<10) straight++;
    }
    printf("course 13 direction %+d: trusted %d/5940, curve %d, straight %d\n",dir,active,bend,straight);
    assert(active>2000 && bend>600 && straight>600);
    for(int i=0;i<50;i++){
        course_guidance_t g=race_nav_update(&n,&r,&p,100,false,.005f,0,0,(line_observation_t){0},1000);
        assert(!g.pace_lock && !g.blend);
    }
}
static float exit_command(int side,int fast,int mapped){
    line_follower_t q={0};
    for(int i=0;i<260;i++)tick(&q,24,0,0,fast);
    for(int i=0;i<32;i++)tick(&q,side>0?96:6,70*side,0,fast);
    float sum=0,variation=0,prev=q.steering,last_split=q.split_cmd;
    for(int i=0;i<36;i++){
        int mask=i<4?(side>0?48:12):i<10?24:i<17?(side>0?12:48):i<24?24:i<30?(side>0?16:8):24;
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        float yaw=side*(i<12 ? 58-4*i:i<22 ? -22:9);
        line_feedback_t fb={.odometry_valid=true,.traveled_mm=5,.wheel_delta_mm=yaw*.013526f,
            .gyro_valid=true,.yaw_dps=yaw,.sprint=fast,.pace_lock=mapped,.map_blend=mapped?.78f:0};
        line_output_t o=line_follow_with_feedback(&q,&c,mask,raw,5,.005f,100,true,fb);
        assert(!o.brake && o.left_duty<=100 && o.right_duty<=100);
        float split=(o.left_duty-o.right_duty)/100;
        variation+=fabsf(o.steering-prev)+fabsf(split-last_split);
        last_split=split;
        prev=o.steering;
        sum+=fabsf(o.steering)+fabsf(split);
    }
    printf("side %+d sprint %d map %d command variation %.3f\n",side,fast,mapped,variation);
    return sum/36;
}
int main(void) {
    settings_defaults(&c);c.track_accel_pct_s=80;
    mission_t m;mission_reset(&m);m.ignore_white=true;

    m.continuous_line=true;

    for(int i=0;i<=40;i++)mission_count_race_lap(&m,&c,(mission_input_t){.track=i<40?24:0,.ms=5*i,.distance_mm=5*i,.imu_ok=true});
    printf("gap routed to white gate = %d\n",m.lap.phase==LAP_WHITE);
    line_follower_t f={0};int launch=0;
    for(int j=1;j<=430;j++){tick(&f,24,0,0,1);if(!launch && f.duty>=99.9f)launch=j*5;}
    printf("straight ramp 100 = %d ms (simulated odometry)\n",launch);
    for(int k=0;k<18;k++)tick(&f,k<6?48:k<12?96:192,70,1,1);
    line_follower_t other=f;
    for(int j=0;j<16;j++){tick(&f,0,70,1,1);tick(&other,0,70,0,1);}
    printf("80 ms edge loss: mapped %.1f, fallback %.1f\n",f.duty,other.duty);
    fflush(stdout);
    if(m.lap.phase==LAP_WHITE || f.duty<99 || launch>970)return 1;
    assert(other.duty<96);
    line_follower_t stale=f;
    uint8_t empty=0;
    line_feedback_t no_imu={.odometry_valid=true,.traveled_mm=5,.sprint=true,.pace_lock=true};
    tick(&stale,0,70,1,1);
    line_follow_with_feedback(&stale,&c,0,&empty,1,.005f,100,true,no_imu);
    assert(!stale.pace_carry && stale.duty<100);
    line_follower_t bad=f;
    tick(&bad,0,70,0,1);
    assert(!bad.pace_carry && bad.duty<100);
    tick(&bad,0,70,1,1);
    assert(!bad.pace_carry);
    for(int i=0;i<12;i++)tick(&f,0,70,1,1);
    assert(!f.pace_carry && f.duty<99);
    for(int j=0;j<1100;j++)tick(&f,0,70,1,1);
    assert(tick(&f,0,70,1,1).exhausted);
    for(int side=-1;side<=1;side+=2){
        geometry(side);
        float a=exit_command(side,0,0),b=exit_command(side,1,0),d=exit_command(side,1,1);
        printf("exit %+d steering + split: original %.3f, free %.3f, map %.3f\n",side,a,b,d);
        fflush(stdout);
        assert(b<a && d<a);
    }
    puts("PASS sprint: short loss, lock veto, timeout, mirrored exits and signed map replay");
    return 0;
}
