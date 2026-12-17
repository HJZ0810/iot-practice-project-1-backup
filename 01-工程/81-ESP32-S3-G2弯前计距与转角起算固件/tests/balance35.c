#include "race_nav.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static unsigned drive(race_memory_t *m,unsigned lap,int fault,int side)
{
    unsigned used=0;
    for(int i=0;i<2000;i++){
        int mask=i>=120 && i<130 ? 255 : 24;
        bool stable=mask==24;
        if(fault==1 && i==1700) m->rejected=true; // genuine recovery, even if brief
        if(fault==2 && i>=1400 && i<1450) stable=false;
        if(fault==3 && i%5==0) stable=false;
        race_memory_step(m,5,mask,!(fault==4 && i==1600));
        course_guidance_t g={0};
        bool guide=race_memory_guide(m,lap,5,side,.32f*side,990,stable,
            (line_observation_t){.mask=mask},&g);
        if(!lap || !stable || m->rejected) assert(!guide);
        if(guide) {
            assert(g.steer*side>0 && g.blend>0 && !g.locked);
            used++;
        }
    }
    return used;
}

static void memory_check(void)
{
    for(int fault=1;fault<=4;fault++){
        race_memory_t m;
        race_memory_start(&m,10000);
        assert(!drive(&m,0,fault,1));
        assert(!drive(&m,1,0,-1) && !m.approved && !m.updates);
        assert(drive(&m,2,1,-1)>1200);
        assert(!drive(&m,3,0,1) && !m.approved && !m.updates);
        assert(drive(&m,4,0,1)>1600);
        race_memory_start(&m,10000);
        assert(!m.approved && !m.rejected && !m.lap && !m.marks);
    }
    race_memory_t m;
    race_memory_start(&m,10000);
    assert(!drive(&m,0,0,1));
    // No phase shortcut if a lap count is skipped.
    assert(!drive(&m,2,0,1));
    puts("PASS rejected first lap, clean relearn, later failure, skip, reset and both signs");
}

static car_config_t config;
static line_output_t tick(line_follower_t *f,int mask,float yaw,bool enabled)
{
    uint8_t raw[5]={mask,mask,mask,mask,mask};
    line_feedback_t fb={.odometry_valid=true,.traveled_mm=5.25f,.gyro_valid=true,
        .wheel_delta_mm=.013526f*yaw,.yaw_dps=yaw,.race_patch=true,.sprint=true,
        .unmapped_sprint=enabled};
    line_output_t o=line_follow_with_feedback(f,&config,mask,raw,5,.005f,100,true,fb);
    assert(isfinite(o.steering) && fabsf(o.steering)<=1.001f && !o.exhausted);
    assert(o.left_duty>=0 && o.left_duty<=100 && o.right_duty>=0 && o.right_duty<=100);
    return o;
}
static float split(line_output_t o){return fabsf(o.left_duty-o.right_duty);}
static void balance(int side)
{
    int small=side>0?48:12,bend=side>0?96:6,edge=side>0?128:1;
    line_follower_t base={0};
    for(int i=0;i<470;i++)tick(&base,24,0,true);
    line_follower_t a=base,b=base;
    line_output_t old={0},now={0};
    for(int i=0;i<6;i++){
        old=tick(&a,small,0,false);
        now=tick(&b,small,0,true);
    }
    printf("side %d pulse %.3f %.3f split %.3f %.3f\n",side,old.steering,now.steering,split(old),split(now));
    fflush(stdout);
    assert(fabsf(now.steering)<fabsf(old.steering) && split(now)<split(old));
    assert(b.duty>99.9f);
    a=b=base;
    for(int i=0;i<22;i++){
        old=tick(&a,bend,25*side,false);
        now=tick(&b,bend,25*side,true);
        assert(fabsf(now.steering-old.steering)<.001f);
    }
    for(int i=0;i<30;i++){
        old=tick(&a,edge,110*side,false);
        now=tick(&b,edge,110*side,true);
    }
    assert(now.steering*side>.2f && now.steering*side<old.steering*side);
    assert(split(now)<split(old));
    line_follower_t edge_state=b;
    float prior=split(now);
    now=tick(&b,24,110*side,true);
    assert(split(now)<=prior+.01f);
    for(int i=0;i<34;i++)now=tick(&edge_state,0,100*side,true);
    assert(now.recovering);
    puts("PASS centre pulse, full straight, fresh bend, yaw excess, rapid return and loss");
}
int main(void)
{
    memory_check();
    settings_defaults(&config);
    config.imu_gain_pct=100;
    config.track_tight_steer_pct=100;
    config.track_diff_assist_pct=30;
    config.track_accel_pct_s=65;
    config.track_decel_pct_s=80;
    balance(1);
    balance(-1);
}

