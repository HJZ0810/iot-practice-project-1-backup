#include "arc_model.h"
#include "mission.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static car_config_t config(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.mode=1;
    return c;
}

static void course(int a,int b,int map)
{
    car_config_t c=config(); c.lap_length_mm=5000;
    c.left_addr=map?2:1;c.right_addr=3-c.left_addr;
    mission_t m;mission_reset(&m);m.fixed_ir=true;m.ir_repeat=true;
    mission_input_t i={.imu_ok=true,.encoders_ok=true,.wheels_still=true};
    arc_model_t vehicle={.lag=.075f,.braking=.025f};
    unsigned frames=0;
    for (i.ms=5;i.ms<60000 && m.phase!=CAR_FINISHED;i.ms+=5) {
        int d=(int)i.distance_mm;
        int slot=(d-500)/1500,offset=d-500-slot*1500;
        i.track=24;
        if(offset>=0 && offset<495) {
            if(slot==a && offset<25) i.track=255;
            if(slot==b) i.track=offset<25 || offset>=470?255:0;
            if(slot!=a && slot!=b && offset<445) i.track=0;
        }
        if(mission_pivoting(&m)) i.track=arc_line(&vehicle);
        i.map_bridge=map && !i.track && !mission_pivoting(&m);
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT) fprintf(stderr,"route fault %s at %d\n",m.fault,d);
        assert(m.phase!=CAR_FAULT && m.phase!=CAR_PARTIAL);
        if (o.fire_addr){
            int want=slot==a ? c.left_addr:c.right_addr;
            assert((slot==a || slot==b) && o.fire_addr==want);
            if (slot==b)assert(m.b_verified && offset>=470);
            frames++;
        }
        if(!mission_pivoting(&m) && o.speed_mm_s>0) i.distance_mm+=1;
        if(mission_pivoting(&m)) arc_tick(&vehicle,&i,o);
        else {
            if (m.rejoining && i.pivot_drift_mm!=0) i.distance_mm+=fmaxf(0,m.return_drift);
            if(m.rejoining) i.yaw_deg+=fminf(.15f,fmaxf(-.15f,m.entry_deg-i.yaw_deg));
            vehicle=(arc_model_t){.lag=.075f,.braking=.025f};
            i.pivot_left_mm=i.pivot_right_mm=i.pivot_drift_mm=0;
            i.yaw_dps=0;i.wheels_still=true;
        }
    }
    assert(m.phase==CAR_FINISHED && m.lap_count==1 && m.shot_count==2 && frames==m.frame_count && frames>10 && m.b_verified);
}
int main(void)
{
    for(int a=0;a<3;a++)for(int b=0;b<3;b++)if(a!=b)
        for(int map=0;map<2;map++)course(a,b,map);
    puts("PASS pivot 12 complete runs, 6 patch orders, 2 address draws, 445 mm gap and second bar");
}
