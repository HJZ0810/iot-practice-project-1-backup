#include "exit_shot.h"
#include <assert.h>
#include <stdio.h>

static exit_shot_t obs;
static mission_input_t in={.imu_ok=true,.encoders_ok=true,.distance_mm=2100};
static mission_t m;
static car_config_t cfg;
static unsigned step(float yaw,float rate,float left,float right){
    in.yaw_deg=yaw;
    in.yaw_dps=rate;
    in.ms+=5;
    in.distance_mm+=(left+right)/2;
    const float wheel[]={left,right};
    return exit_shot_step(&obs,&in,&m,(marker_hints_t){9900,2500,7450,5000},&cfg,wheel,true);
}
int main(void){
    settings_defaults(&cfg);
    cfg.exit_shot_cm=0;
    for(int sign=-1;sign<=1;sign+=2){
        obs=(exit_shot_t){0};
        assert(!step(32,0,0,0));
        assert(!step(33,8,0,0));
        for(int i=1;i<170;i++) assert(!step(33+sign*i*.5f,100*sign,1,2));
        assert(step(33+sign*85,100*sign,2,2)==1);
        assert(!step(33+sign*86,100*sign,2,2));
        assert(!step(33+sign*84,-60*sign,2,2));
        assert(!step(33+sign*85,60*sign,2,2));
    }
    obs=(exit_shot_t){0};cfg.exit_shot_cm=1;
    assert(!step(0,0,0,0));
    assert(!step(85,90,7,7));
    assert(!step(85.5f,90,6,1));
    assert(!step(86,90,1,6));
    assert(!step(86.5f,90,1,2));
    assert(step(87,90,1,1)==1);
    assert(obs.travel[1]==10 && obs.travel[0]==9);
    obs=(exit_shot_t){0};cfg.exit_shot_cm=0;
    assert(!step(0,0,0,0)); assert(!step(84,70,1,1));
    assert(!step(96,70,1,1)); assert(!step(94,-60,1,1));
    obs=(exit_shot_t){0};
    assert(!step(0,0,0,0));assert(!step(84,100,1,1));
    in.imu_ok=false;assert(!step(85,100,1,1));
    in.imu_ok=true;assert(!step(86,100,1,1));
    puts("PASS frozen entry reference, left/right, 0 cm under high yaw, oscillation, cumulative max distance, upper limit and IMU reset");
}
