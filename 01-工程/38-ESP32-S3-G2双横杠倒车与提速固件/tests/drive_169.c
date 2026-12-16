#include "arc_model.h"
#include <string.h>

// Inject faults only after the selected leg actually starts moving.
static void guard(int side,int leg,int fault)
{
    car_config_t c;settings_defaults(&c);c.mode=1;
    mission_t m;mission_input_t i=arc_start(&m,&c,side,40);
    arc_model_t p={.lag=.07f,.braking=.025f};
    for(int t=0;t<18000;t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase!=CAR_FAULT);
        arc_tick(&p,&i,o);
        if((int)m.arc.leg!=leg || fabsf(o.turn_left_pct)<12) continue;
        int dir=o.turn_left_pct<0 ? -1 : 1;
        switch(fault) {
            case 0:i.encoders_ok=false; break;
            case 1:i.imu_ok=false; break;
            case 2:i.yaw_deg=NAN; break;
            case 3:i.pivot_right_mm=NAN; break;
            case 4:i.pivot_left_mm-=dir*4; break;
            case 5:i.pivot_right_mm-=dir*4; break;
            case 6:i.pivot_drift_mm=50; break;
            case 7:i.yaw_deg=m.arc.start_yaw-dir*o.steering*9; break;
            case 8:i.ms+=c.max_run_s*1000U; break;
            case 9:i.pivot_right_mm+=dir*22; i.pivot_left_mm=m.arc.origin[0]; break;
        }
        i.ms+=5; o=mission_update(&m,&c,i);
        if(m.phase!=CAR_FAULT || !o.brake)fprintf(stderr,"side=%d leg=%d test=%d phase=%d brake=%d fault=%s\n",side,leg,fault,m.phase,o.brake,m.fault?m.fault:"none");
        assert(m.phase==CAR_FAULT && o.brake && !o.turn_left_pct && !o.turn_right_pct && !o.fire_addr);
        return;
    }
    assert(0);
}

static void throttle(int side, int leg)
{
    car_config_t c;settings_defaults(&c);c.mode=1;
    mission_t m;mission_input_t i=arc_start(&m,&c,side,50);
    arc_model_t p={.lag=.08f,.braking=.025f};
    for(int t=0;t<18000;t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        arc_tick(&p,&i,o);
        if((int)m.arc.leg!=leg || fmaxf(fabsf(o.turn_left_pct),fabsf(o.turn_right_pct))<15) continue;
        i.cruise_duty=12; i.ms+=5;
        o=mission_update(&m,&c,i);
        assert(!o.brake && fabsf(o.turn_left_pct)<=12 && fabsf(o.turn_right_pct)<=12);
        i.ms+=5;i.imu_ok=false;i.imu_recovering=true;
        assert(mission_update(&m,&c,i).brake);
        i.ms+=5;i.imu_ok=true;i.imu_recovering=false;i.wheels_still=false;
        assert(mission_update(&m,&c,i).brake);
        i.wheels_still=true; i.yaw_dps=0;
        for(int k=0;k<48;k++) {
            i.ms+=5;
            assert(mission_update(&m,&c,i).brake && m.phase!=CAR_FAULT);
        }
        return;
    }
    assert(0);
}
static void jam_after_travel(int side)
{
    car_config_t c;settings_defaults(&c);c.mode=1;
    mission_t m;mission_input_t i=arc_start(&m,&c,side,40);
    arc_model_t p={.lag=.075f,.braking=.025f};
    for(int t=0;t<9000;t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.arc.leg==(side>0?ARC_REVERSE:ARC_RETURN) && m.arc.checkpoint[0]+m.arc.checkpoint[1]>=80) {
            for(int n=0;n<90;n++) {
                i.ms+=5;i.pivot_left_mm-=1;i.pivot_drift_mm-=.5f;i.yaw_deg+=side*.1f;
                o=mission_update(&m,&c,i);
                if(m.phase==CAR_FAULT) {
                    assert(o.brake && !strcmp(m.fault,"pivot_stall") && !o.fire_addr);
                    printf("PASS side=%+d mid-reverse wheel jam stopped\n",side);
                    return;
                }
            }
            assert(0);
        }
        arc_tick(&p,&i,o);
    }
    assert(0);
}
int main(void)
{
    jam_after_travel(-1); jam_after_travel(1);
    for(int side=-1;side<=1;side+=2)for(int leg=0;leg<=ARC_RETURN;leg++) {
        if (side<0 && leg==ARC_REVERSE) continue;
        for(int n=0;n<10;n++)guard(side,leg,n);
        throttle(side,leg);
        printf("PASS side=%+d leg=%d: 10 cutoffs, throttle reduction and IMU pause\n",side,leg);
    }
}
