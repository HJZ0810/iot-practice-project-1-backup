#include "mission.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

int main(void){
 car_config_t c;settings_defaults(&c);c.mode=1;
 int cases=0;
 for(int source=0;source<2;source++)for(int full=0;full<2;full++)
 for(int laps=1;laps<=8;laps++)for(int cm=0;cm<=500;cm++){
    c.lap_source=source;c.finish_extra_cm=cm;
    mission_t m;mission_reset(&m);m.target_laps=laps;m.shot_count=full?2*laps:0;
    mission_input_t i={.track=24,.cruise_duty=70,.encoders_ok=true,.imu_ok=true};
    for(int lap=1;lap<=laps;lap++){
        i.distance_mm=lap*c.lap_length_mm+3.5f;i.ms=lap*13000;
        mission_update(&m,&c,i);assert(m.lap_count==(unsigned)lap);
        assert(m.lap_ms[lap-1]==i.ms);
        if(lap<laps)assert(!m.finish_target_mm && m.phase==CAR_FOLLOW);
    }
    cases++;
    mission_phase_t expected=full?CAR_FINISHED:CAR_PARTIAL;
    if(!cm){assert(m.phase==expected && m.finish_target_mm==0);continue;}
    assert(m.phase==CAR_FOLLOW && m.finish_target_mm==i.distance_mm+10*cm);
    mission_t f=m;mission_input_t bad=i;bad.encoders_ok=false;
    mission_output_t o=mission_update(&f,&c,bad);assert(f.phase==CAR_FAULT && o.brake);
    f=m;bad=i;bad.ms+=1000*c.max_run_s;
    o=mission_update(&f,&c,bad);assert(f.phase==CAR_FAULT && o.brake);
    f=m;bad=i;bad.distance_mm=NAN;
    o=mission_update(&f,&c,bad);assert(f.phase==CAR_FAULT && o.brake);
    i.distance_mm=m.finish_target_mm-.5f;i.ms+=5;i.track=48;
    o=mission_update(&m,&c,i);assert(m.phase==CAR_FOLLOW && m.lap_count==(unsigned)laps &&
        !o.brake && o.speed_mm_s>0 && !o.fire_addr && o.steering>0);
    i.distance_mm+=.5f;i.ms+=5;
    o=mission_update(&m,&c,i);assert(m.phase==expected && o.brake && !o.fire_addr);
    assert(m.lap_count==(unsigned)laps && m.lap_ms[laps-1]==(unsigned)laps*13000);
 }
 printf("PASS %d task2 configurations, 1-8 laps, 0-500 cm, both count modes, completion result, steering, timer, faults\n",cases);
 for(int cm=0;cm<=500;cm++){
    c.lap_source=0;c.finish_extra_cm=cm;
    mission_t m;mission_reset(&m);
    mission_input_t i={.track=24,.cruise_duty=70,.encoders_ok=true,.imu_ok=true};
    for(int x=-100;x<=5050;x+=2){
        i.distance_mm=c.lap_length_mm-60+x;i.ms=15000+x*2;
        i.track=x>=0 && x<40?0:24;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.fire_addr && m.lap_count<=1);
        if(m.phase==CAR_PARTIAL){
            assert(x==(cm*10>50?cm*10:50) && m.lap_ms[0]==15000 && m.lap_count==1);break;
        }
    }
    assert(m.phase==CAR_PARTIAL);
 }
 puts("PASS 501 painted finish cases: distance credited from leading edge, no second lap, clock frozen");
 c.lap_source=1;c.finish_extra_cm=500;
 mission_t m;mission_reset(&m);
 mission_input_t i={.track=24,.cruise_duty=70,.ms=12000,.distance_mm=c.lap_length_mm,.encoders_ok=true};
 mission_update(&m,&c,i);
 for(int x=1;x<1100;x++){
    i.ms+=5;i.distance_mm+=3.5f;
    i.track=x>=50&&x<56?255:x>100?0:24;
    mission_output_t o=mission_update(&m,&c,i);
    assert(!o.fire_addr && m.lap_count==1 && !m.shot_count);
    if(m.phase==CAR_FAULT){assert(o.brake&&!strcmp(m.fault,"line_lost"));break;}
 }
 assert(m.phase==CAR_FAULT);
 puts("PASS extension ignores new events and stops on unrecoverable line loss");
}
