#include "arc_model.h"

static void run_pair(int pct, int mask, int repeat)
{
    car_config_t c; settings_defaults(&c); c.mode=1; c.pair_reverse_q=1;
    mission_t m; mission_input_t i=arc_start(&m,&c,1,pct);
    m.ir_repeat=repeat;
    arc_model_t v={.lag=.075f,.braking=.025f};
    float peak[3]={0},start=0;
    unsigned t0=i.ms;
    for (int n=0;n<4000 && mission_pivoting(&m);n++) {
        i.ms+=5;
        i.track=m.phase==CAR_RECENTER ? mask : 0;
        arc_leg_t leg=m.arc.leg;
        if (leg==ARC_RETURN)start=m.arc.origin[0];
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"pair %d fault=%s leg=%d\n",pct,m.fault,leg);
        assert(m.phase!=CAR_FAULT);
        if (leg<=ARC_RETURN)peak[leg]=fmaxf(peak[leg],fmaxf(fabsf(o.turn_left_pct),fabsf(o.turn_right_pct)));
        arc_tick(&v,&i,o);
    }
    assert(m.phase==CAR_FOLLOW && m.rejoining && m.shot_count==1);
    for(int j=0;j<3;j++)assert(peak[j]==pct);
    float reverse=start-i.pivot_left_mm;
    assert(reverse>100 && reverse<=1000.f*c.left_ticks_rev/c.left_ticks_per_m && fabsf(i.yaw_deg-m.entry_deg)<5);
    unsigned duration=i.ms-t0;
    i.distance_mm=m.rejoin_mm; i.yaw_dps=0;
    for(int d=0;d<510;d++){
        i.track=mask==0 && d<445 ? 0 : d<480 ? 255 : 24;
        i.ms+=5;i.distance_mm+=1;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_FOLLOW && m.shot_count==1 && !m.lap_count && !m.patch.bars);
        assert(!o.brake && o.speed_mm_s>0 && fabsf(o.steering)<=.72f);
        assert(m.rejoining==(d<484));
        if(!repeat || !m.rejoining)assert(!o.fire_addr);
    }
    assert(!m.ir_active && (repeat || m.frame_count==1));
    printf("PASS pair 3/1/4, slider=%d%%, peak=%.0f/%.0f/%.0f, return=%.1f mm, time=%u ms, start=%02x, repeat=%d, black to line\n",
        pct,peak[0],peak[1],peak[2],reverse,duration,mask,repeat);
}
int main(void){
    int pct[]={20,50,70,100};
    for(int j=0;j<4;j++) {
        run_pair(pct[j],0,1);
        run_pair(pct[j],255,0);
        run_pair(pct[j],24,1);
    }
}
