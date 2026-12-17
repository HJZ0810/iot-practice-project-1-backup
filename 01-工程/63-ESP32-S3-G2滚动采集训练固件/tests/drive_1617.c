#include "arc_model.h"
static void run(int pct,float coast){
    car_config_t c;settings_defaults(&c);c.mode=1;c.pair_reverse_q=1;
    mission_t m;mission_input_t i=arc_start(&m,&c,1,pct);
    arc_model_t v={.lag=.075f,.braking=coast};
    float travel[3]={0};
    for(int n=0;n<4000 && mission_pivoting(&m);n++){
        i.ms+=5;i.track=0;
        int leg=m.arc.leg;
        float l=i.pivot_left_mm,r=i.pivot_right_mm;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"FAIL pct=%d coast=%.3f leg=%d err=%s L=%.2f R=%.2f\n",pct,coast,leg,m.fault,l,r);
        assert(m.phase!=CAR_FAULT);
        if(leg!=(int)m.arc.leg)assert(o.brake && i.wheels_still);
        arc_tick(&v,&i,o);
        if(leg<3)travel[leg]+=leg==1 ? r-i.pivot_right_mm : (leg==0?1:-1)*(i.pivot_left_mm-l);
    }
    assert(m.phase==CAR_FOLLOW && m.rejoining && m.shot_count==1);
    float q=250.f*c.left_ticks_rev/c.left_ticks_per_m;
    printf("PASS duty=%d%% brake=%.0f ms travel=%.1f / %.1f / %.1f mm\n",pct,coast*1000,travel[0],travel[1],travel[2]);
    assert(fabsf(travel[0]-3*q)<9 && fabsf(travel[1]-q)<9 && travel[2]<=4*q && travel[2]>100 && fabsf(i.yaw_deg-m.entry_deg)<5);
}
int main(void){
    setbuf(stdout,NULL);
    int speeds[]={31,33,64,100,20};
    for(int j=0;j<5;j++){
        run(speeds[j],.074f);run(speeds[j],.085f);run(speeds[j],.025f);
    }
}
