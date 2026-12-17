#include "arc_model.h"
#include <string.h>
static void set_q(car_config_t *c,const char *key,const char *text){
    size_t count;
    const parameter_t *p=settings_parameters(&count);
    for(size_t k=0;k<count;k++)if(!strcmp(p[k].key,key)){
        assert(settings_parse_quarters(c,p+k,text));
        assert(!settings_parse_quarters(c,p+k,"3.505"));
        assert(!settings_parse_quarters(c,p+k,"-1.5"));
        return;
    }
    assert(0);
}
static void run(int pattern,int pct){
    car_config_t c;settings_defaults(&c); c.mode=1;
    set_q(&c,"pair_forward_q","3.5");
    set_q(&c,"pair_reverse_q","2.40");
    set_q(&c,"pair_search_q","4.00");
    set_q(&c,"cross_straight_q","0.15");
    set_q(&c,"cross_forward_q","2.75");
    assert(!settings_validate(&c) && fabsf(Q_VALUE(&c,cross_straight_q)-.15f)<.001f &&
           fabsf(Q_VALUE(&c,cross_forward_q)-2.75f)<.001f);
    mission_t m;
    mission_input_t i=arc_start(&m,&c,1,pct);
    arc_model_t v={.lag=.075f,.braking=.025f};
    float fwd=0,back=0,ret=0,origin=0;
    unsigned changes=0;
    for(int n=0;n<4000 && mission_pivoting(&m);n++){
        i.ms+=5;i.track=0;
        uint8_t samples[5]={0};
        arc_leg_t leg=m.arc.leg;
        float d=m.arc.origin[0]-i.pivot_left_mm;
        if(leg==ARC_RETURN && m.arc.moving){
            if(d>20 && d<60)i.track=0x18;
            if(d>=85 && d<110)i.track=pattern==0?0xf9:pattern==1?0x78:pattern==2?0xff:pattern==3?0x1c:0;
            if(d>=110 && d<140)i.track=3;
            memset(samples,i.track,sizeof(samples));
            if(pattern==4)samples[2]=0xff;
        }
        i.return_samples=samples;i.return_count=5;
        float last=m.arc.last_steer;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"fail: %s %d %d\n",m.fault,pct,leg);
        assert(m.phase!=CAR_FAULT);
        if(o.brake && !i.wheels_still && last!=o.steering)changes++;
        if(leg!=m.arc.leg){
            assert(i.wheels_still && o.brake);
            if(leg==ARC_OUT){fwd=i.pivot_left_mm;origin=i.pivot_right_mm;}
            if(leg==ARC_REVERSE)back=origin-i.pivot_right_mm;
            if(leg==ARC_RETURN)ret=d;
        }
        arc_tick(&v,&i,o);
    }
    assert(m.phase==CAR_FOLLOW && m.rejoining && changes);
    assert(fabsf(fwd-3.5f*250*1570/7575)<8 && fabsf(back-2.4f*250*1570/7575)<8);
    assert(ret>180 && ret<=207.27f); // Early stripe cannot stop a misaligned car.
    assert((i.yaw_deg-m.entry_deg)>6);
    float residual=i.yaw_deg-m.entry_deg;
    i.return_samples=NULL;i.return_count=0;i.yaw_dps=0;i.distance_mm=m.rejoin_mm;
    for(int d=0;d<530;d++){
        i.yaw_deg=m.entry_deg+residual*fmaxf(0,1-d/120.f);
        i.ms+=5;i.distance_mm+=1;i.track=d<445?0:d<480?255:24;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_FOLLOW && !o.brake && o.speed_mm_s>0 && m.shot_count==1);
        assert(m.rejoining==(d<484));
    }
    printf("PASS mask=%d slider=%d%% 3.50/2.40/4.00 reverse=%.1f mm, white -> bar -> follow\n",pattern,pct,ret);
}
int main(void){
    for(int n=0;n<5;n++){run(n,33);run(n,100);}
}
