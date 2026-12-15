#pragma once
#include "mission.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>

typedef struct {
    float lag,bias,braking,velocity[2],steer,x,y,theta;
    int rest;
} arc_model_t;

static inline void arc_tick(arc_model_t *p,mission_input_t *i,mission_output_t o)
{
    const float dt=.005f;
    float u[2]={o.turn_left_pct,o.turn_right_pct};
    assert(u[0]*u[1]>=0 && (!o.brake || !(u[0] || u[1])));
    if(i->cruise_duty) assert(fabsf(u[0])<=i->cruise_duty+.001f && fabsf(u[1])<=i->cruise_duty+.001f);
    for(int k=0;k<2;k++) {
        float target=copysignf(fmaxf(0,fabsf(u[k])-9)*12*(1+(k?-1:1)*p->bias),u[k]);
        float tau=o.brake ? p->braking : .060f;
        p->velocity[k]+=dt/(dt+tau)*(target-p->velocity[k]);
    }
    p->steer+=dt/(dt+p->lag)*(.57f*o.steering-p->steer);
    float dl=p->velocity[0]*dt,dr=p->velocity[1]*dt;
    float ds=.5f*(dl+dr);
    float da=(.86f*ds*tanf(p->steer)+.14f*(dl-dr))/155;
    p->x+=ds*cosf(p->theta+.5f*da);
    p->y+=ds*sinf(p->theta+.5f*da);
    p->theta+=da;
    i->yaw_dps=da*57.29578f/dt; i->yaw_deg+=i->yaw_dps*dt;
    i->pivot_left_mm+=dl; i->pivot_right_mm+=dr;
    i->pivot_drift_mm=.5f*(i->pivot_left_mm+i->pivot_right_mm);
    p->rest=fabsf(dl)+fabsf(dr)<.006f ? p->rest+5 : 0;
    i->wheels_still=p->rest>=120;
}

static inline mission_input_t arc_start(mission_t *m,car_config_t *c,int side,int pct)
{
    mission_reset(m);
    m->fixed_ir=true;
    mission_input_t i={.imu_ok=true,.encoders_ok=true,.yaw_deg=725,.cruise_duty=pct};
    for(int d=0;d<120;d++) {
        i.track=d<60 ? 24 : d<85 ? 255 : side<0 ? 24 : 0;
        i.ms=5*d; i.distance_mm=d;
        mission_output_t o=mission_update(m,c,i);
        if(m->target_side) {
            assert(m->target_side==side && m->phase==CAR_BRAKE && o.brake && o.steering==0);
            assert(d==(side>0 ? 89 : 87));
            return i;
        }
    }
    assert(0); return i;
}

static inline void arc_test(int side,int mm,int deg,int pct,float lag,float bias,float coast)
{
    car_config_t c;settings_defaults(&c); c.mode=1;
    assert(c.aim_advance_mm==70 && c.right_aim_advance_mm==70 && c.target_advance_mm==50);
    if(side<0) c.aim_advance_mm=mm; else c.right_aim_advance_mm=mm;
    c.pivot_left_deg=-deg;c.pivot_right_deg=deg;
    assert(!settings_validate(&c));
    mission_t m;
    mission_input_t i=arc_start(&m,&c,side,pct);
    arc_model_t p={.lag=lag,.bias=bias,.braking=.025f,.velocity={coast,coast}};
    int frames=0,legs=0,last=0,stopped=0;
    float angle=0,max_forward=0;
    for(int t=5;t<35500 && mission_pivoting(&m);t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"FAULT %s side=%d mm=%d deg=%d duty=%d lag=%.2f bias=%.2f leg=%d yaw=%.2f ds=%.1f first=%.1f reverse=%.1f t=%d\n",
            m.fault,side,mm,deg,pct,lag,bias,m.arc.leg,i.yaw_deg-725,i.pivot_drift_mm,m.arc.first_mm,m.arc.reverse_mm,t);
        assert(m.phase!=CAR_FAULT && !o.speed_mm_s);
        if(o.fire_addr) {
            assert(o.brake && i.wheels_still && !frames);
            angle=side*(i.yaw_deg-725);
            assert(fabsf(angle-deg)<=2.01f && m.arc.leg==ARC_TARGET);
            frames++;
        }
        if(o.turn_left_pct || o.turn_right_pct) {
            int dir=o.turn_left_pct>0?1:-1;
            if(dir!=last)assert(stopped>=180);
            int n=m.arc.leg;
            assert(dir==(n==ARC_ORIGIN ? m.arc.origin_dir : n%2 ? -1:1));
            int steer=n==0||n==5 ? side : n==1||n==4 ? -side : 0;
            assert(o.steering*steer>=-.001f);
            if(steer) assert(steer*(fabsf(o.turn_left_pct)-fabsf(o.turn_right_pct))>=-.001f);
            else assert(fabsf(fabsf(o.turn_left_pct)-fabsf(o.turn_right_pct))<.01f);
            last=dir; stopped=0;legs|=1<<n;
        } else stopped+=5;
        arc_tick(&p,&i,o);
        max_forward=fmaxf(max_forward,i.pivot_drift_mm);
    }
    assert(frames==1 && m.rejoining && m.phase==CAR_FOLLOW && m.lap_count==0);
    assert(m.arc.target_mm>=c.target_advance_mm-2 && fabsf(i.yaw_deg-725)<=4.01f && fabsf(i.pivot_drift_mm)<=10);
    if(mm==70 && deg==45) assert((legs&63)==63);
    printf("PASS arc side=%+d lead=%d target=%d deg=%d duty=%d lag=%.0f bias=%+.2f actual=%.1f reverse=%.1f approach=%.1f heading=%.2f home=(%.1f,%.1f) mm yaw=%+.2f\n",
        side,mm,c.target_advance_mm,deg,pct,lag*1000,bias,m.arc.first_mm,m.arc.reverse_mm,m.arc.target_mm,angle,p.x,p.y,i.yaw_deg-725);
}
