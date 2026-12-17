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
    m->fixed_ir=true;m->ir_repeat=true;
    mission_input_t i={.imu_ok=true,.encoders_ok=true,.yaw_deg=725,.cruise_duty=pct};
    for(int d=0;d<2000;d++) {
        i.track=d<60 ? 24 : d<85 ? 255 : side<0 ? 24 : d<155 ? 0 : d<180 ? 255 : 24;
        i.ms=5*d; i.distance_mm=d;
        mission_output_t o=mission_update(m,c,i);
        assert(!o.fire_addr);
        if(m->phase==CAR_BRAKE) {
            assert(m->target_side==side && o.brake && o.steering==0);
            if(side>0)assert(d==155+c->bar_min_mm && m->b_verified);
            if(side<0 && c->cross_straight_q==2) assert(d==164);
            return i;
        }
        assert(!o.brake && !o.turn_left_pct && !o.turn_right_pct);
        if(side>0 && d>=85 && d<155)assert(!m->target_side && !m->shot_count);
    }
    assert(0); return i;
}

static inline unsigned arc_line(const arc_model_t *v)
{
    unsigned mask=0;
    float y=v->y+180*sinf(v->theta);
    for(int k=0;k<8;k++)if(fabsf(y+(k-3.5f)*10*cosf(v->theta))<9.4f)mask|=1U<<k;
    return mask;
}

static inline void arc_test(int side,int forward,int reverse,int pct,float lag,float bias,float coast)
{
    car_config_t c;settings_defaults(&c); c.mode=1;
    assert(c.cross_straight_q==2 && c.pair_forward_q==3 && c.pair_reverse_q==2 && c.cross_forward_q==4);
    if(side<0) c.cross_forward_q=forward; else c.pair_forward_q=forward;
    c.pair_reverse_q=reverse;
    assert(!settings_validate(&c));
    mission_t m;
    mission_input_t i=arc_start(&m,&c,side,pct);
    arc_model_t p={.lag=lag,.bias=bias,.braking=.025f,.velocity={coast,coast}};
    int frames=0,legs=0,last=0,stopped=0,return_frames=0;
    float left[3]={0},right[3]={0},yaw=0;
    unsigned last_ms=0;
    for(int t=5;t<35000 && mission_pivoting(&m);t+=5) {
        i.ms+=5;
        i.track=arc_line(&p);
        arc_leg_t n=m.arc.leg;
        int phase=m.phase;
        float l0=i.pivot_left_mm,r0=i.pivot_right_mm;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"FAULT %s side=%d fwd=%d rev=%d pct=%d lag=%.2f bias=%.2f leg=%d yaw=%.2f xy=%.1f,%.1f sensor=%.1f mask=%x t=%d\n",
            m.fault,side,forward,reverse,pct,lag,bias,n,i.yaw_deg-725,p.x,p.y,p.y+180*sinf(p.theta),i.track,t);
        assert(m.phase!=CAR_FAULT && !o.speed_mm_s);
        if(m.phase==CAR_IR_HOLD)yaw=i.yaw_deg-725;
        if(o.fire_addr) {
            assert(o.fire_addr==(side<0?c.left_addr:c.right_addr));
            assert(o.first_frame==(!frames) && m.shot_count==1);
            assert(frames ? i.ms-last_ms==(unsigned)c.ir_repeat_ms : o.steering*side>0 && o.brake);
            frames++;last_ms=i.ms;
            if(phase==CAR_RECENTER)return_frames++;
        }
        if(o.turn_left_pct || o.turn_right_pct) {
            assert(m.phase!=CAR_FOLLOW && n!=ARC_CENTER);
            int dir=o.turn_left_pct>0?1:-1;
            if(dir!=last)assert(stopped>=180);
            assert(dir==(n==ARC_OUT?1:-1));
            assert(o.steering==(n==ARC_REVERSE ? -side:side));
            if(n==ARC_RETURN && side>0)assert(o.turn_left_pct<=o.turn_right_pct && o.turn_right_pct<0);
            if(n==ARC_REVERSE)assert(o.steering*side<0 && dir<0);
            last=dir;stopped=0;legs|=1<<n;
        }else stopped+=5;
        if(m.phase==CAR_FOLLOW)assert(n==ARC_CENTER && o.brake && !o.steering && i.wheels_still);
        arc_tick(&p,&i,o);
        if(n<=ARC_RETURN && phase!=CAR_BRAKE) {
            left[n]+=i.pivot_left_mm-l0;right[n]+=i.pivot_right_mm-r0;
        }
    }
    assert(m.phase==CAR_FOLLOW && m.rejoining && m.shot_count==1 && m.ir_active && frames>3 && return_frames);
    assert(legs==7 || (side<0 && legs==5 && yaw<=-44));
    float q=250.f*1570/7575;
    assert(fabsf((side<0?right[0]:left[0])-q*forward)<7);
    assert(fabsf(m.pose_y-p.y)<.1f);
    if(side<0)assert(-right[2]<=q*c.cross_search_q && -left[1]<=q*c.cross_reverse_q &&
                    fabsf(i.yaw_deg-725)<4 && yaw<=-30);
    else assert(fabsf(right[1]+q*reverse)<7 && -left[2]<=q*c.pair_search_q &&
                left[2]<right[2] && right[2]<0 && fabsf(i.yaw_deg-725)<fabsf(yaw));
    printf("PASS path side=%+d q=%d/%d pct=%d lag=%.0f bias=%+.2f L/R=%.1f/%.1f reverse=%.1f/%.1f return=%.1f/%.1f yaw=%.2f rejoin=%.2f frames=%d\n",
        side,forward,reverse,pct,lag*1000,bias,left[0],right[0],left[1],right[1],left[2],right[2],yaw,i.yaw_deg-725,frames);
}
