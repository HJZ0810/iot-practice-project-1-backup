#pragma once
#include "mission.h"
#include "marker_hints.h"
#include <math.h>

// This observer never commands the wheels. Use continuous gyro yaw so small
// steering corrections on a straight cannot by themselves arm a new shot.
typedef struct {
    float heading, origin, travel[2];
    unsigned lap, target;
    uint32_t quiet_ms;
    bool ready, bending, crossed;
} exit_shot_t;

// Bind the straight once, before measuring the requested distance. Include C
// in the choice and never skip across it to a later A/B. Do not wrap at finish.
static inline unsigned exit_marker(marker_hints_t h,float pos)
{
    int mm=lroundf(pos), mark[]={h.a,h.b,h.c};
    int best=1701;
    unsigned target=0;
    for(unsigned i=0;i<3;i++){
        int ahead=mark[i]-mm;
        if(ahead < -800 || ahead>1700) continue;
        int delta=abs(ahead);
        if(delta<=best){target=delta==best || i==2 ? 0 : i+1;best=delta;}
    }
    return target;
}

static inline unsigned exit_shot_step(exit_shot_t *p,const mission_input_t *in,
        const mission_t *m,marker_hints_t h,const car_config_t *c,
        const float wheel_mm[2],bool step_valid)
{
    float yaw=in->yaw_deg, d=in->distance_mm;
    if(!step_valid || !in->imu_ok || !in->encoders_ok || !isfinite(yaw) ||
       !isfinite(in->yaw_dps) || !isfinite(d) || m->finish_target_mm>0 ||
       m->phase>=CAR_FINISHED || !h.length){
        *p=(exit_shot_t){0};
        return 0;
    }
    if(!p->ready || p->lap!=m->lap_count){
        *p=(exit_shot_t){.ready=true,.lap=m->lap_count,.heading=yaw};
        return 0;
    }
    // Freeze the last pre-turn heading on entry. Detect the first sample
    // inside the window, including while yaw rate is still high.
    float rate=fabsf(in->yaw_dps);
    if(!p->bending){
        if(rate>=18.f) p->bending=true;
        else p->heading=yaw;
    }
    bool started=false;
    if(p->bending){
        float angle=fabsf(yaw-p->heading);
        if(!p->crossed){
            if(angle>=6.f) p->target=0; // Cancel leftover distance from the prior corner.
            if(angle>=c->exit_min_deg && angle<=c->exit_max_deg){
                p->crossed=started=true;
                p->origin=d;
                p->travel[0]=p->travel[1]=0;
                p->target=exit_marker(h,d-m->lap.lap_origin_mm);
            } else if(angle>c->exit_max_deg) p->crossed=true; // Ignore reverse re-entry.
        }
        // Quiet time only rearms the next turn. It never delays this shot.
        if(rate>=16.f) p->quiet_ms=0;
        else if(!p->quiet_ms) p->quiet_ms=in->ms;
        else if(in->ms-p->quiet_ms>=70){
            p->bending=p->crossed=false;
            p->quiet_ms=0;
            p->heading=yaw;
        }
    }
    if(!p->target) return 0;
    if(!started){
        p->travel[0]+=wheel_mm[0];
        p->travel[1]+=wheel_mm[1];
    }
    // Select the greater cumulative travel, not the faster wheel at each tick.
    if(fmaxf(p->travel[0],p->travel[1])<10.f*c->exit_shot_cm) return 0;
    unsigned target=p->target;
    p->target=0;
    if(m->phase!=CAR_FOLLOW || m->lap.phase!=LAP_CLEAR ||
       (m->seen_targets&(1U<<(target-1))))return 0;
    return target;
}
