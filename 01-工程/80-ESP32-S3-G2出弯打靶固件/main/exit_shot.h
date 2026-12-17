#pragma once
#include "mission.h"
#include "marker_hints.h"
#include <math.h>

// This observer never commands the wheels. Use continuous gyro yaw so small
// steering corrections on a straight cannot by themselves arm a new shot.
typedef struct {
    float heading, origin;
    unsigned lap, target;
    uint32_t stable_from;
    bool ready, bending, settling;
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
        const mission_t *m,marker_hints_t h,unsigned cm,bool step_valid)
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
    float angle=fabsf(yaw-p->heading);
    if(angle>=55) p->bending=true;
    if(p->target && angle>12) p->target=0; // Straight ended before the set point.
    if(p->bending){
        if(fabsf(in->yaw_dps)>22 || angle<50){
            p->settling=false;
            return 0;
        }
        if(!p->settling){
            p->settling=true;
            p->stable_from=in->ms;
        }
        if(in->ms-p->stable_from<25) return 0;
        p->settling=p->bending=false;
        p->heading=yaw;
        p->origin=d;
        p->target=exit_marker(h,d-m->lap.lap_origin_mm);
    }
    if(!p->target || d-p->origin<10.f*cm) return 0;
    unsigned target=p->target;
    p->target=0;
    if(m->phase!=CAR_FOLLOW || m->lap.phase!=LAP_CLEAR ||
       (m->seen_targets&(1U<<(target-1))))return 0;
    return target;
}
