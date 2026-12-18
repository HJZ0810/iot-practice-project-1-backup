#pragma once
#include "mission.h"
#include "marker_hints.h"
#include <math.h>

// This observer never commands the wheels. Use continuous gyro yaw so small
// steering corrections on a straight cannot by themselves arm a new shot.
typedef struct {
    float heading, origin, travel[2];
    float axis, trigger_yaw, projection_loss, progress;
    unsigned lap, target, set_mm;
    bool axis_valid;
    uint32_t quiet_ms,outer_ms;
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

// The first and third bends flank the opposite straight. A missed shot
// cannot change the slot. Retain lap order for older free-form layouts.
static inline unsigned exit_distance_cm(marker_hints_t h,unsigned target,const car_config_t *c)
{
    if(target!=1 && target!=2) return 0;
    unsigned pos=target==1?h.a:h.b;
    bool first=opposite_layout(h) ? pos<h.c : target==(h.a<h.b?1U:2U);
    return first?c->exit_shot_cm:c->exit_second_cm;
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
    // At the same curvature, angular rate scales with forward speed.
    // Keep the pre-turn tangent comparable to the 100% reference.
    float scale=(in->cruise_duty>=EXIT_PREVIEW_DUTY && in->cruise_duty<90) ?
        in->cruise_duty*.01f : 1.f;
    if(!p->bending){
        if(rate>=18.f*scale) p->bending=true;
        else p->heading=yaw;
    }
    bool started=false;
    if(p->bending){
        float angle=fabsf(yaw-p->heading);
        if(!p->crossed){
            // A countersteer after a short quiet interval is still this exit.
            // Keep the lock across it, but discard an overlong request on the next bend.
            if(angle>=25.f || (angle>=3.f && d-p->origin>350.f && rate>=18.f*scale)) p->target=0;
            if(angle>=c->exit_min_deg && angle<=c->exit_max_deg){
                p->crossed=started=true;
                p->origin=d;
                p->outer_ms=0;
                p->travel[0]=p->travel[1]=0;
                p->target=exit_marker(h,d-m->lap.lap_origin_mm);
                p->progress=p->projection_loss=0;
                p->trigger_yaw=yaw;
                p->axis=p->heading+copysignf(90.f,yaw-p->heading);
                p->axis_valid=true;
                p->set_mm=10U*exit_distance_cm(h,p->target,c);
            } else if(angle>c->exit_max_deg) p->crossed=true; // Ignore reverse re-entry.
        }
        // Quiet time only rearms the next turn. It never delays this shot.
        if(rate>=16.f*scale) p->quiet_ms=0;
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
        // Project forward movement on the outgoing tangent. Small angle
        // approximation to 1-cos(error), capped at 25 deg for noisy input.
        float e=fminf(25.f,fabsf(yaw-p->axis));
        p->projection_loss+=.5f*(wheel_mm[0]+wheel_mm[1])*e*e*.00015231f;
    }
    float diff=p->travel[0]-p->travel[1],turn=yaw-p->trigger_yaw;
    // 155 mm effective wheel separation. Only remove the part of the
    // outer-wheel arc supported by both gyro and encoder sign/magnitude.
    float arc=turn*diff>0 ? fminf(.5f*fabsf(diff),1.35263f*fabsf(turn)) : 0;
    float outer=fmaxf(p->travel[0],p->travel[1]);
    p->progress=fmaxf(p->progress,outer-fminf(arc,22.f)-p->projection_loss);
    // Measure the small delay introduced by arc correction relative to the
    // original outside-wheel trigger. Never let a preview authorize IR.
    if(!p->outer_ms && outer>=p->set_mm) p->outer_ms=in->ms;
    if(p->progress<p->set_mm) return 0;
    unsigned target=p->target;
    p->target=0;
    if(m->phase!=CAR_FOLLOW || m->lap.phase!=LAP_CLEAR ||
       (m->seen_targets&(1U<<(target-1))))return 0;
    return target;
}

// Rotation alone may begin shortly before the measured gate. Estimate a
// short approach from yaw rate when the requested distance is nearly zero.
// The observer above remains the only source of confirmed trigger events.
static inline int exit_preview(const exit_shot_t *p,mission_input_t *in,
        const mission_t *m,marker_hints_t h,const car_config_t *c)
{
    if(!p->ready || m->phase!=CAR_FOLLOW || m->lap.phase!=LAP_CLEAR ||
       in->cruise_duty<EXIT_PREVIEW_DUTY || in->exit_target || !in->imu_ok || !in->encoders_ok) return 0;
    unsigned target=p->target;
    float remaining=p->set_mm-p->progress;
    if(!target){
        if(!p->bending || p->crossed) return 0;
        float delta=in->yaw_deg-p->heading;
        float missing=c->exit_min_deg-fabsf(delta);
        if(missing<=0 || missing>9 || delta*in->yaw_dps<=0 || fabsf(in->yaw_dps)<16) return 0;
        float seconds=missing/fabsf(in->yaw_dps);
        if(seconds>.065f) return 0;
        float lead=seconds*fminf(1800.f,fmaxf(650.f,in->exit_speed_mm_s));
        target=exit_marker(h,in->distance_mm-m->lap.lap_origin_mm+lead);
        remaining=lead+10.f*exit_distance_cm(h,target,c);
        in->aim_axis=p->heading+copysignf(90.f,delta);
        in->axis_valid=true;
    }
    if(!target || remaining>50.f || (m->seen_targets&(1U<<(target-1)))) return 0;
    return target==1?-1:1;
}
