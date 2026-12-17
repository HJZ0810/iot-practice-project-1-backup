#pragma once
#include "line_follow.h"
#include "mission.h"
#include <math.h>

// Keep the mission's distance and time limits authoritative. This blend
// only handles a real optical return, never an exhausted search or hard stop.
static inline void white_exit_control(mission_t *m,line_follower_t *f,line_output_t *o,
    const car_config_t *c,float distance,float previous,float dt,float requested)
{
    if (!m->white.active || !o->line.mask || o->exhausted || o->recovering ||
        m->phase!=CAR_FOLLOW || !(dt>0 && dt<=.025f)) return;
    float cap=.01f*c->track_diff_assist_pct;
    if (o->brake) {
        if (f->tracked || !f->reacquire_samples || f->reacquire_samples>=3 || previous<=0) return;
        float duty=fminf(requested,previous);
        float split=fminf(cap,fmaxf(-cap,.22f*m->white.last_steer));
        o->left_duty=duty*(1+fminf(0,split));
        o->right_duty=duty*(1-fmaxf(0,split));
        o->steering=m->white.last_steer;
        o->brake=false;
        return;
    }
    if (!m->white.returned || !m->white.straight) return;
    float d=distance-m->white.first_mm;
    // Return steering to the race PD loop promptly once the line is back.
    float blend=m->white.remembered ? fminf(1,fmaxf(0,(155-d)/110)) :
                                       fminf(1,fmaxf(0,(320-d)/155));
    // Head back toward an outside hit but unload before the opposite
    // shoulder. As the line settles, hand authority back to normal PD.
    float x=o->line.center/3.5f;
    float yaw=fminf(12,fmaxf(-12,m->white.error));
    float trim=.48f*x-.019f*yaw-.0032f*m->white.rate;
    float target=o->steering+blend*(fminf(.49f,fmaxf(-.49f,trim))-o->steering);
    float step=dt*(requested>=80 ? 7.5f : 9.f);
    float steer=m->white.last_steer+fminf(step,fmaxf(-step,target-m->white.last_steer));
    m->white.last_steer=f->steering=o->steering=steer;
    f->wheel_steering+=blend*(steer-f->wheel_steering);
    float duty=fmaxf(o->left_duty,o->right_duty);
    if (duty>0) {
        float split=(o->left_duty-o->right_duty)/duty;
        split+=blend*(.16f*steer-split);
        split=fminf(cap,fmaxf(-cap,split));
        o->left_duty=duty*(1+fminf(0,split));
        o->right_duty=duty*(1-fmaxf(0,split));
        f->rear_assist*=1-blend;
        f->split_cmd*=1-blend;
    }
}
