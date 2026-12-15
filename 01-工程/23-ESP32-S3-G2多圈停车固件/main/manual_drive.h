#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "turn_control.h"

// Held U-turn, released by manual lease expiry or a stop event.
typedef struct {
    float origin_deg, best_deg, travel[2];
    uint32_t progress_ms;
} uturn_t;

typedef struct {
    float steering, limit, split, trim;
    bool spin;
    const char *stop;
} manual_plan_t;

static inline manual_plan_t manual_plan(uturn_t *u,int direction,int duty,float mix,
    uint32_t ms,bool sensors_ok,float yaw,float rate,float left_mm,float right_mm)
{
    if (direction>=-1 && direction<=1)
        return (manual_plan_t){.steering=direction,.limit=fabsf((float)duty),.split=direction*mix};
    if (!sensors_ok || !isfinite(yaw) || !isfinite(rate))
        return (manual_plan_t){.stop="turn_sensor"};
    float side=direction>0 ? 1.f:-1.f;
    float angle=side*(yaw-u->origin_deg);
    u->travel[0]+=side*left_mm; u->travel[1]-=side*right_mm;
    float drift=.5f*side*(u->travel[0]-u->travel[1]);
    if (angle>u->best_deg+2) { u->best_deg=angle; u->progress_ms=ms; }
    if (ms>8000 || ms-u->progress_ms>1000 || angle<-10 || u->best_deg-angle>12 ||
        fabsf(drift)>60 || fminf(u->travel[0],u->travel[1]) < -12 || u->travel[0]+u->travel[1]>1800 || (ms>850 && fminf(u->travel[0],u->travel[1])<5))
        return (manual_plan_t){.stop="turn_stall"};
    float remaining=180-angle;
    float lead=fminf(15,fmaxf(2,.075f*side*rate));
    if (remaining<=lead)
        return (manual_plan_t){.stop=angle>160 && fminf(u->travel[0],u->travel[1])>5 ?
                                   "turn_done":"turn_sensor"};
    float limit=fminf(38,duty);
    float demand=fminf(limit,18+.30f*remaining-.05f*side*rate);
    demand=fminf(limit,fmaxf(15,demand));
    spin_mix_t mixout=spin_mix(side*demand,drift,limit,side);
    return (manual_plan_t){.steering=mixout.steering,.limit=ms<145?0:demand,
        .spin=true,.split=side,.trim=mixout.trim};
}

static inline void manual_spin_wheels(manual_plan_t plan,float ramp,float *left,float *right)
{
    float bal=fminf(.34f*ramp,fmaxf(-.34f*ramp,plan.trim));
    *left=plan.split*ramp+bal;
    *right=-plan.split*ramp+bal;
}
