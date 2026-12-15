#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "turn_control.h"

// Held U-turn, released by manual lease expiry or a stop event.
typedef struct {
    float origin_deg, best_deg, travel[2];
    uint32_t progress_ms,settle_ms,brake_ms;
    float arc;
    float best_error;
    spin_control_t control;
    bool braking;
} uturn_t;

typedef struct {
    float steering, limit, split, trim;
    bool spin,brake;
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
    u->arc+=fabsf(left_mm)+fabsf(right_mm);
    float error=180-angle, mag=fabsf(error);
    if (angle>u->best_deg) u->best_deg=angle;
    if (!u->best_error) u->best_error=181;
    if (mag<u->best_error-1) {
        u->best_error=fmaxf(.01f,mag);
        u->progress_ms=ms;
    }
    if (ms>11500 || angle<-10 || angle>202 || u->best_deg-angle>22 ||
        fabsf(drift)>60 || fminf(u->travel[0],u->travel[1]) < -12 ||
        u->arc>4200 || (ms>850 && fminf(u->travel[0],u->travel[1])<5) ||
        (mag>4 && ms-u->progress_ms>1050))
        return (manual_plan_t){.stop="turn_stall"};
    float toward=copysignf(1,error)*side*rate;
    int sign=error>=0 ? (int)side : -(int)side;
    if (!u->braking && (mag<=3 || (toward>5 && mag<1+.065f*toward) ||
        (u->control.side && u->control.side!=sign))) {
        u->braking=true;u->brake_ms=ms;
    }
    if (u->braking) {
        if (fabsf(rate)>4 || fabsf(left_mm)+fabsf(right_mm)>.05f) u->settle_ms=0;
        else if (!u->settle_ms) u->settle_ms=ms;
        if (!u->settle_ms || ms-u->settle_ms<90 || ms-u->brake_ms<125)
            return (manual_plan_t){.spin=true,.brake=true,.steering=u->control.side*u->control.lock};
        if (mag<=3) return (manual_plan_t){.stop="turn_done"};
        u->braking=false; u->settle_ms=0;
        u->control=(spin_control_t){0};
    }
    float limit=fminf(38,duty);
    float demand=fminf(limit,fmaxf(21,23+.56f*mag-.08f*toward));
    // Measured on this chassis: similar pulse offsets need asymmetric
    // normalized travel. Start the right turn nearer the productive range.
    if (!u->control.side) u->control.initial_lock=sign>0?.62f:.80f;
    spin_mix_t output=spin_control(&u->control,ms,sign,yaw,u->arc,drift,demand,limit);
    return (manual_plan_t){.steering=output.steering,.limit=ms-u->control.start<145?0:fabsf(output.duty),
        .spin=true,.split=sign,.trim=output.trim};
}

static inline void manual_spin_wheels(manual_plan_t plan,float ramp,float *left,float *right)
{
    ramp=fminf(ramp,plan.limit);
    float bal=fminf(.18f*ramp,fmaxf(-.18f*ramp,plan.trim));
    *left=plan.split*ramp+bal;
    *right=-plan.split*ramp+bal;
}
