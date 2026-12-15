#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

// Ackermann chassis: front steering plus a slower inside rear wheel.
// Yaw is unwrapped by the IMU task. Integrate wheel travel only as a
// plausibility check; rolling slip must not silently replace yaw feedback.
typedef struct {
    float origin_deg, best_deg, travel[2];
    uint32_t progress_ms;
} uturn_t;

typedef struct {
    float steering, limit, split;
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
    u->travel[0]+=left_mm; u->travel[1]+=right_mm;
    if (angle>u->best_deg+2) { u->best_deg=angle; u->progress_ms=ms; }
    if (ms>8000 || ms-u->progress_ms>1000 || angle<-10 || u->best_deg-angle>12 ||
        u->travel[0]+u->travel[1]>4000 || (ms>850 && fminf(u->travel[0],u->travel[1])<5))
        return (manual_plan_t){.stop="turn_stall"};
    float remaining=180-angle;
    float lead=fminf(15,fmaxf(2,.075f*side*rate));
    if (remaining<=lead)
        return (manual_plan_t){.stop=angle>160 && fminf(u->travel[0],u->travel[1])>5 ?
                                   "turn_done":"turn_sensor"};
    float ceiling=fminf(38,17+.32f*remaining);
    float split=fminf(.54f,fmaxf(.24f,mix+.22f)+.0008f*(100-side*rate));
    return (manual_plan_t){.steering=side,.limit=ms<145?0:fminf(duty,ceiling),.split=side*split};
}
