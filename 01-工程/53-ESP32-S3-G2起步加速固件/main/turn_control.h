#pragma once
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float degrees;
    uint32_t missing_us;
    bool seen;
} turn_heading_t;

// A new IMU generation has its own angular origin. Only add differences
// from the same generation. Use bounded wheel yaw for brief interruptions.
static inline void turn_heading_step(turn_heading_t *h,bool fresh,float gyro_mrad,
    float differential_mm,uint32_t dt_us)
{
    if (fresh && isfinite(gyro_mrad)) {
        h->degrees+=gyro_mrad*.05729578f;
        h->missing_us=0; h->seen=true;
    } else {
        if (h->missing_us<1000000) h->missing_us+=dt_us;
        if (h->seen && h->missing_us<=180000) {
            float cap=dt_us*.00030f;
            h->degrees+=fmaxf(-cap,fminf(cap,differential_mm*.36965f));
        }
    }
}

// During a spin, tyre slip makes wheel-derived yaw several times too
// large. Bridge a short dropout with the last measured rate, fading to zero.
static inline float spin_gap_mm(float rate,uint32_t missing,uint32_t dt)
{
    float weight=fmaxf(0,1.f-missing/65000.f);
    return fminf(160,fmaxf(-160,rate))*dt*1e-6f*weight/.36965f;
}

typedef struct {
    float lock, target, score, best_lock, last_arc, last_yaw, initial_lock;
    uint32_t start, sample, last;
    int side, search;
} spin_control_t;

typedef struct { float steering,trim,duty; } spin_mix_t;

// Shared by the held 180 degree turn and the two legs of a parked turn.
static inline float spin_demand(int sign,float remaining,float rate,float limit,spin_control_t *s)
{
    if (!s->side) s->initial_lock=sign>0?.62f:.80f;
    return fminf(limit,fmaxf(21,23+.56f*remaining-.08f*sign*rate));
}

// Compare actual yaw per mm of rear-wheel travel in successive windows.
// Probe a nearby steering angle, keep the most productive setting, and
// back off if the tyres spin without rotating the chassis.
static inline spin_mix_t spin_control(spin_control_t *s,uint32_t ms,int side,
    float angle,float arc,float drift,float demand,float limit)
{
    if (s->side!=side) {
        float initial=s->initial_lock ? s->initial_lock:.78f;
        *s=(spin_control_t){.side=side,.lock=initial,.target=initial,.best_lock=initial,
            .search=1,.start=ms,.sample=ms,.last=ms,.last_arc=arc,.last_yaw=angle};
    }
    float dt=fminf(.03f,(ms-s->last)*.001f);
    s->last=ms;
    if (ms-s->sample>=240 && arc-s->last_arc>=22) {
        float efficiency=side*(angle-s->last_yaw)/(arc-s->last_arc);
        if (efficiency>s->score+.002f) {
            s->best_lock=s->lock; s->score=efficiency;
        } else {
            s->search=-s->search;
            s->score*=.94f;
        }
        float step=efficiency<.035f?.16f:.065f;
        s->target=s->best_lock+s->search*step;
        if (s->target>.94f || s->target<.48f) {
            s->search=-s->search; s->target=s->best_lock+s->search*step;
        }
        s->target=fmaxf(.48f,fminf(.94f,s->target));
        s->last_arc=arc; s->last_yaw=angle; s->sample=ms;
    }
    s->lock+=fminf(dt*1.2f,fmaxf(-dt*1.2f,s->target-s->lock));
    // Trim the leading wheel even at maximum duty. Both signs stay opposed.
    demand=fminf(limit,fmaxf(0,demand));
    float room=.18f*demand;
    float trim=fminf(room,fmaxf(-room,-.24f*drift));
    return (spin_mix_t){side*s->lock,trim,side*fminf(demand,limit-fabsf(trim))};
}
