#pragma once
#include "settings.h"
#include <math.h>
#include <stdbool.h>

// Preserve the calibrated physical travel and neutral. Do not mirror the
// pulse about an asymmetric center, which could exceed an existing endpoint.
static inline void pan_from_legacy(car_config_t *c)
{
    int32_t previous=c->pan_left_us;
    c->pan_left_us=c->pan_right_us;
    c->pan_right_us=previous;
}

// Calibrate each side independently using its measured 45 degree pulse.
static inline int pan_goal_us(const car_config_t *c,int side)
{
    int neutral=c->pan_center_us;
    int span=(side<0?c->pan_left_us:c->pan_right_us)-neutral;
    int deg=side<0?c->pan_left_deg:c->pan_right_deg;
    return side ? neutral+(int)lroundf(span*deg/45.f) : neutral;
}

// Offset the magnitude, then calibrate on the actual side. Keep the
// 0..135 degree range and the electrical envelope used by settings_validate.
static inline int pan_attempt_us(const car_config_t *c,int side,unsigned index)
{
    if (!side || index==1) return pan_goal_us(c,side);
    int deg=(side<0 ? c->pan_left_deg : c->pan_right_deg)+(index==0 ? -3 : 3);
    deg=deg<0 ? 0 : deg>135 ? 135 : deg;
    int span=(side<0 ? c->pan_left_us : c->pan_right_us)-c->pan_center_us;
    int us=c->pan_center_us+(int)lroundf(span*deg/45.f);
    return us<500 ? 500 : us>2500 ? 2500 : us;
}

// Only for fast moving exit shots. PWM remains at 50 Hz with calibrated limits.
enum { EXIT_PAN_RATE=20000 };

static inline int pan_rate(const car_config_t *c,bool moving_pan)
{
    return moving_pan ? 5000 : c->pan_slew_us_s;
}

// A separate small, bounded movement for an unloaded servo check.
static inline int pan_jog_us(const car_config_t *c, int side)
{
    int center=c->pan_center_us;
    int goal=side<0?c->pan_left_us:side>0?c->pan_right_us:center;
    return goal<center-80 ? center-80 : goal>center+80 ? center+80 : goal;
}

// Keep fractional pulse increments between 5 ms ticks. A late tick
// must not cause a large jump, even if the control task was stalled.
static inline unsigned pan_slew(float *position,int goal,int speed,int64_t dt_us)
{
    float delta=*position-goal;
    float step=(dt_us<=0 ? 0 : dt_us>10000 ? 10000 : dt_us)*1.e-6f*speed;
    if (fabsf(delta)<=step) *position=goal;
    else *position+=delta>0 ? -step:step;
    return (unsigned)lroundf(*position);
}
