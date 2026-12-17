#include "race_drift.h"
#include <math.h>

static float clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }

// Split gyro increments across the bins actually crossed, including an
// incomplete last bin. Omit white/ambiguous samples from the coverage.
static void learn(race_drift_t *s,drift_input_t i)
{
    if (!i.sensors || !i.line.mask || i.line.width>4 || i.ds<=0 || i.ds>60) return;
    float start=fmaxf(0,i.progress-i.ds), end=fminf(i.progress,i.length);
    for (int k=(int)(start/100); k<DRIFT_BINS && start<end; ++k) {
        float next=fminf(end,100*(k+1));
        s->seen[k]+=next-start;
        s->yaw[k]+=i.dyaw*((next-start)/i.ds);
        start=next;
    }
}

// Signed degrees per millimetre. Keep a private cursor during the kick
// so the wheel split cannot move the reference by a map correction.
static bool curve(const race_drift_t *s,const course_profile_t *p,
                  int dir,float position,float *value)
{
    *value=0;
    if (!dir) {
        if (position<0 || position>=100*DRIFT_BINS) return false;
        int k=(int)(position/100);
        if (s->seen[k]<65) return false;
        *value=clip(s->yaw[k]/s->seen[k],-.16f,.16f);
    } else {
        if (!p->verified || p->count<30 || p->count>COURSE_MAX_BINS) return false;
        float length=p->count*COURSE_BIN_MM;
        if (position<0) position+=length;
        if (position>=length) position-=length;
        if (position<0 || position>=length) return false;
        *value=dir*p->turn[(unsigned)(position/COURSE_BIN_MM)]*(.36965f/230);
    }
    return true;
}

static void release(race_drift_t *s)
{
    if (s->phase) {
        s->cooldown=650;
        s->previous_side=s->side;
        s->straight_mm=0;
    }
    s->phase=D_WAIT;
    s->evidence=0;
    s->off=false;
}

drift_output_t race_drift_step(race_drift_t *s,const course_profile_t *p,
    const race_nav_t *nav,const course_run_t *c,drift_input_t i)
{
    drift_output_t o={0};
    bool map=c->mode==TRACK_MAP;
    bool locked=map && p->verified && c->phase==COURSE_LOCKED && nav->direction &&
        nav->confidence>=48 && nav->conflict<3;
    bool valid=i.sensors && i.dt>0 && i.dt<=.025f && i.ds>=0 && i.ds<=60 &&
        isfinite(i.rate) && isfinite(i.heading) && isfinite(i.dyaw) && isfinite(i.speed);
    if (!i.enabled || !i.peak || c->capturing) {
        o.abort=s->off && !i.yield;
        release(s);
        return o;
    }
    if (!map && !i.laps) {
        if (valid && !i.yield) learn(s,i);
        o.source=1;
        return o;
    }
    o.source=map ? (locked ? 3 : 4) : 2;
    bool visible=i.line.mask && i.line.width<=4;
    float pitch=visible ? i.line.center : 0;
    if (!valid || i.yield || i.ceiling!=100) {
        o.abort=s->phase && (!visible || s->off) && !i.yield;
        release(s);
        return o;
    }
    if (!s->phase) {
        s->cooldown=fmaxf(0,s->cooldown-i.ds);
        if (visible && fabsf(pitch)<=.75f && fabsf(i.rate)<23) s->straight_mm+=i.ds;
        else s->straight_mm=0;
        if (s->straight_mm>=120) s->previous_side=0;
        if (!i.entry || !visible || i.speed<720 || i.duty<85 || s->cooldown>0 ||
            (map && !locked) || fabsf(pitch)>2.5f || fabsf(i.rate)>105) {
            s->evidence=0;
            return o;
        }
        int dir=map ? nav->direction : 0;
        float pos=map ? nav->position : i.progress, turn[3];
        int step=dir<0 ? -1:1;
        for (int j=0;j<3;j++) {
            if (!curve(s,p,dir,pos+step*(35+100*j),&turn[j])) {
                s->evidence=0;
                return o;
            }
        }
        float total=turn[0]+turn[1]+turn[2];
        int side=total>0 ? 1:-1;
        // Require two adjacent turning cells and fresh optical confirmation.
        if (side==s->previous_side || fabsf(total)<.099f || side*turn[1]<.032f ||
            fmaxf(side*turn[0],side*turn[2])<.032f ||
            side*turn[0]<-.018f || side*turn[2]<-.018f ||
            side*pitch<.5f || side*i.steering<-.08f || side*i.rate< -15) {
            s->evidence=0;
            return o;
        }
        if (s->evidence_side!=side) s->evidence=0;
        s->evidence_side=side;
        s->evidence+=i.dt;
        if (s->evidence<.009f) return o;
        s->side=side;
        s->direction=dir;
        s->phase=i.peak==75 ? D_BRAKE : D_DRIVE;
        s->age=s->travel=s->steady_s=s->loss_s=s->loss_mm=0;
        s->origin=pos;
        s->reference=i.heading;
        s->steer=i.steering;
    } else {
        s->age+=i.dt;
        s->travel+=i.ds;
    }
    int side=s->side, dir=s->direction;
    float k=0;
    bool known=curve(s,p,dir,s->origin+(dir<0?-1:1)*(s->travel+35),&k);
    if (s->age>0) s->reference+=k*i.ds;
    float error=s->reference-i.heading, rate=side*i.rate;
    bool conflict=map && (nav->direction!=dir || nav->conflict>=3 || nav->confidence<48);
    if (visible) s->last_pitch=pitch;
    else if (!s->off) { s->off=true; ++s->exits; }
    if (s->off) {
        s->loss_s+=i.dt;
        s->loss_mm+=i.ds;
    }
    // A flickering edge cannot restart the blind-distance budget.
    if (fabsf(error)>32 || fabsf(i.rate)>275 ||
        (s->off && (s->loss_s>=.32f || s->loss_mm>=235 || conflict))) {
        o.abort=true;
        release(s);
        return o;
    }
    float expected=clip(side*k*i.speed,0,140);
    bool returning=visible && side*pitch<=0;
    if ((!known || conflict) && !s->off) {
        release(s);
        return o;
    }
    if (s->off || returning || rate>expected+65 || side*error< -7 ||
        rate< -30 || s->age>=.165f || s->travel>=175 || i.speed<450)
        s->phase=D_CATCH;
    if (s->phase==D_BRAKE && (s->age>=.0549f || rate>95 || side*error< -4))
        s->phase=D_DRIVE;
    float target, outer=100, inner;
    if (s->phase==D_CATCH) {
        bool centered=visible && fabsf(pitch)<=1.5f && fabsf(error)<13 && fabsf(i.rate)<160;
        s->steady_s=centered ? s->steady_s+i.dt : 0;
        if (s->steady_s>=.035f || s->age>=.85f || s->travel>=800) {
            o.abort=s->off && s->steady_s<.035f;
            if (s->off && !o.abort) ++s->rejoins;
            release(s);
            return o;
        }
        // Track the changing road tangent, not the entry heading. On a
        // blank use a bounded correction toward the last visible edge.
        float optical=visible ? .215f*pitch : .105f*s->last_pitch;
        target=clip(optical+2.6f*k+.038f*error+.004f*(side*expected-i.rate),-.85f,.85f);
        bool overshoot=side*error< -7 || rate>expected+65 || side*pitch< -1;
        outer=s->off ? (visible ? 58:48) : overshoot ? 72:100;
        inner=outer*(1-.25f*fabsf(target));
        side=target>=0 ? 1:-1;
    } else {
        target=side*clip(.58f+.125f*side*pitch+.018f*side*error-.002f*rate,.28f,.94f);
        inner=100-i.peak*clip((expected+70-rate)/85,.35f,1);
        if (s->phase==D_BRAKE) {
            if (s->age==0) ++s->brake_count;
            o.brake_mask=side>0 ? 2u:1u;
            inner=0;
        }
    }
    float step=i.dt*i.slew*(s->phase==D_CATCH ? 1.8f:1.5f);
    s->steer=clip(s->steer+clip(target-s->steer,-step,step),-i.limit,i.limit);
    o.steer=s->steer;
    o.left=side>0 ? outer:inner;
    o.right=side>0 ? inner:outer;
    o.phase=s->phase;
    o.off=s->off;
    o.error=error;
    return o;
}
