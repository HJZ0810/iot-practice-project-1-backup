#include "corner_slide.h"
#include <math.h>
#include <stdlib.h>

static float limit(float x, float a, float b) { return fmaxf(a,fminf(b,x)); }

/* Look for a straight-to-bend transition, not a large point in mid-corner.
   Distance is signed along the current travel direction, including reverse laps. */
static int bend_ahead(const race_nav_t *nav, const course_profile_t *p, float speed)
{
    if (!nav || !nav->direction || nav->seeded || nav->weight<.82f || nav->confidence<78 ||
        nav->conflict || nav->optical_hold>0 || nav->settle>0 || nav->age_mm>2200 ||
        !p->verified || p->count<30 || p->count>COURSE_MAX_BINS) return 0;
    int n=p->count, dir=nav->direction;
    int k=(int)(nav->position/COURSE_BIN_MM)%n;
    if (abs(p->turn[k])>12) return 0;
    for (int j=1;j<=4;j++) {
        int bin=(k+j*dir+n)%n;
        int turn=dir*p->turn[bin];
        if (abs(turn)<18) continue;
        float gap=(k+(dir>0 ? j : 1-j))*COURSE_BIN_MM-nav->position;
        float eta=dir*gap/fmaxf(speed,1);
        if (eta<.110f || eta>.225f) return 0;
        int side=turn>0 ? 1 : -1;
        int area=0;
        for (int i=0;i<6;i++) {
            int v=side*dir*p->turn[(bin+i*dir+n)%n];
            if (v<8) return 0;
            area+=v;
        }
        return area>=140 ? side : 0;
    }
    return 0;
}

static void cancel(corner_slide_t *s)
{
    if (s->phase) s->cooldown=fmaxf(s->cooldown,360);
    s->phase=SLIDE_OFF;
    s->straight=s->evidence=s->front=s->rear=0;
}

/* The line controller keeps running underneath. The actuator overlay cannot
   increase the outside duty, drive backwards or suppress line recovery. */
void corner_slide_update(corner_slide_t *s, const race_nav_t *nav, const course_profile_t *map,
    const car_config_t *c, const line_follower_t *f, line_output_t *o,
    float dt, float mm, bool odom, unsigned speed, uint8_t mask)
{
    float v=f->speed_mm_s, outer=fmaxf(o->left_duty,o->right_duty);
    if (odom) s->cooldown=fmaxf(0,s->cooldown-mm);
    if (dt<=0 || dt>.025f || !odom || f->odometry_s<.04f || !mask || !o->line.mask ||
        !(mask&o->line.mask) || o->line.width>4 || o->recovering || o->exhausted ||
        f->rejoin_pending || f->catch_s>0 || o->brake || v<430 || outer<45 || speed<70) {
        cancel(s);
        return;
    }
    float x=o->line.center, absx=fabsf(x);
    float wheel=f->wheel_delta_mm_s/fmaxf(430,v);
    float split=(o->left_duty-o->right_duty)/outer;
    float pace=limit((v-550)/540,0,1);
    float cap=.01f*c->track_tight_steer_pct;
    bool calm=absx<=.55f && fabsf(o->steering)<.15f && fabsf(wheel)<.13f;
    s->straight=calm ? fminf(.5f,s->straight+dt) : 0;
    if (s->straight>=.12f) s->inside=false;
    int sign=x>0 ? 1 : -1;
    float trend=(f->path_fast-f->path_slow)/.05f;
    bool optical=absx>=1 && absx<=3 && sign*o->steering_target>.15f &&
        sign*split>=-.03f && sign*trend>-.8f && (sign*trend>3 || sign*o->steering>.18f);
    if (!s->phase) {
        if (s->inside || s->cooldown>0 || v<560 || outer<58 || f->return_guard_s>0) return;
        int pre=s->straight>=.12f ? bend_ahead(nav,map,v) : 0;
        if (pre) {
            s->side=pre;
            s->phase=SLIDE_FLICK;
            s->age=s->distance=s->evidence=0;
        } else {
            if (s->side!=sign) s->evidence=0;
            s->side=sign;
            s->evidence=optical ? s->evidence+dt : 0;
            if (s->evidence<.021f-.010f*pace) return;
        }
    }
    int d=s->side;
    float e=d*x, ratio=d*wheel;
    s->age+=dt;
    s->distance+=mm;
    if (s->phase==SLIDE_FLICK || s->phase==SLIDE_WAIT) {
        if (!nav || nav->weight<.60f || nav->conflict || nav->confidence<65 ||
            nav->settle>0 || e<-.65f || s->distance>350 || s->age>.39f) {
            cancel(s);
            return;
        }
        if (e>=1 || s->age>=.072f || s->distance>=75) s->phase=SLIDE_WAIT;
        if (s->phase==SLIDE_FLICK) {
            float ramp=limit(s->age/.027f,0,1);
            o->steering=limit(o->steering-d*.17f*ramp,-cap,cap);
            split-=d*.105f*ramp;
        } else {
            // A map prediction alone never authorizes the inner-wheel cut.
            if (e<.95f || d*o->steering_target<.08f || d*trend<-.8f) return;
            s->phase=SLIDE_OFF;
        }
    }
    if (!s->phase) {
        if (ratio>.38f) { cancel(s); return; }
        s->phase=SLIDE_ROTATE;
        s->age=s->distance=s->evidence=s->front=s->rear=0;
        s->inside=true;
        s->cooldown=850;
        s->peak=e;
        s->entries++;
    }
    if (s->phase==SLIDE_ROTATE) {
        s->peak=fmaxf(s->peak,e);
        bool returning=e<=.55f || (e<=s->peak-.5f && d*trend<0) || d*o->steering_target<-.04f;
        if (returning || ratio>.44f || s->age>.133f || s->distance>112 || e>3.1f) {
            s->phase=SLIDE_CATCH;
            s->age=0;
        } else {
            float ramp=limit((s->age+dt)/.024f,0,1);
            // Positive PWM uses drive/brake modulation. Keep a nonzero floor.
            float demand=.68f+.08f*pace-.12f*limit((ratio-.26f)/.18f,0,1);
            s->rear=ramp*fmaxf(0,demand-d*split);
            s->front=ramp*fmaxf(0,(d>0 ? .50f : .43f)-d*o->steering);
        }
    }
    if (s->phase==SLIDE_CATCH) {
        // Encoder differences include commanded slip. Only countersteer when
        // the optical trace independently confirms motion back to center.
        bool crossing=e<=.55f && (d*trend<-2 || e<0) && ratio>.10f;
        float aim=crossing ? -limit(.7f*ratio,.06f,.20f) : 0;
        float correction=crossing ? fminf(0,aim-d*o->steering) : 0;
        s->rear=fmaxf(0,s->rear-17*dt);
        s->front+=limit(correction-s->front,-14*dt,14*dt);
        if (e<-.95f || s->age>.148f || (s->age>.080f && !crossing && ratio<.08f)) {
            s->phase=SLIDE_RELEASE;
            s->age=0;
        }
    }
    if (s->phase==SLIDE_RELEASE) {
        s->front+=limit(-s->front,-6*dt,6*dt);
        s->rear=fmaxf(0,s->rear-14*dt);
        if (s->age>.11f || (fabsf(s->front)<.001f && !s->rear)) { cancel(s); return; }
    }
    if (s->phase>=SLIDE_ROTATE) {
        if (e<-.95f || (e>1 && s->front<0)) { cancel(s); return; }
        if (e<=.55f || d*split<0) {
            s->rear=0;
            s->front=fminf(s->front,0);
        }
        o->steering=limit(o->steering+d*s->front,-cap,cap);
        split+=d*s->rear;
    }
    split=limit(split,-.76f,.76f);
    o->left_duty=outer*(1+fminf(0,split));
    o->right_duty=outer*(1-fmaxf(0,split));
    o->differential_target_duty=outer*split;
    o->tail_active=true;
}
