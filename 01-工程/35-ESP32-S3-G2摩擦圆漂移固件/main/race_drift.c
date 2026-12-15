#include "race_drift.h"
#include <math.h>

/*
 * High-speed cornering drift controller (rear-drive differential + front steer).
 *
 * The old controller only reduced the inner wheel's forward duty. That lowers
 * the total rear force and therefore leaves more grip margin for lateral
 * cornering; a short inner-wheel tap cannot break rear balance. This version
 * deliberately saturates the rear friction circle:
 *
 *   D_BRAKE  entry: inner wheel locks first, then reverses, outer stays at
 *            100 %. Left/right rear longitudinal forces now point in opposite
 *            directions, so the yaw moment (F_left - F_right) * track / 2
 *            breaks the rear loose while forward speed is still high.
 *   D_DRIVE  slide: target body-slip angle closed loop. The inner wheel is
 *            reversed to hold the slide or brought forward when the body
 *            rotates faster than the road tangent; the front servo
 *            counter-steers toward the velocity vector instead of chasing the
 *            black line, so the nose is not pulled back into line.
 *   D_CATCH  hand-back: gently returns steering and drive to line following.
 *
 * Grip constraints used here:
 *  - tyre force is capped by mu*N (friction circle). A locked/reversed inner
 *    wheel produces longitudinal force only up to its lateral grip capacity,
 *    so reversing too much when lateral load is high just frees lateral grip.
 *    Proportional reverse avoids that: full reverse only when the slip error is
 *    large (the car is under-rotated), neutral/forward when it over-rotates.
 *  - target slip grows slightly with speed (required centripetal force grows
 *    with v^2) and is capped at DRIFT_SLIP_MAX so the car does not spin.
 *  - at low speed the tyres' lateral force is not saturated any more; the
 *    controller finishes the slide and returns to line following.
 */

#define DRIFT_V_MIN        600.0f  /* mm/s: tyre lateral limit is speed dependent */
#define DRIFT_V_STOP       360.0f
#define DRIFT_DUTY_MIN      45.0f
#define DRIFT_SLIP_DEG      17.0f  /* base target body slip angle at corner entry */
#define DRIFT_SLIP_SPEED     0.02f /* extra target slip per mm/s above 700 */
#define DRIFT_SLIP_CAP       8.0f
#define DRIFT_SLIP_MAX      50.0f  /* above this the slide becomes a spin */
#define DRIFT_KICK_S        0.095f /* max yaw impulse duration */
#define DRIFT_LOCK_S        0.022f /* inner wheel lock before reversing */
#define DRIFT_TRAVEL_MAX   850.0f
#define DRIFT_AGE_MAX       1.05f
#define DRIFT_OFF_S         0.95f
#define DRIFT_OFF_MM       900.0f
#define DRIFT_CATCH_S       0.28f
#define DRIFT_COOLDOWN_MM  260.0f
#define DRIFT_STRAIGHT_MM   90.0f
#define DRIFT_K_MIN         0.070f /* deg/mm, ~R <= 820 mm */
#define DRIFT_K_MAX         0.180f
#define DRIFT_V_FREE       1450.0f /* mm/s at 100% duty: zero-torque duty point */

static float clipf(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }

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
        *value=clipf(s->yaw[k]/s->seen[k],-.16f,.16f);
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
        s->cooldown=DRIFT_COOLDOWN_MM;
        s->previous_side=s->side;
        s->straight_mm=0;
    }
    s->phase=D_WAIT;
    s->evidence=0;
    s->off=false;
    s->off_s=s->off_mm=s->catch_s=0;
}

drift_output_t race_drift_step(race_drift_t *s,const course_profile_t *p,
    const race_nav_t *nav,const course_run_t *c,drift_input_t i)
{
    drift_output_t o={0};
    bool map=c->mode==TRACK_MAP;
    bool locked=map && p->verified && c->phase==COURSE_LOCKED && nav->direction &&
        nav->confidence>=48 && nav->conflict<3;
    bool valid=i.sensors && i.dt>0 && i.dt<=.025f && i.ds>=0 && i.ds<=60 &&
        isfinite(i.rate) && isfinite(i.heading) && isfinite(i.dyaw) && isfinite(i.speed) &&
        isfinite(i.steering);
    if (!i.enabled || !i.peak || c->capturing) {
        o.abort=s->off && !i.yield;
        release(s);
        return o;
    }
    o.source = map ? (locked ? 3u : 4u) : (i.laps ? 2u : 1u);
    // Gyro yaw contains the slide itself; never learn road geometry while sliding.
    if (!map && valid && !i.yield && !s->phase) learn(s,i);
    bool visible=i.line.mask && i.line.width<=4;
    float pitch=visible ? i.line.center : 0;
    if (!valid || i.yield) {
        o.abort=s->phase && !i.yield;
        release(s);
        return o;
    }

    if (!s->phase) {
        s->cooldown=fmaxf(0,s->cooldown-i.ds);
        if (visible && fabsf(pitch)<=.75f && fabsf(i.rate)<25) s->straight_mm+=i.ds;
        else if (fabsf(pitch)>1.8f) s->straight_mm=0;
        if (s->straight_mm>=DRIFT_STRAIGHT_MM) s->previous_side=0;
        // Rolling 60 mm curvature estimate from the gyro; used when neither a
        // map nor a completed first-lap recording is available yet.
        if (i.ds>0) {
            s->live_yaw+=i.dyaw; s->live_mm+=i.ds;
            if (s->live_mm>=60.0f) {
                s->live_k=s->live_yaw/s->live_mm;
                s->live_yaw=0; s->live_mm=0;
            }
        }
        if (!i.entry || !visible || i.speed<DRIFT_V_MIN || i.duty<DRIFT_DUTY_MIN ||
            s->cooldown>0 || (map && !locked) || fabsf(pitch)>2.6f || fabsf(i.rate)>160) {
            s->evidence=0;
            return o;
        }
        int dir=map ? nav->direction : 0;
        float pos=map ? nav->position : i.progress;
        float turn[3];
        int step=dir<0 ? -1:1;
        bool known=true;
        for (int j=0;j<3;j++) {
            if (!curve(s,p,dir,pos+step*(35+100*j),&turn[j])) { known=false; break; }
        }
        int side;
        float k_est;
        if (known) {
            float total=turn[0]+turn[1]+turn[2];
            side=total>0 ? 1:-1;
            k_est=total/3.0f;
            // Two adjacent turning cells and fresh optical confirmation.
            if (fabsf(total)<.075f || side*turn[1]<.026f ||
                fmaxf(side*turn[0],side*turn[2])<.026f ||
                side*turn[0]<-.02f || side*turn[2]<-.02f) {
                s->evidence=0;
                return o;
            }
        } else {
            // First lap without a map: trigger from the live gyro curvature.
            // The map path still requires localization before sliding.
            if (map || fabsf(s->live_k)<DRIFT_K_MIN) { s->evidence=0; return o; }
            side=s->live_k>0 ? 1:-1;
            k_est=s->live_k;
        }
        if (side*pitch<.35f || side*i.steering<-.02f || side*i.rate< -25.0f) {
            s->evidence=0;
            return o;
        }
        if (s->evidence_side!=side) s->evidence=0;
        s->evidence_side=side;
        s->evidence+=i.dt;
        if (s->evidence<(known ? .008f : .015f)) return o;

        s->side=side;
        s->direction=dir;
        s->reactive=!known;
        s->origin=pos;
        s->reference=i.heading;
        s->k_ref=clipf(k_est,-DRIFT_K_MAX,DRIFT_K_MAX);
        s->steer=i.steering;
        s->age=s->travel=s->off_s=s->off_mm=s->catch_s=0;
        s->slip=0;
        s->off=false;
        s->evidence=0;
        s->phase=D_BRAKE;
        ++s->brake_count;
    } else {
        s->age+=i.dt;
        s->travel+=i.ds;
    }

    int side=s->side, dir=s->direction;
    float k=0;
    bool known_now=curve(s,p,dir,s->origin+(dir<0?-1:1)*(s->travel+45.0f),&k);
    if (known_now && !s->reactive) s->k_ref=clipf(k,-DRIFT_K_MAX,DRIFT_K_MAX);
    // Road-tangent heading advances with the curve; body slip is the angle
    // between the nose and that tangent.
    if (i.ds>0) s->reference+=s->k_ref*i.ds;
    float expected=s->k_ref*i.speed;                       // deg/s, signed
    float slip=side*(i.heading-s->reference);              // + = nose ahead of tangent
    float slip_target=DRIFT_SLIP_DEG+
        fminf(DRIFT_SLIP_CAP,fmaxf(0.0f,(i.speed-700.0f)*DRIFT_SLIP_SPEED));
    float rate_excess=side*i.rate-side*expected;           // + = rotating faster than road
    s->slip=slip;
    s->slip_target=slip_target;

    bool conflict=map && (nav->direction!=dir || nav->conflict>=3 || nav->confidence<48);
    if (visible) s->last_pitch=pitch;
    else if (!s->off) { s->off=true; ++s->exits; }
    if (s->off) { s->off_s+=i.dt; s->off_mm+=i.ds; }
    if ((!known_now && !s->reactive) || conflict) { release(s); return o; }
    if (s->off && (s->off_s>=DRIFT_OFF_S || s->off_mm>=DRIFT_OFF_MM)) {
        o.abort=true;
        release(s);
        return o;
    }

    if (s->phase==D_BRAKE) {
        if (s->age>=DRIFT_KICK_S || slip>=.40f*slip_target ||
            (s->age>=.025f && rate_excess>70.0f))
            s->phase=D_DRIVE;
    } else if (s->phase==D_DRIVE) {
        bool done=(s->reactive && visible && fabsf(pitch)<=.9f && slip<=8.0f &&
                   rate_excess<35.0f && s->travel>70.0f) ||
            (known_now && !s->reactive && side*s->k_ref<.03f && s->travel>45.0f) ||
            slip>DRIFT_SLIP_MAX || s->travel>=DRIFT_TRAVEL_MAX || s->age>=DRIFT_AGE_MAX ||
            i.speed<DRIFT_V_STOP;
        if (done) {
            s->phase=D_CATCH;
            s->catch_s=0;
        }
    } else if (s->phase==D_CATCH) {
        s->catch_s+=i.dt;
        if (s->catch_s>=DRIFT_CATCH_S ||
            (visible && fabsf(pitch)<=.9f && fabsf(slip)<=6.0f && fabsf(i.rate)<90.0f &&
             s->catch_s>=.04f)) {
            release(s);
            return o;
        }
    }

    float outer=100.0f, inner=0.0f;
    float boost=fminf(100.0f,fmaxf((float)i.ceiling,85.0f));
    float step;
    if (s->phase==D_BRAKE) {
        outer=boost;
        bool lock=s->age<DRIFT_LOCK_S;
        inner=lock ? 0.0f : -fminf(75.0f,(float)i.peak);
        if (lock) o.brake_mask=side>0 ? 2u:1u;
        float target=side*fminf(i.limit,0.70f);
        step=i.dt*i.slew*3.0f;
        s->steer=clipf(s->steer+clipf(target-s->steer,-step,step),-i.limit,i.limit);
    } else if (s->phase==D_DRIVE) {
        float rev=fminf(75.0f,(float)i.peak);
        // Duty below the speed-matching point is braking, not neutral. Full
        // reverse breaks the rear loose while the car is under-rotated. When
        // it rotates ahead of the road, lift BOTH wheels towards the neutral
        // duty so the rear tyres regain lateral grip, and let the inner duty
        // catch up with the outer one to cancel the yaw moment.
        float e=(slip_target-slip)-.10f*rate_excess;
        float base=-rev*.20f;
        float neutral=clipf(i.speed*100.0f/DRIFT_V_FREE,0.0f,boost);
        float over=clipf(-e/14.0f,0.0f,1.0f);
        outer=boost+(neutral-boost)*over;
        if (e>=0) inner=base+(-rev-base)*clipf(e/8.0f,0.0f,1.0f);
        else inner=base+(outer-base)*clipf(-e/6.0f,0.0f,1.0f);
        float target=clipf(.05f*pitch-side*.055f*slip,-i.limit,i.limit);
        if (s->off) target=clipf(.20f*s->last_pitch-side*.050f*slip,-.85f*i.limit,.85f*i.limit);
        step=i.dt*i.slew*2.5f;
        s->steer=clipf(s->steer+clipf(target-s->steer,-step,step),-i.limit,i.limit);
    } else {
        // D_CATCH: coast at the speed-matching duty so both rear tyres regain
        // lateral grip, and counter-steer to stop the rotation.
        outer=clipf(i.speed*100.0f/DRIFT_V_FREE,0.0f,fminf(100.0f,(float)i.ceiling));
        inner=outer;
        float target=clipf(.18f*pitch-side*.022f*slip,-i.limit,i.limit);
        step=i.dt*i.slew*1.8f;
        s->steer=clipf(s->steer+clipf(target-s->steer,-step,step),-i.limit,i.limit);
    }
    o.steer=s->steer;
    o.left=side>0 ? outer:inner;
    o.right=side>0 ? inner:outer;
    o.phase=s->phase;
    o.off=s->off;
    o.error=s->reference-i.heading;
    return o;
}
