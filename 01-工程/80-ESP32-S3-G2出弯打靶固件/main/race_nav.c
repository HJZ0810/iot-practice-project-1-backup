#include "race_nav.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* One state per possible current 100 mm cell and direction. Costs are
   accumulated in distance, independent of speed, network and servo trim.
   The filter lives in static RAM; the control loop never allocates. */
static float bound(float x, float lo, float hi) { return fminf(hi, fmaxf(lo,x)); }
float nav_turn_mm(float ds, float wheel_delta, float yaw_dps, float dt, bool gyro_ok)
{
    if (!gyro_ok || ds<=0 || dt<=0 || dt>.020f || !isfinite(yaw_dps)) return wheel_delta;
    float body=bound(2.70526f*yaw_dps*dt,-.44f*ds,.44f*ds);
    float weight=.76f*bound((ds/dt-180)/220,0,1);
    return wheel_delta+weight*(body-wheel_delta);
}

static int wrap(int x, int n)
{
    if (x < 0) x += n;
    if (x >= n) x -= n;
    return x;
}
static float distance_error(float x, float length)
{
    if (x > length*.5f) x -= length;
    if (x < -length*.5f) x += length;
    return x;
}
static float wrap_mm(float x, float length)
{
    if (x >= length) x -= length;
    if (x < 0) x += length;
    return x;
}
static void reset_evidence(race_nav_t *s)
{
    memset(s->cost,0,sizeof(s->cost));
    s->local_match=false;
    s->mark_armed=false;
    s->grip_weight=s->dark_mm=0;
    s->bins = s->votes = s->conflict = 0;
    s->consensus_dir=0; s->consensus_bend=0;
    s->mass = s->shape = s->coverage = s->age_mm = 0;
    s->inside = s->delta = s->visible = s->correction = 0;
}
void race_nav_start(race_nav_t *s, const course_profile_t *p)
{
    memset(s,0,sizeof(*s));
    if (!p->verified || p->count<30 || p->count>COURSE_MAX_BINS) return;
    int n=p->count;
    for (int i=0;i<n;i++) {
        int sum=0;
        for (int j=-2;j<=2;j++) sum+=p->turn[wrap(i+j,n)];
        s->signature[i]=lroundf(sum*.2f);
    }
    if (p->marked && p->start_mm<p->count*COURSE_BIN_MM) {
        s->direction=1;
        s->position=p->start_mm;
        s->confidence=76;
        s->seeded=true;
    }
}

/* k is the most recently completed cell. Compare the five most recent
   wheel increments to the same five cells, including across the seam.
   A left turn at reverse travel has the opposite sign and different gain. */
static void match_bin(race_nav_t *s, const course_profile_t *p)
{
    int n=p->count;
    unsigned slot=s->bins%5;
    s->turn[slot]=lroundf(bound(230*s->delta/COURSE_BIN_MM,-100,100));
    s->good[slot]=lroundf(100*s->visible/COURSE_BIN_MM);
    s->delta=s->visible=s->inside=0;
    s->bins++;
    if (s->bins<5) return;
    int sum=0,good=0;
    for (int j=0;j<5;j++) { sum+=s->turn[j]; good+=s->good[j]; }
    int obs=lroundf(bound(sum*.20f,-68,68));
    // A long excursion is not a feature of the track. Transport location
    // hypotheses through it but discount the search turn in their scores.
    float reliability=.10f+.90f*bound((good-60)/340.f,0,1);
    s->mass=.974f*s->mass+reliability;
    s->coverage=.974f*s->coverage+reliability*good/500;
    s->shape=.974f*s->shape+reliability*bound((abs(obs)-8)/22.f,0,1);
    float best=1e9f, other=1e9f;
    int winner=0,sign=1;
    for (int side=0;side<2;side++) {
        int dir=side ? -1 : 1;
        float *cost=s->cost[side];
        /* Transport one cell forward without a second cost bank. */
        float carry=cost[side ? 0 : n-1];
        for (int k=side ? n-1 : 0; k>=0 && k<n; k+=dir) {
            float last=cost[k];
            float ref=s->signature[wrap(k-2*dir,n)]*(side ? -.86f : 1.08f);
            float error=fminf(32,fabsf(obs-ref));
            cost[k]=.974f*carry+reliability*error;
            carry=last;
        }
        /* Accommodate slow slip without letting a single correction
           transfer probability to the opposite straight. */
        if (!(s->bins%6)) {
            float prev=cost[n-1], first=cost[0];
            for (int k=0;k<n;k++) {
                float old=cost[k], next=k+1<n ? cost[k+1] : first;
                cost[k]=fminf(old,32+fminf(prev,next));
                prev=old;
            }
        }
        for (int k=0;k<n;k++) if (cost[k]<best) {
            best=cost[k]; winner=k; sign=dir;
        }
    }
    for (int side=0;side<2;side++) for (int k=0;k<n;k++) {
        int gap=abs(k-winner);
        if ((side ? -1 : 1)==sign && (gap<=4 || gap>=n-4)) continue;
        other=fminf(other,s->cost[side][k]);
    }
    float length=n*COURSE_BIN_MM;
    float candidate=wrap_mm((winner+(sign>0))*COURSE_BIN_MM,length);
    float error=distance_error(candidate-s->position,length);
    float mean=best/s->mass, margin=(other-best)/s->mass;
    bool informative=s->mass>=7 && s->shape>=3.2f && s->coverage>.48f*s->mass;
    bool decisive=informative && good>=300 && mean<13.8f && margin>1.65f;
    // Near-symmetric ovals: two opposite straights can be impossible to
    // distinguish. Use only the common local turn of ALL plausible poses.
    // This never declares a position or moves the on-screen marker.
    s->consensus_dir=0; s->consensus_bend=0;
    if (!s->direction && informative && good>=350 && mean<12 && !decisive) {
        float lo=200,hi=-200;
        for(int j=0;j<2;++j) for(int k=0;k<n;++k) {
            if(s->cost[j][k]>best+1.8f*s->mass) continue;
            int dir=j ? -1 : 1;
            float curve=dir*s->signature[wrap(k+dir,n)];
            lo=fminf(lo,curve); hi=fmaxf(hi,curve);
        }
        if (hi>=lo && lo*hi>0 && hi-lo<22 && fminf(fabsf(lo),fabsf(hi))>=16) {
            s->consensus_dir=lo>0 ? 1 : -1;
            s->consensus_bend=.5f*(lo+hi);
        }
    }
    // The four arcs of real course 2 form two nearly identical halves.
    // Require agreement on current AND upcoming curvature, including zero.
    // Never invent a unique position from this local match.
    s->local_match=false;
    if (s->sprint && informative && good>=350 && mean<13 && s->conflict==0) {
        float pulses[2]={0};
        unsigned poses=0;
        float lo[2]={200,200}, hi[2]={-200,-200};
        for(int j=0;j<2;j++) for(int k=0;k<n;k++) {
            if(s->cost[j][k]>best+1.8f*s->mass) continue;
            int dir=j ? -1 : 1;
            poses++;
            for(int t=0;t<2;t++) {
                int b=wrap(k+(1+t)*dir,n);
                float v=dir*(p->turn[wrap(b-1,n)]+2*p->turn[b]+p->turn[wrap(b+1,n)])*.25f;
                // Only use historical linkage trim in the recorded direction.
                float learned=(p->steer[wrap(b-1,n)]+2*p->steer[b]+p->steer[wrap(b+1,n)])*.25f;
                float base=.0084f*v;
                pulses[t]+=base+(dir>0 && learned*v>0 ?
                    bound(.006f*learned+.0032f*v-base,-.075f,.075f) : 0);
                lo[t]=fminf(lo[t],v); hi[t]=fmaxf(hi[t],v);
            }
        }
        if (hi[0]>=lo[0] && hi[0]-lo[0]<19 && hi[1]-lo[1]<19) {
            s->local_match=true;
            for (int t=0;t<2;t++) s->learned[t]=pulses[t]/poses;
            s->local_now=.5f*(lo[0]+hi[0]);
            s->local_next=.5f*(lo[1]+hi[1]);
        }
    }
    int step=abs(winner-wrap(s->candidate+sign,n));
    bool consistent=s->candidate_dir==sign && (step<=1 || step>=n-1);
    s->votes=decisive ? (consistent ? s->votes+1 : 1) : 0;
    s->candidate=winner;
    s->candidate_dir=sign;
    float score=bound(82+4*margin-1.45f*mean,68,97);
    bool near=s->direction==sign && fabsf(error)<=460;
    /* After initialization a symmetric bend must not teleport the estimate.
       Corrections stay local, limited again per millimetre in update(). */
    if (s->votes>=(s->direction ? 3U : 5U) && good>=220 && (!s->direction || near)) {
        if (!s->direction) {
            s->position=candidate;
            s->direction=sign;
            s->correction=s->weight=0;
            s->settle=.14f;
        } else s->correction=bound(error*.72f,-90,90);
        s->age_mm=0;
        s->confidence=score;
        s->conflict=0;
        return;
    }
    if (!s->direction) return;
    if (good<250) {
        s->correction=0;
        s->confidence=fmaxf(0,s->confidence-5);
        return;
    }
    int dir=s->direction;
    int k=wrap((int)lroundf(s->position/COURSE_BIN_MM)-(dir>0),n);
    float *bank=s->cost[dir<0];
    int close=k;
    for (int j=-2;j<=2;j++) {
        int bin=wrap(k+j,n);
        if (bank[bin]+6*abs(j)<bank[close]) close=bin;
    }
    float residual=fabsf(obs-s->signature[wrap(close-2*dir,n)]*(dir<0 ? -.86f : 1.08f));
    bool diverging=informative && residual>18 && bank[close]>best+3*s->mass;
    if (diverging || residual>28) { if(s->conflict<10) ++s->conflict; }
    else if (s->conflict) s->conflict--;
    if (s->conflict>=3) {
        s->confidence=fmaxf(0,s->confidence-16);
        s->correction=0;
    } else if (residual<16 && !diverging && good>=300) {
        if (close!=k && abs(obs)>10 && bank[close]+12<bank[k]) {
            float anchor=wrap_mm((close+(dir>0))*COURSE_BIN_MM,length);
            s->correction=bound(.45f*distance_error(anchor-s->position,length),-55,55);
        }
        if (abs(obs)>10 && residual<11 && s->conflict==0) s->age_mm=0;
        if (s->age_mm<length*.55f || (informative && near)) {
            s->confidence=fminf(88,s->confidence+5);
        } else s->confidence=fmaxf(0,s->confidence-2);
    } else s->confidence=fmaxf(0,s->confidence-3);
    if (s->age_mm>length*.85f || s->conflict>=9 || s->confidence<=0) {
        s->confidence=s->weight=s->correction=0;
        // Keep integrating the last continuous position with zero map authority.
    }
}

static void preview_at(float position,int dir,const course_profile_t *p,float speed,course_guidance_t *g)
{
    int n=p->count;
    float lead=bound(20+.072f*speed,28,115);
    float bin=wrap_mm(position+dir*lead,n*COURSE_BIN_MM)/COURSE_BIN_MM-.5f;
    int a=(int)floorf(bin);
    float u=bin-a;
    a=wrap(a,n);
    int b=wrap(a+1,n);
    float turn=p->turn[a]+u*(p->turn[b]-p->turn[a]);
    float learned=p->steer[a]+u*(p->steer[b]-p->steer[a]);
    // Learned pulses include the old chassis trim. Preserve bend geometry
    // and lightly smooth the servo component of the preview.
    float prev=p->steer[wrap(a-1,n)], next=p->steer[wrap(b+1,n)];
    learned=.5f*learned+.25f*(prev+(p->steer[a]-prev)*u+p->steer[b]+(next-p->steer[b])*u);
    /* Reverse data can inform shape, never replay forward linkage trim. */
    float request=dir<0 ? -.0092f*turn : .006f*learned+.0032f*turn;
    float bend=bound((fabsf(turn)-5)/14,0,1);
    g->steer=bound(request*bend,-.60f,.60f);
    g->curvature=bound(dir*turn*bend/230,-.26f,.26f);
}

// A stripe can trim a nearby pose, never choose between opposite straights.
// Both marks on course 13 are near the middle of a short tangent.
bool target_map_fix(race_nav_t *s,const course_profile_t *p,char kind,float advanced)
{
    if (!s->direction || !p->verified || !p->count || s->confidence<58 || s->conflict ||
        s->settle>0 || !(advanced>=0 && advanced<=700)) return false;
    for (unsigned i=0;i<p->patch_count && i<3;i++) {
        if (p->patches[i].kind!=kind) continue;
        float error=distance_error(p->patches[i].mm+s->direction*advanced-s->position,p->count*COURSE_BIN_MM);
        if (!(fabsf(error)<=260)) return false;
        s->correction=bound(.50f*error,-80,80);
        return fabsf(error)<=145 && s->confidence>=65;
    }
    return false;
}

void race_nav_stripe(race_nav_t *s,const course_profile_t *p,uint8_t mask,bool odom,float ds)
{
    if (!s->sprint || !p->verified || p->count!=99 || p->id!=13 || !odom || ds<0) {
        s->dark_mm=0;
        s->mark_armed=false;
        return;
    }
    s->mark_hold_mm=fmaxf(0,s->mark_hold_mm-ds);
    if (__builtin_popcount((unsigned)mask)<6) {
        s->dark_mm=0;
        if (mask && !race_obscured(mask)) s->mark_armed=true;
        return;
    }
    s->dark_mm+=ds;
    if (!s->mark_armed || s->dark_mm<7 || s->mark_hold_mm>0) return;
    s->mark_armed=false;
    s->mark_hold_mm=800;
    if (!s->direction || s->confidence<58 || s->conflict || s->settle>0) return;
    float length=p->count*COURSE_BIN_MM;
    float best=300;
    for (unsigned i=0;i<p->patch_count;i++) {
        float error=distance_error(p->patches[i].mm-s->position,length);
        if (fabsf(error)<fabsf(best)) best=error;
    }
    // A known start disambiguates the two similar straights.  Allow
    // modest placement error, then distribute the trim over the next arc.
    float window=s->seeded ? 330.f : 240.f;
    if (fabsf(best)<=window) {
        s->correction=s->seeded ? bound(.62f*best,-120,120) : bound(.5f*best,-75,75);
    }
}

course_guidance_t race_nav_update(race_nav_t *s,course_run_t *r,const course_profile_t *p,
    unsigned speed,bool odom,float dt,float traveled,float delta,line_observation_t line,float mm_s)
{
    course_guidance_t g={.speed=speed};
    if (!p->verified || p->count<30 || p->count>COURSE_MAX_BINS) return g;
    float length=p->count*COURSE_BIN_MM;
    r->bad_odom_s=odom ? 0 : r->bad_odom_s+dt;
    if (r->bad_odom_s>.16f && (s->bins || s->weight || s->confidence || s->inside>0)) {
        reset_evidence(s);
        s->weight=s->confidence=0;
        // Lost travel invalidates an absolute start. Relocalize from
        // fresh bends rather than restoring a stale coordinate.
        if (s->sprint && s->seeded) {
            s->direction=0;
            s->seeded=false;
        }
        r->loss_reason=MAP_LOSS_ODOMETRY;
    }
    if (odom && traveled>0) {
        r->total_mm+=traveled;
        r->tail_cool_mm=fmaxf(0,r->tail_cool_mm-traveled);
        float remain=traveled;
        while (remain>.0001f) {
            float room=COURSE_BIN_MM-s->inside;
            float piece=fminf(remain,room);
            if (s->direction) {
                float adjust=bound(s->correction,-.28f*piece,.28f*piece);
                if(s->seeded) {
                    // Limit accumulated trim to a small neighbourhood of the
                    // marked origin plus encoder travel, including lap wraps.
                    float predicted=fmodf(p->start_mm+r->total_mm-remain,length);
                    float bias=distance_error(s->position-predicted,length);
                    float limit=fminf(350,.045f*length);
                    adjust=bound(bias+adjust,-limit,limit)-bias;
                }
                s->correction-=adjust;
                s->position=wrap_mm(s->position+s->direction*piece+adjust,length);
                s->age_mm+=piece;
            }
            s->inside+=piece;
            s->delta+=delta*piece/traveled;
            if (line.mask) s->visible+=piece;
            remain-=piece;
            if (piece>=room) match_bin(s,p);
        }
    }
    /* On a long blank continue the distance estimate but mark it as
       provisional, independent of the ordinary line-loss timer. */
    r->loss_s=line.mask ? fmaxf(0,r->loss_s-3*dt) : r->loss_s+dt;
    s->settle=fmaxf(0,s->settle-dt);
    float offset=fabsf(line.center);
    bool off=!line.mask || offset>=2.5f;
    s->optical_hold=off ? .105f : fmaxf(0,s->optical_hold-dt);
    bool trusted=s->direction && s->confidence>=(r->phase==COURSE_LOCKED ? 48 : 65) &&
                 s->conflict<3 && r->bad_odom_s<.04f && r->loss_s<.16f;
    r->phase=trusted ? COURSE_LOCKED : s->direction ? COURSE_DEGRADED : COURSE_LOCATING;
    if (trusted) r->loss_reason=0;
    else if (s->direction) r->loss_reason=!odom ? MAP_LOSS_ODOMETRY :
        r->loss_s>=.16f ? MAP_LOSS_BLANK : MAP_LOSS_TURN;
    float goal=trusted && s->settle<=0 && s->optical_hold<=0 && odom ?
        bound((s->confidence-46)/32,0,1) : 0;
    s->weight+=bound(goal-s->weight,-dt/.045f,dt/.30f);
    if (s->direction && s->weight>0 && line.mask && odom && s->conflict<3) {
        preview_at(s->position,s->direction,p,mm_s,&g);
        g.blend=s->weight*(s->seeded ? .72f : 1);
    }
    if (!s->direction && s->consensus_dir && odom && line.mask && offset<1.8f &&
        s->optical_hold<=0 && s->consensus_dir*line.center>=-.5f && speed>=55) {
        g.steer=bound(.008f*s->consensus_bend,-.42f,.42f);
        g.curvature=bound(s->consensus_bend/230,-.21f,.21f);
        g.blend=.24f;
    }
    if (s->sprint && speed>=80) {
        // Separate the current gyro reference from the servo lead. Unsure
        // poses fall back to line tracking. The short hold permits edge loss
        // even while the optical veto removes steering feed-forward.
        g.steer=g.curvature=g.blend=0;
        bool located=trusted && !s->conflict && s->confidence>=60;
        bool ready=(located || (s->local_match && !s->direction)) && odom && s->settle<=0 &&
            s->conflict==0 && r->loss_s<.12f && mm_s>550 && dt>0 && dt<=.020f;
        // Restore authority progressively after an optical veto.
        bool clear=line.mask && offset<2.5f;
        s->grip_weight=ready ? bound(s->grip_weight+(clear ? dt/.075f : -dt/.085f),0,1) : 0;
        if (ready) {
            float u=bound(s->inside/COURSE_BIN_MM,0,1);
            float change=s->local_next-s->local_now;
            float now=s->local_now+change*fmaxf(0,u-.5f);
            float ahead=bound(u-.5f+.0010f*mm_s,0,1);
            float lead=s->local_now+change*ahead;
            float request=s->learned[0]+ahead*(s->learned[1]-s->learned[0]);
            if (located) {
                // Current rotation and forward steering have different horizons.
                float bin=s->position/COURSE_BIN_MM-.5f;
                int a=wrap((int)floorf(bin),p->count);
                float frac=bin-floorf(bin);
                now=s->direction*(p->turn[a]+frac*(p->turn[wrap(a+1,p->count)]-p->turn[a]));
                preview_at(s->position,s->direction,p,mm_s,&g);
                request=g.steer;
                lead=g.curvature*230;
            }
            g.road_dps=bound(now/230.f,-.24f,.24f)*mm_s/2.70526f;
            g.pace_lock=true;
            float arc=located ? 1 : bound((fabsf(lead)-6)/16,0,1);
            g.curvature=bound(lead/230.f,-.23f,.23f)*arc;
            g.steer=bound(request,-.47f,.47f)*arc;
            // At a fixed start use the recorded position immediately,
            // but ease in the steering over the first measured bend.
            float authority=s->seeded ? .42f+.32f*bound((s->bins-12.f)/12.f,0,1) : .78f;
            if (clear) g.blend=authority*s->grip_weight*bound((mm_s-550)/240,0,1);
        }
    }
    return g;
}

bool blank_nav_step(blank_nav_t *b,const race_nav_t *s,const course_run_t *r,
    const course_profile_t *p,bool blank,bool eligible,bool odom,float dt,float ds,
    float measured_delta,float speed,float limit)
{
    if (!blank) {
        *b=(blank_nav_t){.armed=eligible && odom && r->phase==COURSE_LOCKED &&
            s->direction && s->confidence>=48 && s->conflict<3,
            .direction=s->direction,.position=s->position};
        return false;
    }
    if (!b->armed || !odom || !p->verified || p->count<30 || p->count>COURSE_MAX_BINS ||
        ds<0 || dt<=0 || dt>.075f || (b->age+=dt)>4.8f || (b->distance+=ds)>limit) {
        b->armed=false; return false;
    }
    b->position=wrap_mm(b->position+b->direction*ds,p->count*COURSE_BIN_MM);
    course_guidance_t g={0};
    preview_at(b->position,b->direction,p,speed,&g);
    int k=wrap((int)(b->position/COURSE_BIN_MM),p->count);
    float bend=bound(b->direction*p->turn[k]/230.f,-.30f,.30f);
    b->desired_delta+=bend*ds;
    b->measured_delta+=measured_delta;
    float correction=bound(.012f*(b->desired_delta-b->measured_delta),-.28f,.28f);
    b->steer=bound(g.steer+correction,-.80f,.80f);
    return true;
}

// The mark denotes the middle of the missing line. Bind it to the
// observed leading edge only, never to a predicted time of arrival.
// The private coordinate cannot rebase the lap counter or the race map.
static bool white_entry(blank_nav_t *b,const course_profile_t *p)
{
    float length=p->count*COURSE_BIN_MM;
    for (unsigned i=0;i<p->patch_count && i<3;i++) {
        if (p->patches[i].kind!='C' || p->patches[i].mm>=length) continue;
        float entry=wrap_mm(p->patches[i].mm-b->direction*222.5f,length);
        float offset=distance_error(entry-b->position,length);
        if (fabsf(offset)>fminf(540,.09f*length)) return false;
        // A different expected patch closer to this observation is ambiguous.
        for (unsigned j=0;j<p->patch_count && j<3;j++) {
            if (i!=j && fabsf(distance_error(p->patches[j].mm-b->position,length))<
                fminf(240,fabsf(offset))) return false;
        }
        b->position=entry;
        return true;
    }
    return false;
}

// Same angular normalization and tangent threshold as course_geometry.py.
// Compute once at start, outside the white interval. A constant radius
// is appropriate on a consistent arc; keep local shape on varying bends.
void white_nav_prepare(race_nav_t *s,const course_profile_t *p)
{
    if (!p->verified || p->count<30 || p->count>COURSE_MAX_BINS) return;
    int n=p->count,sum=0,peak=0;
    for (int i=0;i<n;i++) {
        sum+=p->turn[i];
        if (abs(p->turn[i])>peak) peak=abs(p->turn[i]);
    }
    float scale=abs(sum)>0 ? 6.2831853f/abs(sum) : 0;
    bool closed=scale>.002f && scale<.0039f;
    if (!closed) scale=1.f/(230.f*1.55f);
    float cut=bound(.30f*peak*scale,.034f,.075f);
    int start=0;
    while (start<n && fabsf(p->turn[start]*scale)>=cut) start++;
    if (start==n) start=0;
    for (int j=0;j<n;) {
        int at=wrap(start+j,n);
        float a=p->turn[at]*scale;
        if (fabsf(a)<cut) {s->gap_ratio[at]=0; j++; continue;}
        int end=j;float total=0;
        while (end<n) {
            float t=p->turn[wrap(start+end,n)]*scale;
            if (fabsf(t)<cut || t*a<=0) break;
            total+=t;
            end++;
        }
        float mean=total/(end-j);
        float blend=closed && end-j>=5 && end-j<=18 ? .85f : 0;
        for (;j<end;j++) {
            int k=wrap(start+j,n);
            float local=p->turn[k]*scale;
            s->gap_ratio[k]=bound(1.55f*(blend*mean+(1-blend)*local),-.26f,.26f);
        }
    }
}

static float path_ratio(const race_nav_t *s,const course_profile_t *p,float pos,int dir)
{
    float index=pos/COURSE_BIN_MM-.5f;
    int k=(int)floorf(index);
    float u=index-k;
    k=wrap(k,p->count);
    return dir*(s->gap_ratio[k]+u*(s->gap_ratio[wrap(k+1,p->count)]-s->gap_ratio[k]));
}

bool white_nav_step(blank_nav_t *b,const race_nav_t *s,const course_run_t *r,
    const course_profile_t *p,bool white,bool eligible,bool shoulder,bool odom,
    float dt,float ds,float measured,float speed,float limit)
{
    if (!odom || !(limit>0 && limit<=900) || !(dt>0 && dt<=.075f && ds>=0 && ds<=2+4500*dt) ||
        !isfinite(measured) || !isfinite(speed) || !p->verified ||
        p->count<30 || p->count>COURSE_MAX_BINS) {
        *b=(blank_nav_t){0};
        return false;
    }
    if (!white) {
        // A single noisy return must not restart a 600 mm blind interval.
        if (b->anchored && b->armed && b->distance>0 && (eligible || shoulder) &&
            (b->return_s+=dt)<.014f && b->distance+ds<=limit && b->age+dt<=4.8f) {
            b->position=wrap_mm(b->position+b->direction*ds,p->count*COURSE_BIN_MM);
            b->age+=dt; b->distance+=ds;
            b->desired_delta+=path_ratio(s,p,b->position,b->direction)*ds;
            b->measured_delta+=measured;
            return false;
        }
        bool near=shoulder && b->armed && !b->age && b->shoulder_s+dt<=.025f;
        float hold=near ? b->shoulder_s+dt : 0;
        blank_nav_step(b,s,r,p,false,eligible || near,odom,dt,ds,measured,speed,limit);
        b->shoulder_s=hold;
        if (b->armed && (!isfinite(s->position) || s->position<0 ||
            s->position>=p->count*COURSE_BIN_MM || abs(s->direction)!=1)) b->armed=false;
        if (b->armed) b->position=wrap_mm(s->position+s->direction*ds,p->count*COURSE_BIN_MM);
        return false;
    }
    b->return_s=0;
    if (!b->age && b->armed && limit>=300 && isfinite(b->position) && abs(b->direction)==1) {
        b->anchored=white_entry(b,p);
        if (b->anchored) {
            b->tangent=true;
            // Only hold a fixed heading if the full patch and its exit
            // are on a straight. A short side can lead straight into a bend.
            for (int d=-50;d<=750;d+=50)
                if (fabsf(path_ratio(s,p,wrap_mm(b->position+b->direction*d,p->count*COURSE_BIN_MM),
                                     b->direction))>.028f) b->tangent=false;
        }
    }
    if (!b->anchored) {
        if (b->shoulder_s>0) b->armed=false;
        return blank_nav_step(b,s,r,p,true,false,odom,dt,ds,measured,speed,limit);
    }
    if (!b->armed || (b->age+=dt)>4.8f || (b->distance+=ds)>limit) {
        *b=(blank_nav_t){0};
        return false;
    }
    float length=p->count*COURSE_BIN_MM;
    b->position=wrap_mm(b->position+b->direction*ds,length);
    float ratio=path_ratio(s,p,b->position,b->direction);
    b->desired_delta+=ratio*ds;
    b->measured_delta+=measured;
    // Integrate actual yaw, including inertia after leaving the curve.
    // Filter rate in time rather than dividing by a single encoder pulse.
    float residual=(ratio*ds-measured)/fmaxf(250,speed);
    b->rate+= (residual-b->rate*dt)/(.035f+dt);
    float heading=bound(b->desired_delta-b->measured_delta,-28,28);
    float trim=bound(.023f*heading+.58f*b->rate,-.32f,.32f);
    course_guidance_t lead={0};
    preview_at(b->position,b->direction,p,speed,&lead);
    float ahead=wrap_mm(b->position+b->direction*bound(.085f*speed,25,100),length);
    float future=path_ratio(s,p,ahead,b->direction);
    b->steer=bound(.24f*lead.steer+1.60f*future+trim,-.68f,.68f);
    float split=.6f*ratio+.4f*future;
    b->mix=bound(split/(1+.5f*fabsf(split))+.22f*trim,-.23f,.23f);
    return true;
}

void race_memory_start(race_memory_t *s,float period)
{
    memset(s,0,sizeof(*s));
    s->valid=period>=2000 && period<=50000;
    s->period=period;
    s->scale=1;
    s->cell=-1;
}

// Match a sustained stripe to the same stripe one revolution earlier.
// Opposite straights are never associated by appearance alone.
float race_memory_step(race_memory_t *s,float ds,uint8_t mask,bool odom)
{
    if (!s->valid) return ds;
    if (!odom || !isfinite(ds) || ds<0 || ds>75) {
        s->armed=false;
        s->stripe_mm=s->confidence=0;
        s->rejected=true;
        if (++s->bad>8) s->valid=false;
        return ds;
    }
    s->bad=0;
    s->distance+=ds;
    s->hold=fmaxf(0,s->hold-ds);
    if (__builtin_popcount((unsigned)mask)>=6) {
        s->stripe_mm+=ds;
        if (s->armed && s->stripe_mm>=8 && !s->hold) {
            s->armed=false;
            s->hold=fminf(700,.18f*s->period);
            float best=.035f*s->period;
            int found=-1;
            for (unsigned j=0;j<s->marks;j++) {
                float gap=s->distance-s->first_mark[j];
                int turns=(int)lroundf(gap*s->scale/s->period);
                if (turns<1 || turns>3) continue;
                float error=fabsf(gap-turns*s->period/s->scale);
                if (error<best) {best=error;found=j;}
            }
            if (found>=0) {
                float span=s->distance-s->first_mark[found];
                int turns=(int)lroundf(span*s->scale/s->period);
                float ratio=turns*s->period/span;
                if (ratio>=.97f && ratio<=1.03f) {
                    float gain=s->updates ? .34f : .72f;
                    s->scale+=gain*(ratio-s->scale);
                    // Limit phase correction to less than one and a half cells.
                    float phase=wrap_mm(s->phase+ds*s->scale,s->period);
                    float residual=distance_error(s->mark_phase[found]-phase,s->period);
                    s->trim=bound(.68f*residual,-95,95);
                    s->updates++;
                }
                s->first_mark[found]=s->distance;
            } else if (s->marks<3 && s->distance<s->period) {
                s->mark_phase[s->marks]=wrap_mm(s->phase+ds*s->scale,s->period);
                s->first_mark[s->marks++]=s->distance;
            }
        }
    } else {
        s->stripe_mm=0;
        if (mask && !race_obscured(mask)) s->armed=true;
    }
    float adjust=bound(s->trim,-.07f*ds,.07f*ds);
    s->trim-=adjust;
    float step=ds*s->scale+adjust;
    s->phase=wrap_mm(s->phase+step,s->period);
    return step;
}

static void learn_cell(race_memory_t *s)
{
    int k=s->cell;
    if (k<0) return;
    if (s->good>=.45f*s->period/RACE_CELLS && s->good>=.64f*s->covered) {
        float bend=bound(230*s->sum/s->good,-58,58);
        float servo=bound(100*s->wheel/s->good,-52,52);
        if (s->evidence[k] && fabsf(s->bend[k]-bend)>26) {
            s->evidence[k]--;
        } else {
            float w=s->evidence[k] ? .35f:1;
            s->bend[k]=lroundf(s->bend[k]+w*(bend-s->bend[k]));
            s->steer[k]=lroundf(s->steer[k]+w*(servo-s->steer[k]));
            if (s->evidence[k]<4) s->evidence[k]++;
        }
    } else if (s->evidence[k]) s->evidence[k]--;
    s->sum=s->good=s->covered=s->wheel=0;
}

static void finish_lap(race_memory_t *s,unsigned laps,float ds)
{
    learn_cell(s);
    bool pass=laps==s->lap+1 && !s->rejected &&
        s->sampled_mm>=.96f*s->period && s->sampled_mm<=1.04f*s->period &&
        s->reliable_mm>=.88f*s->sampled_mm;
    if (!pass) {
        // Discard stripe calibration and cell history together. The encoder
        // step for the first tick of the new lap was already integrated.
        race_memory_start(s,s->period);
        if (isfinite(ds) && ds>0 && ds<=75) s->phase=s->distance=ds;
    } else {
        memcpy(s->approved_bend,s->bend,sizeof(s->bend));
        memcpy(s->approved_steer,s->steer,sizeof(s->steer));
        memcpy(s->approved_evidence,s->evidence,sizeof(s->evidence));
        s->approved=true;
        s->cell=-1;
        s->sampled_mm=s->reliable_mm=s->uncertain_mm=s->confidence=0;
    }
    s->lap=laps;
}

bool race_memory_guide(race_memory_t *s,unsigned laps,float ds,float turn,float wheel,
    float speed,bool stable,line_observation_t line,course_guidance_t *g)
{
    if (!s->valid) return false;
    bool bad_step=s->bad>0;
    if (laps!=s->lap) finish_lap(s,laps,bad_step ? 0 : ds);
    if (bad_step || !isfinite(ds) || ds<0 || ds>75 || !isfinite(turn) ||
        !isfinite(speed) || !isfinite(wheel) || !isfinite(line.center)) {
        s->rejected=true;
        s->confidence=0;
        return false;
    }
    if (!ds) return false;
    float pos=s->phase*RACE_CELLS/s->period;
    int k=wrap((int)pos,RACE_CELLS);
    if (s->cell!=k) {
        learn_cell(s);
        s->cell=k;
    }
    s->covered+=ds;
    bool good=stable && speed>450 && line.mask && fabsf(line.center)<=2.05f;
    s->sampled_mm+=ds;
    if (good) {
        s->reliable_mm+=ds;
        s->uncertain_mm=0;
        s->good+=ds;
        s->sum+=turn;
        s->wheel+=wheel*ds;
    } else {
        s->uncertain_mm+=ds;
        if (s->uncertain_mm>220) s->rejected=true;
    }
    if (!s->approved || s->rejected || !good || speed<580 || fabsf(line.center)>1.55f) {
        s->confidence=0;
        return false;
    }
    // Start with the current and next two cells from the previous pass.
    int a=wrap(k+1,RACE_CELLS), b=wrap(k+2,RACE_CELLS);
    if (!s->approved_evidence[k] || !s->approved_evidence[a] || !s->approved_evidence[b]) {
        s->confidence=0;
        return false;
    }
    float u=bound(pos-floorf(pos)-.5f+.085f*speed*RACE_CELLS/s->period,0,2);
    int i=u<1 ? k:a, j=u<1 ? a:b;
    if (u>=1) u-=1;
    float bend=s->approved_bend[i]+u*(s->approved_bend[j]-s->approved_bend[i]);
    float pulse=s->approved_steer[i]+u*(s->approved_steer[j]-s->approved_steer[i]);
    float now=.7f*s->approved_bend[k]+.3f*s->approved_bend[a];
    if (fabsf(bend)<12 || now*bend<0 || bend*line.center<-18 ||
        (s->good>25 && fabsf(now-230*s->sum/s->good)>33)) {
        s->confidence=0;
        return false;
    }
    s->confidence=fminf(1,s->confidence+ds/80);
    float mix=s->approved_evidence[k]>=2 ? .51f : .36f;
    g->blend=mix*s->confidence*bound((speed-580)/220,0,1);
    g->steer=bound(.0076f*bend+(pulse*bend>0 ? bound(.002f*pulse,-.075f,.075f):0),-.42f,.42f);
    g->curvature=bound(bend/230,-.22f,.22f);
    g->road_dps=bound(now/230,-.24f,.24f)*speed/2.70526f;
    // Learned guidance is deliberately unable to authorize blind travel.
    return g->blend>0;
}
