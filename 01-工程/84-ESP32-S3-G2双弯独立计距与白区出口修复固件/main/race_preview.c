#include "race_preview.h"
#include "g2_preview.h"
#include <stdio.h>
#include <string.h>
#ifndef CAR_HOST
#include "esp_attr.h"
#include "esp_timer.h"
#define FAST IRAM_ATTR
static inline uint32_t stamp(void){return (uint32_t)esp_timer_get_time();}
#else
#define FAST
static uint32_t simulated_us;
static inline uint32_t stamp(void){return simulated_us;}
#endif

// One writer (the control task). HTTP reads counters, never model history.
#define READ(x) __atomic_load_n(&(x),__ATOMIC_RELAXED)
#define PUT(x,v) __atomic_store_n(&(x),(v),__ATOMIC_RELAXED)
static uint32_t calls,applied,peak,slow,tail_model,idle_n,idle_sum,idle_peak,idle_bad;
typedef struct {
    g2_observation obs[21];
    uint32_t times[21];
    g2_filter filter;
    unsigned n;
    bool tail;
    float steer_delta,split_delta;
} window_t;
static window_t window;
static bool warning;
bool preview_risk(void){return warning;}
bool preview_benchmark(uint32_t out[4]){
    out[0]=READ(idle_n);out[1]=READ(idle_sum);out[2]=READ(idle_peak);out[3]=READ(idle_bad);
    return out[0]>=128;
}
// Shadow experiment: 100-350 ms loss or strong yaw reversal. Logging only.
static bool FAST exit_warning(const window_t *w){
    static const float k[]={-1.436058494f,0.636792836f,0.797986305f,-4.353140832f,-3.583375340f,4.730479372f};
    const g2_observation *v=w->obs+20;
    if(v->speed<=740 || fabsf(v->yaw)<40)return false;
    int j=10;
    while(j<20 && w->times[20]-w->times[j]>50000)j++;
    while(j>0 && w->times[20]-w->times[j-1]<=50000)j--;
    float a[2],b[2],s=copysignf(1,v->yaw);
    g2_center(v->line,a);g2_center(w->obs[j].line,b);
    float z=k[0]+k[1]*(v->speed-900)*.01f+k[2]*fabsf(v->yaw)/90.f+
        k[3]*a[0]*s*(3.5f/3)+k[4]*(a[0]-b[0])*s*(3.5f/3)+
        k[5]*(v->yaw-w->obs[j].yaw)*s/45.f;
    return z>=0;
}
void preview_gap(void){
    window.n=0;window.filter.valid=false;
    window.steer_delta=window.split_delta=0;
}
void preview_reset(void){
    preview_gap();
    PUT(calls,0);PUT(applied,0);PUT(peak,0);PUT(slow,0);PUT(tail_model,0);
}

static void FAST infer(const g2_model *model,const g2_observation *obs,g2_filter *filter,float *y){
    g2_preview(model,obs,filter,y);
}
static inline float bound(float x,float m){return fminf(m,fmaxf(-m,x));}
static inline bool visible(unsigned x){
    if(!x)return false;
    unsigned stripe=x>>__builtin_ctz(x);
    return stripe<=31 && !(stripe&(stripe+1));
}
static inline float correction(float error,float weight,float max,float prior,float step){
    float goal=bound(error*weight,max);
    if(goal*prior<0)prior=0;
    return prior+bound(goal-prior,step);
}

// The trained heads predict future *requests*. Apply only a small same-turn
// residual to the already slew-limited base output. No outer-wheel boost.
bool FAST race_preview_apply(preview_observation_t v,bool tail,bool release_only,float cap,
                       uint32_t now,uint32_t dt,preview_drive_t *d,unsigned *cost){
    window_t *w=&window;
    warning=false;
    *cost=0;
    bool eligible=v.target ? (!tail && v.request>=80 && v.request<=100) : v.request==100;
    if(!eligible || dt>10000 || !dt || !visible(v.line) || !v.raw ||
       __builtin_popcount((unsigned)v.raw)>=6 || !(v.speed>=120 && v.speed<=1200) ||
       !(fabsf(v.yaw)<=145 && fabsf(v.steer)<=1.01f && fabsf(v.diff)<=.43f) ||
       !(cap>0 && cap<=1) || (!tail && v.pulse)){
        preview_gap();return false;
    }
    if(w->n && (w->tail!=tail || now-w->times[w->n-1]>10000))preview_gap();
    w->tail=tail;
    if(w->n==21){
        memmove(w->obs,w->obs+1,20*sizeof(*w->obs));
        memmove(w->times,w->times+1,20*sizeof(*w->times));
        w->n--;
    }
    w->times[w->n]=now;
    w->obs[w->n++]=(g2_observation){v.steer,v.diff,v.yaw,v.speed,v.left_ticks,
        v.right_ticks,v.request,v.line,v.raw,v.pulse};
    if(w->n<21)return false;
    unsigned span=now-w->times[0];
    if(span<=85000 || span>=115000){preview_gap();return false;}
    if(stamp()-now>3100){PUT(slow,READ(slow)+1);preview_gap();return false;}
    float y[4];
    uint32_t begin=stamp();
    infer(tail?&g2_on:&g2_off,w->obs,&w->filter,y);
    warning=exit_warning(w);
    uint32_t end=stamp();
    *cost=end-begin;
    PUT(calls,READ(calls)+1);PUT(tail_model,tail);
    if(*cost>READ(peak))PUT(peak,*cost);
    if(end-now>4000 || *cost>850){
        PUT(slow,READ(slow)+1);preview_gap();return false;
    }
    if(!(fabsf(y[0])<=1.12f && fabsf(y[1])<=.5f && fabsf(y[2])<=155 &&
         y[3]>=100 && y[3]<=1250 && fabsf(y[3]-v.speed)<200)){
        preview_gap();return false;
    }
    // Leave the start, quiet straight, and all low speed corrections unchanged.
    if(v.speed<720 || (fabsf(v.steer)<.12f && fabsf(v.yaw)<22)){
        w->steer_delta=w->split_delta=0;return false;
    }
    float ds=0,dd=0;
    float split=d->left-d->right,outer=fmaxf(d->left,d->right);
    if(d->steer*v.steer>0 && fabsf(d->steer)>.045f && fabsf(y[0]-v.steer)<.62f){
        ds=correction(y[0]-v.steer,.105f,.024f,w->steer_delta,.005f);
        if(ds*d->steer>0){
            if(release_only || y[0]*v.steer<=0 || fabsf(d->steer+ds)>fabsf(v.steer))ds=0;
        }
    }
    if(outer>0 && fabsf(split)>1.5f && v.diff*split>0 && fabsf(y[1]-v.diff)<.32f){
        dd=correction(100*(y[1]-v.diff),.09f,1.2f,w->split_delta,.25f);
        // Never enlarge the entry pulse or override return damping.
        if(dd*split>0 && (release_only || v.pulse || fabsf(split+dd)>outer*cap))dd=0;
    }
    w->steer_delta=ds;w->split_delta=dd;
    if(fabsf(ds)<.0001f && fabsf(dd)<.01f)return false;
    d->steer=bound(d->steer+ds,1);
    if(split>0)d->right-=dd;else d->left+=dd;
    PUT(applied,READ(applied)+1);
    return true;
}

// Bounded, idle-only arithmetic test. No access to live actuation or run state.
void preview_idle(void){
    static g2_observation fixture[21];
    static g2_filter state;
    unsigned n=READ(idle_n);
    if(n>=128)return;
    if(!n)for(int i=0;i<21;i++)fixture[i]=(g2_observation){.steer=.2f,.diff=.07f,
        .speed=960,.yaw=32,.request=100,.line=12,.raw_latest=12,.left_ticks=i*38,.right_ticks=i*35};
    if(n==64)state.valid=false;
    float y[4];
    uint32_t t=stamp();
    infer(n>=64?&g2_on:&g2_off,fixture,&state,y);
    unsigned us=stamp()-t;
    if(!(fabsf(y[0])<1.2f && fabsf(y[1])<.6f && fabsf(y[2])<160 && y[3]>0 && y[3]<1300))
        PUT(idle_bad,READ(idle_bad)+1);
    if(us>READ(idle_peak))PUT(idle_peak,us);
    PUT(idle_sum,READ(idle_sum)+us);PUT(idle_n,n+1);
}
int preview_json(char *out,size_t size){
    return snprintf(out,size,"{\"idle_n\":%u,\"idle_sum_us\":%u,\"idle_peak_us\":%u,"
        "\"idle_invalid\":%u,\"calls\":%u,\"applied\":%u,\"peak_us\":%u,\"budget_skip\":%u,\"tail\":%u}",
        (unsigned)READ(idle_n),(unsigned)READ(idle_sum),(unsigned)READ(idle_peak),(unsigned)READ(idle_bad),
        (unsigned)READ(calls),(unsigned)READ(applied),(unsigned)READ(peak),(unsigned)READ(slow),(unsigned)READ(tail_model));
}

