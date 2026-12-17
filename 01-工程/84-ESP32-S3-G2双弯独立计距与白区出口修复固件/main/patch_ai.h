#pragma once
#include "patch_tree.h"
#include "mission.h"
#include "marker_hints.h"
#include <math.h>

// One classifier for the moving pan head. State only aggregates observations,
// deduplicates a passage and maintains the inertial reference while blind.
typedef struct {
    uint32_t hist, last_seen, start_ms, return_ms;
    unsigned peak, kind, lap, support, good, wide_ticks;
    float bar, start, end, wheel, yaw, error, edge, bar2, block;
    bool blank, crossed, ack_bar, anchor, seen;
    bool opposite_gap;
    float exit_until, entry_heading, approach_mm, approach_start;
    unsigned edge_streak;
    int return_side, departure_side;
} patch_ai_t;

static inline float patch_clip(float x,float a){return fminf(a,fmaxf(-a,x));}

static inline void patch_step(patch_ai_t *p,mission_input_t *in, const mission_t *m,
        marker_hints_t h,int zone,float heading,bool imu,bool launch_valid,bool odom,
        const uint8_t *raw,size_t n,unsigned skipped)
{
    in->ai_patches=true;
    float d=in->distance_mm;
    unsigned mask=in->track, count=__builtin_popcount(mask);
    bool wide=count>=5 && (mask&24), narrow=count && count<=4 && (mask&60) && !(mask&129);
    unsigned rate=imu?(unsigned)fminf(255,fabsf(in->yaw_dps)):0;
    if (m->lap_count!=p->lap) *p=(patch_ai_t){.lap=m->lap_count};
    if (m->finish_target_mm>0 || m->phase>=CAR_FINISHED) return;
    bool fixed=opposite_layout(h);
    // Trust the recent line-aligned tangent over accumulated yaw drift.
    if(!p->kind && !p->blank && mask){
        if(narrow && (mask&24) && odom && imu && rate<=24){
            if(!p->approach_mm || fabsf(heading-p->entry_heading)>2.0f){
                p->approach_start=d;p->entry_heading=heading;
            }
            p->approach_mm=d-p->approach_start+1;
        } else p->approach_mm=0;
    }
    unsigned tail=0;
    // Two fresh samples of the trailing state suppress a single bad read.
    if (n>=2 && !skipped) {
        unsigned x=raw[n-1],y=raw[n-2];
        if (!x && !y && !mask) tail=2;
        else if (narrow && (x&60) && (y&60) &&
            __builtin_popcount(x)<=4 && __builtin_popcount(y)<=4) tail=1;
    }
    if (!p->kind) {
        if (wide && d>=p->block) {
            if (!p->peak) {p->bar=d;p->support=__builtin_popcount(p->hist);p->wide_ticks=0;}
            ++p->wide_ticks;
            if(count>p->peak)p->peak=count;
            p->edge=d;
        } else if (p->peak) {
            if(tail && p->seen && odom && d-p->edge<=16) {
                unsigned width=(unsigned)fmaxf(0,d-p->bar+.5f);
                unsigned x[]={width,p->peak,tail,p->support,rate,(unsigned)zone,0};
                unsigned label=patch_infer(x);
                if ((label==1 || label==2) && width>0 && p->wide_ticks>=2) {
                    if(fixed && label==1) p->exit_until=d+460.f;
                    in->ai_event=label;
                    in->ai_position=.5f*(d+p->bar);
                    p->block=d+130;
                    if(label==2){
                        p->kind=2;p->start=d;p->start_ms=in->ms;
                        p->good=0;p->ack_bar=false;p->bar2=0;
                    }
                }
                p->peak=0;
            } else if (d-p->edge>16 || skipped) p->peak=0;
        }
        if (!mask && !p->kind && !p->peak && p->seen && d>=p->block) {
            if(!p->blank){
                p->blank=true;p->start=d;p->start_ms=in->ms;
                p->support=__builtin_popcount(p->hist);
            }
            if(tail==2 && odom && d-p->start<(zone==1?90:48) && in->ms-p->last_seen<160 &&
                    !p->crossed && m->lap.phase==LAP_CLEAR) {
                unsigned x[]={0,0,tail,p->support,rate,(unsigned)zone,(unsigned)(d-p->start)};
                if(patch_infer(x)==3){
                    p->kind=3;p->good=0;
                }
            }
        } else p->blank=false;
        if(p->kind) {
            p->opposite_gap=fixed && zone==1 && p->kind==3;
            p->return_side=0;
            p->wheel=in->wheel_turn_deg;p->yaw=heading;
            p->error=0;p->anchor=imu;
            // Only the opposite straight has a known absolute tangent.
            float error=0;
            if(p->kind==3 && zone==1 && imu && launch_valid && opposite_error(h,heading,in->yaw_dps,&error))
                p->error=p->opposite_gap ?
                    (p->approach_mm>=65.f ? patch_clip(heading-p->entry_heading,1.5f) : patch_clip(error,2.5f)) :
                    patch_clip(error,9);
            p->approach_mm=0;
        }
    }
    if (p->kind) {
        float span=d-p->start;
        if(p->kind==2 && wide && !p->ack_bar){
            if(!p->bar2)p->bar2=d;
            if(d-p->bar2>=4){
                p->ack_bar=true;
                in->ai_pair=true;
                in->ai_position=.5f*(p->bar+d);
            }
        } else if (!wide && !p->ack_bar)p->bar2=0;
        bool clean=tail==1;
        // In the middle of a 0.6 m gap ignore a short reflection even
        // if the direction estimator would normally take the edge.
        bool line=clean || (span>350 && count && count<=3 && !(mask&129) && !wide);
        // In a known 0.6 m gap, an early ink mark must not hand steering back
        // to optics. Still allow a sustained real line to cancel a false gap.
        bool early=p->opposite_gap && span<400.f;
        bool edge_ok=(p->opposite_gap && !early) ||
                     (fixed && p->kind==2 && (p->ack_bar || span>=65.f));
        if(edge_ok){
            unsigned bits=mask ? mask>>__builtin_ctz(mask) : 0;
            bool contiguous=bits && !(bits&(bits+1)) && count<=3;
            line=contiguous && n>=2 && !skipped && (raw[n-1]&mask) && (raw[n-2]&mask);
            int side=(mask&15)==0 ? 1 : (mask&240)==0 ? -1 : 0;
            if(side*p->return_side<0)p->good=0;
            p->return_side=side;
        }
        if (line) {
            if(!p->good){p->return_ms=in->ms;p->end=d;}
            ++p->good;
        } else p->good=0;
        bool returned=p->good>=3 && (p->kind!=3 || (p->good>=5 && in->ms-p->return_ms>=20));
        if(p->opposite_gap && p->good && p->end-p->start<400.f)
            returned=returned && d-p->end>=70.f;
        else if(edge_ok && (mask&129))
            returned=p->good>=4 && in->ms-p->return_ms>=12 && d-p->end>=10;
        bool expired=span>800 || in->ms-p->start_ms>4800;
        if (returned || expired) {
            if(returned && p->kind==3 && p->end-p->start>=(p->opposite_gap?400:300)) {
                in->ai_white_ms=p->return_ms;
                in->ai_position=.5f*(p->start+p->end);
                p->crossed=true;
            }
            if(fixed && (p->kind==2 || p->opposite_gap))
                p->exit_until=d+(p->kind==2?460.f:920.f);
            p->kind=0;p->blank=false;p->hist=0;p->block=d+100;
        } else {
            float wheel=in->wheel_turn_deg-p->wheel;
            float change=imu && p->anchor ? .9f*(heading-p->yaw)+.1f*wheel : wheel;
            float e=p->error+change;
            float rate_now=imu?in->yaw_dps:0;
            in->ai_hold=true;
            in->ai_trim=patch_clip(-.027f*e-.0019f*rate_now,.17f);
            if(edge_ok && p->good>=3 && (mask&129))
                in->ai_trim=patch_clip(in->ai_trim+.08f*p->return_side,.17f);
        }
    }
    // Only protect verified patch exits, not normal task-one steering.
    if(fixed && !p->kind && odom && d<p->exit_until){
        int side=(mask&15)==0 ? 1 : (mask&240)==0 ? -1 : 0;
        bool edge=mask && !(mask&24) && count<=3 && side &&
            !skipped && n>=2 && (raw[n-1]&mask) && (raw[n-2]&mask);
        if(edge){
            p->edge_streak=side==p->departure_side ? p->edge_streak+1 : 1;
            p->departure_side=side;
        }else p->edge_streak=0;
        in->patch_exit=true;
        if(p->edge_streak>=2 && imu && side*in->yaw_dps<55)
            in->patch_departure=side;
    } else p->edge_streak=0;
    if(!wide && !p->kind){
        p->hist=((p->hist<<1)|(unsigned)narrow)&4095;
        if(narrow){p->last_seen=in->ms;p->seen=true;}
    }
}
