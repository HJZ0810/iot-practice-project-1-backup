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
            p->wheel=in->wheel_turn_deg;p->yaw=heading;
            p->error=0;p->anchor=imu;
            // Only the opposite straight has a known absolute tangent.
            float error=0;
            if(p->kind==3 && zone==1 && imu && launch_valid && opposite_error(h,heading,in->yaw_dps,&error))
                p->error=patch_clip(error,9);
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
        if (line) {
            if(!p->good){p->return_ms=in->ms;p->end=d;}
            ++p->good;
        } else p->good=0;
        bool returned=p->good>=3 && (p->kind!=3 || (p->good>=5 && in->ms-p->return_ms>=20));
        bool expired=span>800 || in->ms-p->start_ms>4800;
        if (returned || expired) {
            if(returned && p->kind==3 && p->end-p->start>=300) {
                in->ai_white_ms=p->return_ms;
                in->ai_position=.5f*(p->start+p->end);
                p->crossed=true;
            }
            p->kind=0;p->blank=false;p->hist=0;p->block=d+100;
        } else {
            float wheel=in->wheel_turn_deg-p->wheel;
            float change=imu && p->anchor ? .9f*(heading-p->yaw)+.1f*wheel : wheel;
            float e=p->error+change;
            float rate_now=imu?in->yaw_dps:0;
            in->ai_hold=true;
            in->ai_trim=patch_clip(-.027f*e-.0019f*rate_now,.17f);
        }
    }
    if(!wide && !p->kind){
        p->hist=((p->hist<<1)|(unsigned)narrow)&4095;
        if(narrow){p->last_seen=in->ms;p->seen=true;}
    }
}
