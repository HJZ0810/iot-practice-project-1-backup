#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>

// One launch only. A is the left single bar, B the right pair, C the blank.
// No course id, map phase, curvature, line estimate or steering samples.
typedef struct { uint16_t length, a, b, c; } marker_hints_t;

// Distances are measured from launch, independent of A/B type.
static inline bool opposite_layout(marker_hints_t h)
{
    return h.length && ((h.a<h.c)!=(h.b<h.c)) &&
           abs(2*(int)h.c-h.length)*5<=h.length;
}

static inline bool parse_hints(const char *p,marker_hints_t *out)
{
    if (!p || p[0]!='M' || p[1]!='1') return false;
    p+=2;
    unsigned v[4];
    for(unsigned i=0;i<4;i++){
        if (*p++!=':' || *p<'0' || *p>'9') return false;
        unsigned x=0;
        while (*p>='0' && *p<='9') {
            x=x*10+(*p++-'0');
            if(x>50000) return false;
        }
        if ((!i && x<2000) || (i && x>=v[0])) return false;
        v[i]=x;
    }
    if (*p || v[1]==v[2] || v[1]==v[3] || v[2]==v[3]) return false;
    *out=(marker_hints_t){v[0],v[1],v[2],v[3]};
    return true;
}

static inline int hint_gap(int mm,int position,int length)
{
    int gap=mm-position;
    if (gap>length/2) gap-=length;
    if (gap<-length/2) gap+=length;
    return gap;
}

// Use the opposite straight only, after the turn. Ignore the reference
// on other sides of the circuit or if the yaw estimate is implausible.
static inline bool opposite_error(marker_hints_t h,float yaw,float rate,float *error)
{
    if(!h.length || abs(2*(int)h.c-h.length)*5>h.length ||
       !isfinite(yaw) || !isfinite(rate) || fabsf(rate)>100) return false;
    float e=yaw-180.f;
    e-=360.f*roundf(e/360.f);
    if(fabsf(e)>18 || (fabsf(rate)>55 && fabsf(e)>9)) return false;
    *error=e;
    return true;
}
