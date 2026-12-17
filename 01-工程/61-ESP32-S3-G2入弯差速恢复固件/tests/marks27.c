#include "race_nav.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
int main(void){
    race_memory_t m;
    race_memory_start(&m,9900);
    int seq,mask;float mm,prev=0;
    int updates=0;
    while(scanf("%d%f%d",&seq,&mm,&mask)==3){
        // Only retain known stripe observations. The timing of a leading
        // edge is approximate at the server's sample cadence.
        for(float left=mm-prev;left>.001f;){
            float ds=fminf(4,left);
            race_memory_step(&m,ds,left<12?mask:24,true);
            left-=ds;
        }
        prev=mm;
        printf("%d %.1f %.1f %.6f %u\n",seq,fmodf(mm,9900),m.phase,m.scale,m.updates);
        updates=m.updates;
    }
    assert(updates>=4);
}
