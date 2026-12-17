#include "race_nav.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void learn(int dir) {
    race_memory_t m;
    race_memory_start(&m,9900);
    unsigned used=0;
    for(int i=0;i<6000;i++){
        int pos=(i*5)%10000,lap=i/2000;
        bool bend=(pos>=1200 && pos<2300) || (pos>=6200 && pos<7300);
        int band=pos%5000;
        int mask=(band>=2700 && band<2750)?255:24;
        float ds=race_memory_step(&m,5,mask,true);
        assert(ds>=4.4f && ds<=5.6f);
        course_guidance_t g={0};
        bool use=race_memory_guide(&m,lap,5,bend?dir:0,bend?.36f*dir:0,980,mask==24,(line_observation_t){.mask=mask},&g);
        if (!lap || mask==255) assert(!use);
        if (use){
            assert(!g.pace_lock && dir*g.steer>0 && dir*g.curvature>0 && g.blend<=.52f);
            assert((pos%5000)>850 && (pos%5000)<2600);
            used++;
        }
    }
    printf("direction %+d active %u scale %.5f mark updates %u phase %.1f\n",dir,used,m.scale,m.updates,m.phase);
    assert(used>380 && fabsf(m.scale-.99f)<.003f && m.updates==4);
    assert(fminf(m.phase,9900-m.phase)<175);
    for(int i=0;i<9;i++)race_memory_step(&m,5,0,false);
    assert(!m.valid);
    race_memory_start(&m,9900);
    assert(!m.marks && !m.updates && m.scale==1 && !m.confidence);
    for(int i=0;i<RACE_CELLS;i++) assert(!m.evidence[i]);
    for(int i=0;i<2500;i++) {
        race_memory_step(&m,5,(i>=200 && i<206)||(i>=2010&&i<2018)?255:24,true);
        course_guidance_t g={0};
        assert(!race_memory_guide(&m,i/1980,5,1,.3f,950,false,(line_observation_t){.mask=24},&g));
    }
    assert(!m.updates);
}
int main(void){
    learn(1);learn(-1);
    puts("PASS first lap silent, both directions, scale tracking, no blind authority, bad odometry and reset");
}
