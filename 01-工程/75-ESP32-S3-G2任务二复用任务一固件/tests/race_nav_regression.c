#include "race_nav.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    assert(nav_turn_mm(5,-1,80,.005f,true)>0);
    assert(nav_turn_mm(5,1,-80,.005f,true)<0);
    assert(nav_turn_mm(5,-1,80,.005f,false)==-1);
    assert(nav_turn_mm(5,-1,NAN,.005f,true)==-1);
    assert(nav_turn_mm(5,1,-80,.05f,true)==1);
    puts("PASS G2 map yaw sign and invalid gyro fallback.");
    course_profile_t p={.count=100,.verified=true};
    for(int i=0;i<100;i++) p.turn[i]=p.steer[i]=(i%50>=12 && i%50<24) || (i%50>=38) ? 46 : 0;
    line_observation_t line={.mask=0x18};
    for (int dir=-1;dir<=1;dir+=2) {
        race_nav_t s;
        course_run_t r={0};
        race_nav_start(&s,&p);
        int shared=0;
        for(int i=0;i<4000;i++) {
            int k=(dir>0?i/20:199-i/20)%100;
            float turn=5*dir*p.turn[k]/230.f;
            course_guidance_t g=race_nav_update(&s,&r,&p,100,true,.005f,5,turn,line,1000);
            assert(!s.direction && r.phase==COURSE_LOCATING && g.speed==100);
            if (g.blend>0) {
                assert(g.blend<=.24f && dir*g.steer>0 && dir*g.curvature>0);
                shared++;
            }
        }
        assert(shared>0);
        for(int i=0;i<40;i++) {
            course_guidance_t g=race_nav_update(&s,&r,&p,100,false,.005f,0,0,line,1000);
            assert(g.blend==0);
        }
        assert(!s.bins && !s.consensus_dir);
    }
    puts("PASS G2 mirrored straights, forward/reverse local guidance without false lock.");
    p.marked=true;
    p.start_mm=9850;
    course_run_t r={0};
    race_nav_t s;
    race_nav_start(&s,&p);
    for(int i=0;i<80;i++) race_nav_update(&s,&r,&p,100,true,.005f,5,0,line,1000);
    assert(s.position==250 && s.weight>.6f);
    for(int i=0;i<160;i++) {
        course_guidance_t g=race_nav_update(&s,&r,&p,100,true,.005f,5,-2,(line_observation_t){0},1000);
        assert(g.blend==0 && g.speed==100);
    }
    assert(s.position==1050 && r.phase==COURSE_DEGRADED);
    puts("PASS G2 marked lap continuity and optical veto on blank.");
    return 0;
}
