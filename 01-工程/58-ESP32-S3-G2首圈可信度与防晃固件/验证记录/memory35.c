#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
int main(int argc,char **argv){
    int req=argc==2 && argv[1][0]=='9'?96:100;
    settings_defaults(&c);
    #include "config31.inc"
    int seq,mask,v,yaw,lap;
    line_follower_t f={0};
    race_memory_t m;
    race_memory_start(&m,9900);
    int last=0,used=0,loss=0;
    while(scanf("%d %d %d %d %d",&seq,&mask,&v,&yaw,&lap)==5){
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        line_feedback_t fb={.race_patch=true,.sprint=true,.odometry_valid=true,
            .gyro_valid=true,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw,.yaw_dps=yaw};
        #ifdef FREE35
        fb.unmapped_sprint=true;
#endif
        if(lap!=last){
            if(last) printf("lap %d, recovery ticks %d, guidance ticks %d\n",last,loss,used);
            last=lap;used=loss=0;
        }
        course_guidance_t g={0};
        float ds=fb.traveled_mm;
        race_memory_step(&m,ds,mask,true);
        float turn=nav_turn_mm(ds,fb.wheel_delta_mm,yaw,.005f,true);
        bool stable=!f.rejoin_pending && !f.loss_s && !race_obscured(mask) &&
            !f.patch_active && !f.rebound_s && fabsf((float)yaw)<115;
        bool learn=race_memory_guide(&m,lap-1,ds,turn,f.steering,f.speed_mm_s,
            stable,line_observe(&c,mask,0,false),&g);
        used+=learn;
        assert(!learn);
        line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,5,.005f,req,true,fb);
        loss+=o.recovering;
        if(o.recovering || f.loss_s>0 || f.rebound_s>0 || f.sway_s>0) m.rejected=true;
    }
    printf("lap %d, recovery ticks %d, guidance ticks %d\n",last,loss,used);
}

