#include "course.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
static car_config_t c;
int main(int argc,char **argv){
    if(argc!=4)return 1;
    settings_defaults(&c);
#ifdef NEW
    #include "config31.inc"
#else
    course_run_t run={0};
#endif
    c.track_steer_rate=atoi(argv[1]);
    c.track_diff_assist_pct=atoi(argv[2]);
    int mode=atoi(argv[3]);
    int seq,mask,v,yaw,lap;
    line_follower_t f={0};
    while(scanf("%d %d %d %d %d",&seq,&mask,&v,&yaw,&lap)==5){
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        line_feedback_t fb={.odometry_valid=true,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw};
#ifdef NEW
        fb.race_patch=fb.sprint=fb.gyro_valid=true;
        fb.yaw_dps=yaw;
        fb.unmapped_sprint=mode;
#else
        line_observation_t opt=line_observe(&c,mask,0,false);
        course_guidance_t g=course_tail(&run,(course_guidance_t){.speed=100},mode,true,.005f,opt,f.steering,f.speed_mm_s,false);
        fb.tail_split=g.split;
#endif
        line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,5,.005f,100,true,fb);
        printf("%d %d %d %d %.5f %.5f %.3f %d %d %d\n",seq,lap,mask,yaw,o.steering,(o.left_duty-o.right_duty)*.01f,f.duty,o.recovering,o.exhausted,o.tail_active);
    }
}
