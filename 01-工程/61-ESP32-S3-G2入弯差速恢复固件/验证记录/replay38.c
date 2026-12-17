#include "course.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <stdlib.h>
static car_config_t c;
static course_profile_t profile;
int main(int argc,char **argv){
    if(argc!=2)return 1;
    settings_defaults(&c);
    #include "config31.inc"
    c.tail_peak_pct=75;
    course_run_t run={0};
    int mode=atoi(argv[1]);
    int seq,mask,v,yaw,lap;
    line_follower_t f={0};
    while(scanf("%d %d %d %d %d",&seq,&mask,&v,&yaw,&lap)==5){
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        line_feedback_t fb={.odometry_valid=true,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw,
          .race_patch=true,.sprint=true,.gyro_valid=true,.yaw_dps=yaw,.unmapped_sprint=true};
        bool tail=mode && !f.rejoin_pending && !f.catch_s && !f.loss_s && !f.rebound_s &&
                  !race_obscured(mask) && !f.patch_active;
        line_observation_t opt=line_observe(&c,mask,0,false);
        course_guidance_t g=course_guidance(&run,&profile,100,tail,true,.005f,fb.traveled_mm,fb.wheel_delta_mm,opt,f.steering,f.speed_mm_s);
#ifdef PULSE
        fb.entry_pulse=tail;
        fb.tail_split=g.split;
#endif
        line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,5,.005f,100,true,fb);
        float split=(o.left_duty-o.right_duty)*.01f;
        assert(o.left_duty>=0 && o.right_duty>=0 && o.left_duty<=100 && o.right_duty<=100);
        assert(isfinite(o.steering) && fabsf(o.steering)<=1.001f && !o.exhausted);
        if(o.tail_active)assert(!o.recovering && !o.brake && !o.bridging && mask && tail && o.tail_delta*o.steering>0);
        printf("%d %d %d %d %.5f %.5f %.3f %d %.4f %.4f %.4f %.4f\n",seq,lap,mask,yaw,o.steering,split,f.duty,o.recovering,o.tail_delta,g.split,f.catch_s,f.trend_pitch_s);
    }
}

