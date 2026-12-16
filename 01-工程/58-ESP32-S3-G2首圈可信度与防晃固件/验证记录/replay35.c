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
    while(scanf("%d %d %d %d %d",&seq,&mask,&v,&yaw,&lap)==5){
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        line_feedback_t fb={.race_patch=true,.sprint=true,.odometry_valid=true,
            .gyro_valid=true,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw,.yaw_dps=yaw};
        #ifdef FREE35
        fb.unmapped_sprint=true;
#endif
        line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,5,.005f,req,true,fb);
        float split=(o.left_duty-o.right_duty)*.01f;
        assert(isfinite(o.steering) && o.left_duty<=100 && o.right_duty<=100);
        int sway=0;
#ifdef NEW32
        sway=f.loss_s>0;
#endif
        printf("%d %d %d %d %.5f %.5f %.3f %d %d %.4f %.4f %.3f %.3f %.3f\n",seq,lap,mask,yaw,o.steering,split,f.duty,sway,o.exhausted,f.arc_s,f.exit_s,f.trend_pitch_s,f.yaw_slope,f.gyro_rate);
    }
}

