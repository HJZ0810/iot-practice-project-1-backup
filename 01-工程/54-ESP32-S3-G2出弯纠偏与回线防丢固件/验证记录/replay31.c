#include "race_nav.h"
#include "mission.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
static car_config_t c;
int main(void){
    settings_defaults(&c);
    #include "config31.inc"
    int seq,mask,v,yaw,lap;
    float sum[8]={0},opp[8]={0},prev=0,prevd=0;
    line_follower_t f={0};
    while(scanf("%d %d %d %d %d",&seq,&mask,&v,&yaw,&lap)==5){
        if(lap>7)break;
        uint8_t raw[5]={mask,mask,mask,mask,mask};
        line_feedback_t fb={.race_patch=true,.sprint=true,.odometry_valid=true,
            .gyro_valid=true,.traveled_mm=.005f*v,.wheel_delta_mm=.0135263f*yaw,.yaw_dps=yaw};
        line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,5,.005f,100,true,fb);
        float split=(o.left_duty-o.right_duty)*.01f;
        assert(isfinite(o.steering) && o.left_duty<=100 && o.right_duty<=100);
        sum[lap]+=fabsf(o.steering-prev)+fabsf(split-prevd);
        if(o.line.mask && fabsf(o.line.center)<=1.55f && fabsf((float)yaw)>34 && f.rejoin_pending && yaw*o.steering<0)
            opp[lap]+=.005f*(fabsf(o.steering)+fabsf(split));
        prev=o.steering;prevd=split;
    }
    for(int j=1;j<=7;j++)printf("%d %.4f %.5f\n",j,sum[j],opp[j]);
}
