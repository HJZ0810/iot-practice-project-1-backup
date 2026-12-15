#include "mission.h"
#include "line_follow.h"
#include <math.h>
#include <stdio.h>
#include <assert.h>

static void tail_case(int side,int mode)
{
    car_config_t c;settings_defaults(&c);
    line_follower_t f={.duty=100};
    float peak=0,outer_at_peak=0;
    int duration=0,release=0;
    if (mode==5) c.tail_peak_pct=0;
    if (mode==6) c.tail_peak_pct=48;
    for (int t=0;t<200;t++) {
        uint8_t mask=t<80 || t>=115 ? 24:side>0?192:3;
        line_feedback_t fb={.odometry_valid=mode!=2,.gyro_valid=mode!=3,.race_tail=mode!=1,
            .yaw_dps=side*(t<108?38:t<130?148:0),.traveled_mm=5.35f,.recording=mode==4,
            .wheel_delta_mm=side*(t<80?0:.9f),.tail_split=t>=88 && t<115?side*.19f:0};
        line_output_t o=line_follow_with_feedback(&f,&c,mask,&mask,1,.005f,100,true,fb);
        float outer=fmaxf(o.left_duty,o.right_duty),inner=fminf(o.left_duty,o.right_duty);
        float split=outer>0?1-inner/outer:0;
        assert(outer<=100 && inner>=0);
        if (split>peak) {peak=split; outer_at_peak=outer;}
        if (o.tail_active) {assert(t>=88 && t<115);duration+=5;}
        if (f.tail_release && t>=115 && !o.tail_active) release++;
        if (t>=115) assert(split<.301f);
    }
    if (mode==0 || mode==6) {
        assert(peak>=(mode==6?.47f:.62f) && peak<=.01f*c.tail_peak_pct+.001f);
        assert(duration<=150 && release>0);
        printf("PASS side=%d outer=%.1f inner=%.1f peak=%.1f%% duration=%d ms, center release.\n",
            side,outer_at_peak,outer_at_peak*(1-peak),peak*100,duration);
    } else assert(peak<=.301f && !duration);
}
int main(void)
{
    for(int side=-1;side<=1;side+=2) {
        for(int mode=0;mode<=6;mode++) tail_case(side,mode);
        car_config_t c;settings_defaults(&c);
        for(int mapped=0;mapped<=1;mapped++) {
            mission_t m;mission_reset(&m);
            for(int t=0;t<35;t++) {
                mission_input_t x={.track=t<18?(side>0?48:12):0,.distance_mm=5*t,
                    .ms=5*t,.imu_ok=true,.yaw_dps=t<=18?-65*side:0,.map_bridge=mapped && t>=18};
                mission_count_race_lap(&m,&c,x);
            }
            assert((m.lap.phase==LAP_WHITE)==mapped);
        }
    }
    puts("PASS ordinary split on opt-out, offline sensors or recording; sharp outward loss vs mapped gap.");
    return 0;
}
