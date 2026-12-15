#include "mission.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>

static void run_pan(int side, bool pause, int slew)
{
    car_config_t c;
    settings_defaults(&c);
    assert(c.pan_center_us==1500 && c.pan_left_us==1833 && c.pan_right_us==1167);
    c.mode=1; c.pan_slew_us_s=slew;
    c.aim_advance_mm=c.right_aim_advance_mm=650;
    assert(!settings_validate(&c));
    mission_t m;
    mission_reset(&m);
    m.phase=CAR_AIM; m.phase_ms=100;
    m.pause_at_patch=pause; m.target_side=side;
    float pos=c.pan_center_us;
    int goal=side<0 ? c.pan_left_us : c.pan_right_us;
    unsigned hit=0,send=0,home=0;
    for(unsigned t=100;t<4000;t+=5) {
        mission_input_t i={.ms=t,.distance_mm=pause ? 0 : .2f*(t-100),
            .pan_command_us=(int)lroundf(pos),.track=0x18,.wheels_still=pause && t>=600,
            .encoders_ok=true,.imu_ok=false};
        if(i.pan_command_us==goal && !hit) hit=t;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!mission_pivoting(&m) && m.phase!=CAR_FAULT);
        assert(!o.turn_left_pct && !o.turn_right_pct);
        if(!send) assert(o.brake==pause && o.pan_us==goal);
        if(o.fire_addr) {
            assert(hit && t-hit>=40 && !send && t-100>=(unsigned)c.aim_settle_ms);
            assert(!pause || (i.wheels_still && o.brake));
            assert(o.fire_addr==(side<0?c.left_addr:c.right_addr));
            send=t;
        }
        pan_slew(&pos,o.pan_us,slew,5000);
        if(send && pos==c.pan_center_us && !home)home=t;
        if(m.phase==CAR_FOLLOW) {
            assert(send && home && t-home>=40);
            printf("PASS MG996R side=%+d pause=%d slew=%d target=%d us reached=%u sent=%u centered=%u ms\n",
                side,pause,slew,goal,hit-100,send-100,home-100);
            return;
        }
    }
    assert(0);
}
int main(void)
{
    for(int s=-1;s<=1;s+=2)for(int p=0;p<=1;p++) {
        run_pan(s,p,2500);
        run_pan(s,p,500);
    }
    return 0;
}
