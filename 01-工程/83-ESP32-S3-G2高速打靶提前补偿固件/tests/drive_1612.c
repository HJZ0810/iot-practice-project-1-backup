#include "mission.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>

static void run_pan(int side, bool pause, int slew, int degrees)
{
    car_config_t c;
    settings_defaults(&c);
    assert(c.pan_center_us==1500 && c.pan_left_us==1833 && c.pan_right_us==1167);
    assert(c.pan_left_deg==30 && c.pan_right_deg==30);
    c.pan_left_deg=c.pan_right_deg=degrees;
    c.mode=1; c.pan_slew_us_s=slew;
    c.aim_advance_mm=c.right_aim_advance_mm=650;
    assert(!settings_validate(&c));
    mission_t m;
    mission_reset(&m);
    m.ir_repeat=pause;
    m.phase=CAR_AIM; m.phase_ms=100;
    m.pause_at_patch=pause; m.target_side=side;
    float pos=c.pan_center_us;
    int goal=pan_attempt_us(&c,side,pause?0:1);
    unsigned hit=0,send=0,home=0,frames=0,last=0,returns=0;
    for(unsigned t=100;t<4000;t+=5) {
        mission_input_t i={.ms=t,.distance_mm=pause ? 0 : .2f*(t-100),
            .pan_command_us=(int)lroundf(pos),.track=0x18,.wheels_still=pause && t>=600,
            .encoders_ok=true,.imu_ok=false};
        if(i.pan_command_us==goal && !hit) hit=t;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!mission_pivoting(&m) && m.phase!=CAR_FAULT);
        assert(!o.turn_left_pct && !o.turn_right_pct);
        if(!send) assert(o.brake==pause && o.pan_us==goal && o.first_frame==!!o.fire_addr);
        if(o.fire_addr) {
            assert(o.first_frame==(frames==0) && (!frames || (t-last>=240 && frames<3)));
            if(m.phase==CAR_RECENTER && !home)returns++;
            assert(i.pan_command_us==pan_attempt_us(&c,side,pause?frames:1));
            if(o.first_frame)send=t;
            last=t;frames++;
            assert(o.fire_addr==(side<0?c.left_addr:c.right_addr));
            assert(m.shot_count==1);
        }
        pan_slew(&pos,o.pan_us,pan_rate(&c,!pause),5000);
        if(m.phase==CAR_IR_HOLD)assert(hit && t-hit>=40 && (!pause || (i.wheels_still && o.brake)));
        if(send && pos==c.pan_center_us && !home)home=t;
        if(m.phase==CAR_FOLLOW && home) {
            assert(send>=hit+40 && home && !m.ir_active && frames==m.frame_count && !returns);
            if (pause) assert(frames==3 && hit-100>=(degrees==45?330U:220U) && t-last>=180);
            else assert(hit-100<=75 && t-100<400);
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
        run_pan(s,p,900,45);
        run_pan(s,p,900,30);
        run_pan(s,p,500,45);
        run_pan(s,p,500,30);
    }
    return 0;
}
