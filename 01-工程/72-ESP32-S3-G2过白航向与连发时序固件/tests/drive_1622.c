#include "mission.h"
#include "pan_servo.h"
#include "ir_reply.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    const uint8_t wire[]={0x51,1,1};
    for(unsigned cut=0;cut<=3;cut++) {
        ir_reply_t rx={0};char raw[48]={0};
        ir_reply_feed(&rx,raw,wire,cut,100);
        ir_reply_feed(&rx,raw,wire+cut,3-cut,105);
        assert(rx.ack==3 && !strcmp(raw,"51 01 01"));
        uint8_t noise=0x99;
        ir_reply_feed(&rx,raw,&noise,1,110);
        assert(!rx.ack);
        ir_reply_feed(&rx,raw,wire,3,120);
        assert(rx.ack==3);
    }
    for(int side=-1;side<=1;side+=2)for(int code=1;code<=2;code++) {
        car_config_t c;settings_defaults(&c);
        c.mode=1;c.left_addr=c.right_addr=code;
        assert(!settings_validate(&c));
        mission_t m;mission_reset(&m);
        m.phase=CAR_AIM;m.phase_ms=10;m.seen_line=true;
        m.target_side=side;m.seen_targets=side<0?1:2;m.ir_repeat=true;
        mission_input_t in={.ms=500,.track=24,.wheels_still=true,
            .pan_command_us=pan_attempt_us(&c,side,0)};
        mission_output_t o=mission_update(&m,&c,in);
        assert(!o.fire_addr && o.brake);
        in.ms+=60;
        o=mission_update(&m,&c,in);
        assert(o.fire_addr==code && o.first_frame && m.shot_count==1);
        m.ir_acked=true;
        for(int j=0;j<1000;j++) {
            in.ms+=5;
            in.pan_command_us=m.phase==CAR_RECENTER?c.pan_center_us:pan_goal_us(&c,side);
            o=mission_update(&m,&c,in);
            assert(!o.fire_addr && m.frame_count==1 && m.phase!=CAR_FAULT);
        }
        assert(m.phase==CAR_FOLLOW && !m.ir_active);
    }
    puts("PASS split replies, reply edge reset, equal left/right codes, acknowledgement stops repeat without stopping mission");
}
