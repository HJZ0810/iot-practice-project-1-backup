#include "mission.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>

static mission_t m;
static car_config_t c;
static mission_input_t in;
static float pulse;

static mission_output_t tick(int mask) {
    in.ms+=5;
    in.track=mask;
    in.pan_command_us=lroundf(pulse);
    mission_output_t out=mission_update(&m,&c,in);
    assert(m.phase!=CAR_FAULT);
    pan_slew(&pulse,out.pan_us,pan_rate(&c,!m.pause_at_patch),5000);
    return out;
}

static void run(int first,int pause,int repeat,int enabled) {
    pause|=repeat;
    settings_defaults(&c);
    c.mode=1; c.lap_source=1; c.lap_length_mm=5000;
    c.pan_left_deg=35; c.pan_right_deg=55;
    mission_reset(&m);
    m.target_laps=2; m.prepan=enabled; m.pause_at_patch=pause; m.ir_repeat=repeat;
    in=(mission_input_t){.ms=100,.wheels_still=true};
    pulse=c.pan_center_us;
    for(unsigned k=0;k<4;k++) {
        int side=(k%2)?-first:first;
        int addr=side<0?c.left_addr:c.right_addr;
        int next=enabled && k<3 ? -side : 0;
        in.distance_mm=500+k*2500;
        for(int j=0;j<80;j++) {
            in.distance_mm++;
            assert(!tick(24).fire_addr);
        }
        assert(m.lap_count==(unsigned)k/2);
        assert(pulse==pan_attempt_us(&c,enabled && k?side:0,repeat?0:1));
        in.wheels_still=!pause;
        for(int j=0;j<50;j++) {
            in.distance_mm++;
            mission_output_t out=tick(j<25?255:side<0?24:0);
            if (m.seen_targets & (side<0?1:2)) {
                assert(m.prealigned==(enabled && k>0));
                assert(out.fire_addr==((m.prealigned && !pause)?addr:0));
                break;
            }
            if(out.fire_addr || j==49)
                fprintf(stderr,"k=%u side=%d j=%d seen=%u phase=%d bars=%u narrow=%d allow=%.0f d=%.0f\n",
                    k,side,j,m.seen_targets,m.phase,m.patch.bars,m.had_narrow,m.patch.allow_from_mm,in.distance_mm);
            assert(!out.fire_addr && j<49);
        }
        in.wheels_still=true;
        for(int j=0;j<1000;j++) {
            // Complete the second bar before jumping to the next marker.
            if (!pause || j>400) in.distance_mm++;
            int d=pause ? j-400 : j;
            mission_output_t out=tick(side>0 && d<470 ? (d<445 ? 0:255) : 24);
            if (pause && !repeat && enabled && k && j==0) assert(out.fire_addr==addr);
            if (out.fire_addr) {
                assert(out.fire_addr==addr);
                assert((in.pan_command_us-c.pan_center_us)*(pan_goal_us(&c,side)-c.pan_center_us)>=0);
            }
            if(m.prepan_side)assert(out.pan_us==pan_attempt_us(&c,next,repeat?0:1));
        }
        assert(m.phase==CAR_FOLLOW && m.prepan_side==next);
        assert(pulse==pan_attempt_us(&c,next,repeat?0:1) && !m.ir_active && m.shot_count==k+1);
        assert(m.frame_count==(repeat?3:1)*(k+1));
    }
    in.distance_mm=10000;
    assert(tick(24).pan_us==c.pan_center_us && m.phase==CAR_FINISHED);
    printf("PASS two laps first=%d pause=%d repeat=%d prepan=%d\n",first,pause,repeat,enabled);
}

int main(void) {
    for(int n=0;n<16;n++)run(n&1?1:-1,!!(n&2),!!(n&4),!!(n&8));
}
