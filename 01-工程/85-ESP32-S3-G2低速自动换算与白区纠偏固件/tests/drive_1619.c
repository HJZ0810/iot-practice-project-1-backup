#include "mission.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

// Post-return masks sampled from runs 1115, 1166, 1211 and a clean run.
// Run them at synthetic 5 ms intervals to test the handoff, not vehicle dynamics.
static car_config_t c;
static mission_t m;
static mission_input_t in;
static void start(void) {
    settings_defaults(&c); c.mode=1;
    mission_reset(&m);
    m.rejoining=m.fixed_ir=m.b_verified=m.seen_line=m.ir_active=true;
    m.target_side=1; m.shot_count=1; m.rejoin_ms=1000;
    in=(mission_input_t){.ms=1000,.encoders_ok=true,.imu_ok=true,.cruise_duty=40};
}
static mission_output_t step(unsigned mask) {
    in.track=mask;in.ms+=5;in.distance_mm+=1;
    return mission_update(&m,&c,in);
}
static void wait_line(unsigned mask,int ticks) {
    for(int n=0;n<ticks;n++){
        mission_output_t o=step(mask);
        if(!m.rejoining)fprintf(stderr,"early release mask=0x%02x at %.0f mm\n",mask,in.distance_mm);
        assert(m.phase==CAR_FOLLOW && m.rejoining && !o.brake && o.speed_mm_s>0);
        assert(!m.patch.bars && !m.lap_count && m.shot_count==1 && m.ir_active);
    }
}
int main(void){
    start();
    c.pan_left_deg=c.pan_right_deg=45; // exercise both calibration endpoints
    c.pan_center_us=1380; c.pan_left_us=1833; c.pan_right_us=900;
    assert(pan_goal_us(&c,-1)==1833 && pan_goal_us(&c,1)==900);
    c.pan_left_deg=30; c.pan_right_deg=60;
    assert(pan_goal_us(&c,-1)==1682 && pan_goal_us(&c,1)==740);
    for(int pause=0;pause<2;pause++) {
        mission_reset(&m);m.pause_at_patch=pause;m.phase=CAR_AIM;m.phase_ms=100;m.target_side=1;
        float pulse=1380;
        int frames=0;
        for(int ms=100;ms<=2150;ms+=5){
            mission_input_t i={.track=24,.ms=ms,.pan_command_us=lroundf(pulse),.wheels_still=true};
            mission_output_t o=mission_update(&m,&c,i);
            if(o.fire_addr){
                assert(++frames==1 && i.pan_command_us==740 && o.brake==pause);
                assert(pause ? ms>=850 : ms<=280);
                printf("PASS pan single-frame pause=%d, 60 deg, sent at +%d ms\n",pause,ms-100);
            }
            pan_slew(&pulse,o.pan_us,pan_rate(&c,!pause),5000);
        }
        assert(frames==1 && m.phase==CAR_FOLLOW && pulse==1380);
    }
    for(int patch=0;patch<2;patch++){
        start();mission_reset(&m);m.fixed_ir=true;
        for(int d=0;d<570;d++){
            in.ms+=5;in.distance_mm=d;in.track=d<100?24:patch && d<125?255:0;
            mission_output_t o=mission_update(&m,&c,in);
            if(d>=125)assert(o.speed_mm_s==c.target_mm_s && !o.brake);
        }
    }
    puts("PASS recognized plain and double stripe white at cruise");
    const unsigned patterns[][5]={{0x80,0xfc,0xe0,0xc0,0},{0,0xf0,0,0,0},
                                   {0,0xf0,0xc0,0,0},{0,0xff,0x06,0x0c,0},
                                   {0x01,0x0f,0x03,0x81,0x3c}};
    for (unsigned k=0;k<5;k++) {
        start();
        for(int j=0;j<5;j++)wait_line(patterns[k][j],10);
        wait_line(0,140);
        wait_line(0x18,4); wait_line(0,1); wait_line(0x18,4);
        mission_output_t o=step(0x18);
        assert(!m.rejoining && !m.ir_active && m.phase==CAR_FOLLOW && !o.brake && !o.fire_addr);
        printf("PASS return pattern %u, 700 ms blank, interrupted center and stable handoff\n",k);
    }
    start(); in.imu_ok=false; assert(step(0).brake && !strcmp(m.fault,"imu_lost"));
    start(); in.encoders_ok=false; assert(step(0).brake && !strcmp(m.fault,"competition_encoder"));
    start(); in.yaw_deg=19; assert(!step(0).brake && m.recovering_line);
    in.yaw_deg=29; assert(step(0).brake && !strcmp(m.fault,"pivot_offline"));
    start(); in.distance_mm=1000; assert(step(0).brake && !strcmp(m.fault,"pivot_offline"));
    start(); in.ms+=20000; assert(step(0).brake && !strcmp(m.fault,"pivot_offline"));
    puts("PASS IMU, encoders, heading, distance and time guards remain active");
}

