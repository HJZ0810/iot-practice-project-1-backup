#include "mission.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static car_config_t c;
static mission_t m;
static mission_input_t in;
static void setup(int side){
    settings_defaults(&c); c.mode=1;
    mission_reset(&m);
    m.target_side=side; m.b_verified=side>0;
    m.rejoining=m.fixed_ir=m.seen_line=m.ir_active=m.ir_repeat=true;
    m.shot_count=1;m.ir_started=true;
    m.arc.leg=ARC_CENTER;m.entry_deg=m.pose_yaw=725;
    m.rejoin_ms=1000;m.pose_mm=m.rejoin_mm=100;
    in=(mission_input_t){.ms=1000,.imu_ok=true,.encoders_ok=true,.distance_mm=100,.yaw_deg=725,.cruise_duty=35};
}
static mission_output_t tick(int mask){
    in.ms+=5;in.distance_mm+=1;in.track=mask;
    return mission_update(&m,&c,in);
}
static void replay(int seq,int side,int mask,int l0,int r0,int l,int r,int err,int offset){
    setup(side);
    float dx=(l-l0+r-r0)*500.f/7575;
    m.return_drift=seq==147 ? -144.f : seq==209 ? -40.f : 0;
    in.distance_mm+=dx;in.yaw_deg-=err;
    in.ms+=offset;
    mission_output_t o=mission_update(&m,&c,(mission_input_t){.ms=in.ms,.imu_ok=true,.encoders_ok=true,
        .distance_mm=in.distance_mm,.yaw_deg=in.yaw_deg,.track=mask,.cruise_duty=35});
    assert(!o.brake && o.speed_mm_s>0);
    for(int t=0;t<20;t++){
        o=tick(mask);
        assert(!o.brake && o.speed_mm_s>0 && m.phase==CAR_FOLLOW && !m.fault);
    }
    assert(!m.rejoining && !m.ir_active && m.shot_count==1 && !m.patch.bars);
    printf("PASS seq %d side %d travel %.1f mm yaw %d mask %02x -> follow\n",seq,side,dx,err,mask);
}
int main(void){
    setbuf(stdout,NULL);
    // 10:34:08 and 10:34:54. Hold the last observed mask for 100 ms.
    replay(147,-1,12,46721,42640,51169,47115,4,1800);
    replay(209,-1,12,60701,56845,64568,60328,7,1540);
    replay(0,1,48,0,0,5620,5620,-7,2100);
    setup(-1);
    in.distance_mm+=446;
    for(int t=0;t<40;t++){
        mission_output_t o=tick(t<10?0:t<20?255:t<25?0x81:0x0c);
        assert(!o.brake && o.speed_mm_s>0 && m.phase==CAR_FOLLOW);
        if(t<25)assert(m.rejoining);
    }
    assert(!m.rejoining);
    puts("PASS transient blank, wide stripe, split mask and shoulder after old travel cutoff");
    for(int k=0;k<2;k++){
        setup(-1);mission_reset(&m);m.seen_line=true;
        for(int t=0;t<153;t++){
            mission_output_t o=tick(k?255:0);
            assert(!o.brake && o.speed_mm_s>0 && !m.fault);
        }
        assert(!tick(24).brake && !m.fault);
        for(int t=0;t<1500 && !m.fault;t++)tick(k?255:0);
        assert(m.fault);
    }
    puts("PASS temporary track loss and wide patch continue, sustained loss bounded");
}
