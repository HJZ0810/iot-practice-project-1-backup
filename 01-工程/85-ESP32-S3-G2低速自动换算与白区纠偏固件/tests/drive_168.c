#include "mission.h"
#include "line_follow.h"
#include <math.h>
#include <stdio.h>
#include <assert.h>
#include <string.h>

static car_config_t c;
static mission_input_t start(mission_t *m,int side) {
    mission_reset(m);
    m->fixed_ir=true; m->rejoining=true; m->target_side=side;
    m->seen_line=true; m->entry_deg=725;
    m->rejoin_ms=5000; m->rejoin_mm=830;
    return (mission_input_t){.ms=5000,.imu_ok=true,.encoders_ok=true,
        .yaw_deg=m->entry_deg,.distance_mm=m->rejoin_mm};
}

static int sample_log(void) {
    // Right turn on 1.6.7-g2. Replay measured all-white samples at 7575 ticks/m.
    const int ms[]={0,100,201,300,400,461}, ticks[]={0,74,250,480,713,842};
    const int yaw[]={0,1,1,2,2,2};
    mission_t m;
    mission_input_t i=start(&m,1);
    float first=0;
    for(int n=0;n<6;n++) {
        i.ms=5000+ms[n]; i.distance_mm=830+ticks[n]*500.f/7575;
        i.yaw_deg=725+yaw[n];
        mission_output_t o=mission_update(&m,&c,i);
        if(n==1) first=o.steering;
    }
    printf("REPLAY right, white 55.6 mm, steering at 100 ms %+.3f, result %s\n",
        first,m.fault?m.fault:mission_phase_name(m.phase));
    return m.phase==CAR_FOLLOW && first<-.25f;
}

static void check_masks(int side) {
    mission_t m;
    mission_input_t i=start(&m,side);
    i.track=24;
    for(int t=0;t<=40;t+=5,i.ms+=5) {
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.brake && !o.steering && m.rejoining==(t<40));
    }
    i=start(&m,side);
    for(int t=0;t<8;t++,i.ms+=5) {
        i.track=t%2 ? 0x81:255;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.steering && m.rejoining);
    }
    i.track=side==1 ? 128 : 1;
    mission_output_t o=mission_update(&m,&c,i);
    assert(o.steering*side>.5f && m.rejoining);
    i.track=0; i.ms+=5;
    o=mission_update(&m,&c,i);
    assert(o.steering*side>0 && m.rejoining);
    i.track=side==1 ? 12:48;
    for(int t=0;t<15;t++,i.ms+=5) {
        o=mission_update(&m,&c,i);
        assert(o.steering*side<0 && m.rejoining);
    }
    i=start(&m,side);
    for(int t=0;t<100;t+=5,i.ms+=5) {
        i.track=t==30 ? 0 : 24;
        o=mission_update(&m,&c,i);
        assert(m.rejoining==(t<75));
    }
    printf("PASS side %+d: centered bypass, edge priority, dropout, split marks, 40 ms stable center\n",side);
}

static void guards(void) {
    for(int k=0;k<8;k++) {
        mission_t m;
        mission_input_t i=start(&m,1);
        switch(k) {
        case 0: i.distance_mm+=86; break;
        case 1: i.ms+=1201; break;
        case 2: i.yaw_deg+=19; break;
        case 3: i.encoders_ok=false; break;
        case 4: i.yaw_dps=NAN; break;
        case 5: i.track=3; i.distance_mm+=186; break;
        case 6: i.track=6; i.ms+=2401; break;
        case 7: i.imu_ok=false; break;
        }
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_FAULT && o.brake && !o.speed_mm_s);
    }
    // With the body method the entire marked gap now precedes the turn.
    mission_t m; mission_reset(&m); m.fixed_ir=true;
    for(int d=0;d<=578;d++) {
        mission_input_t i={.ms=5*d,.distance_mm=d,.track=d<100?24:d<125?255:d<570?0:255,
            .imu_ok=true,.encoders_ok=true,.map_bridge=d>=125 && d<570,.gap_steer=.2f,.yaw_deg=.05f*d};
        mission_output_t o=mission_update(&m,&c,i);
        if (d<577) {
            assert(!o.fire_addr && !o.brake && !m.target_side && m.phase==CAR_FOLLOW);
            if (d>130 && d<570)assert(o.steering>.1f);
        } else assert(m.b_verified && m.phase==CAR_BRAKE && o.brake && m.target_side==1);
    }
    puts("PASS bounded search, encoder/IMU faults, mapped bend, no turn before second bar");
}

// Same 155 mm wheelbase and 180 mm lookahead as line_follow_regression.
static void model(int side,float offset,float lag) {
    mission_t m;
    mission_input_t i=start(&m,side);
    float y=side*offset, yaw=0, servo=0, speed=0, dt=.005f;
    float sensor=y;
    for(int t=0;t<500 && m.rejoining;t++) {
        sensor=y+180*sinf(yaw);
        i.track=0;
        for(int bit=0;bit<8;bit++)
            if(fabsf(sensor+(bit-3.5f)*10*cosf(yaw))<9.4f) i.track|=1<<bit;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT) fprintf(stderr,"fault %s offset %.0f sensor %.1f yaw %.1f dx %.1f\n",
            m.fault,offset,sensor,i.yaw_deg-m.entry_deg,i.distance_mm-830);
        assert(!o.brake && m.phase==CAR_FOLLOW && !o.fire_addr && !o.turn_left_pct && !o.turn_right_pct);
        if(!m.rejoining) break;
        assert(o.speed_mm_s<=110);
        if(!t) assert(o.steering*side<0);
        speed+=dt/(dt+.065f)*(o.speed_mm_s-speed);
        servo+=dt/(dt+lag)*(o.steering*.57f-servo);
        y+=speed*dt*sinf(yaw);
        float rate=speed/155*tanf(servo);
        yaw+=dt*rate;
        i.yaw_deg=m.entry_deg+57.29578f*yaw;
        i.yaw_dps=57.29578f*rate;
        i.ms+=5; i.distance_mm+=speed*dt;
    }
    assert(!m.rejoining && fabsf(sensor)<=6 && !m.lap_count && m.patch_mm[2]<0);
    // Follow the line for another metre with the duty setting from the log.
    line_follower_t follower={.duty=16};
    float peak=0, travel=0;
    for (int n=0;n<1200 && travel<1000;n++) {
        float front=y+180*sinf(yaw);
        peak=fmaxf(peak,fabsf(front));
        uint8_t mask=0;
        for(int bit=0;bit<8;bit++)
            if(fabsf(front+(bit-3.5f)*10*cosf(yaw))<9.4f) mask|=1<<bit;
        line_feedback_t fb={.odometry_valid=true,.gyro_valid=true,.traveled_mm=speed*dt,
            .yaw_dps=speed/155*tanf(servo)*57.29578f,.wheel_delta_mm=speed*dt*tanf(servo)};
        line_output_t out=line_follow_with_feedback(&follower,&c,mask,&mask,1,dt,50,true,fb);
        if(!mask || (n>=2 && out.brake)) fprintf(stderr,"FAIL offset %+.0f lag %.3f travel %.1f front %.1f yaw %.2f servo %.2f brake %d mask %u\n",side*offset,lag,travel,front,yaw*57.3f,servo,out.brake,mask);
        // line_follow confirms three consecutive observations on entry.
        assert(mask && out.brake==(n<2));
        float goal=22*fmaxf(0,(out.left_duty+out.right_duty)*.5f-5);
        speed+=dt/(dt+.065f)*(goal-speed);
        servo+=dt/(dt+lag)*(out.steering*.57f-servo);
        y+=speed*dt*sinf(yaw);
        yaw+=dt*speed/155*tanf(servo);
        travel+=speed*dt;
    }
    assert(travel>=1000 && fabsf(y)<12);
    printf("PASS model offset %+.0f mm lag %.0f ms: center at %.1f mm, sensor %+.1f mm, yaw %+.1f deg, next 1m peak %.1f mm\n",
        side*offset,lag*1000,i.distance_mm-830,sensor,i.yaw_deg-m.entry_deg,peak);
}

int main(void) {
    setbuf(stdout,NULL);
    settings_defaults(&c); c.mode=1;
    if(!sample_log()) return 1;
    guards();
    for(int side=-1;side<=1;side+=2) {
        check_masks(side);
        for(int mm=10;mm<=60;mm+=10) {
            model(side,mm,.055f);
            model(side,mm,.100f);
        }
    }
    return 0;
}
