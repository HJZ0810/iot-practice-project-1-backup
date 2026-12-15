#include "mission.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static car_config_t config(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.mode=1;
    return c;
}

static void replay(int side,int degrees,float slip,float lag)
{
    car_config_t c=config();
    c.pivot_left_deg=-degrees;c.pivot_right_deg=degrees;
    c.left_addr=2;c.right_addr=1;
    assert(!settings_validate(&c));
    mission_t m;mission_reset(&m);
    m.phase=CAR_BRAKE;m.target_side=side;m.fixed_ir=true;
    float base=side*735.5f;
    mission_input_t i={.yaw_deg=base,.wheels_still=true,.encoders_ok=true,.imu_ok=true,
        .distance_mm=678,.track=24};
    int frames=0;unsigned moving=0;
    float at=0;
    for(i.ms=5;i.ms<25000 && m.phase!=CAR_FOLLOW;i.ms+=5) {
        mission_output_t o=mission_update(&m,&c,i);
        assert(o.speed_mm_s==0 && o.pan_us==c.pan_center_us && m.lap_count==0);
        if(m.phase==CAR_FAULT) fprintf(stderr,"FAULT %s side %d deg %d t %u err %.2f pos %.2f\n",m.fault,side,degrees,i.ms,m.turn_error,i.yaw_deg-base);
        assert(m.phase!=CAR_FAULT);
        if(o.fire_addr){
            at=side*(i.yaw_deg-base);
            assert(o.brake && i.wheels_still && fabsf(i.yaw_dps)<4 && !frames);
            assert(at>=degrees && at<=degrees+2 && o.fire_addr==(side>0?1:2));
            frames++;
        }
        float l=o.pivot_pct+o.pivot_trim,r=-o.pivot_pct+o.pivot_trim;
        if(o.pivot_pct) {
            assert(l*r<0 && fabsf(l)<=38.01f && fabsf(r)<=38.01f);
            moving=i.ms;
        }
        i.pivot_left_mm+=l*.041f;i.pivot_right_mm+=r*.039f;
        i.pivot_drift_mm=.5f*(i.pivot_left_mm+i.pivot_right_mm);
        i.yaw_dps+=(o.pivot_pct*slip-i.yaw_dps)*5/(lag+5);
        i.yaw_deg+=i.yaw_dps*.005f;
        i.wheels_still=i.ms-moving>=120;
        i.track=m.phase==CAR_BRAKE ? 24 : 255;
    }
    assert(frames==1 && m.phase==CAR_FOLLOW && m.rejoining && m.park_mm==678);
    assert(fabsf(i.yaw_deg-base)<=1.5f && m.parked_line==24);
    for(int t=0;t<18;t++){
        i.ms+=5; i.distance_mm+=.5f;i.track=t<5?0:24;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.fire_addr && m.phase==CAR_FOLLOW);
        if(t<13) assert(m.rejoining && o.speed_mm_s<=110);
    }
    assert(!m.rejoining);
    printf("PASS pivot %+d deg, actual %+.2f, return %+.2f, lag %.0f ms, 1 frame, line stable\n",side*degrees,side*at,i.yaw_deg-base,lag);
}

static void guards(void)
{
    car_config_t c=config();
    c.pivot_right_deg=70;
    for (int k=0;k<7;k++) {
        mission_t m;mission_reset(&m);m.fixed_ir=true;m.target_side=1;m.phase=CAR_BRAKE;
        mission_input_t i={.ms=151,.imu_ok=true,.encoders_ok=true,.wheels_still=true,.track=24};
        mission_update(&m,&c,i);
        i.pivot_left_mm=100;i.pivot_right_mm=-100;
        i.yaw_deg=70;
        switch(k) {
            case 0:i.yaw_deg=69.95f;break;
            case 1:i.yaw_deg=73;break;
            case 2:i.wheels_still=false;break;
            case 3:i.imu_ok=false;break;
            case 4:i.encoders_ok=false;break;
            case 5:i.pivot_drift_mm=56;break;
            case 6:i.pivot_left_mm=i.pivot_right_mm=0;break;
        }
        for(i.ms=160;i.ms<900;i.ms+=5) {
            mission_output_t o=mission_update(&m,&c,i);
            assert(!o.fire_addr && !m.shot_count);
        }
        if(k>=3) assert(m.phase==CAR_FAULT);
    }
    mission_t m;mission_reset(&m);m.fixed_ir=true;m.rejoining=true;
    mission_input_t i={.ms=300,.imu_ok=true,.encoders_ok=true,.distance_mm=56};
    mission_output_t o=mission_update(&m,&c,i);
    assert(o.brake && m.phase==CAR_FAULT && !strcmp(m.fault,"pivot_offline"));
    puts("PASS pivot short by 0.05 deg, overshoot, motion, sensor loss, drift, no wheel travel and missing line");
}

static void course(int a,int b,int map)
{
    car_config_t c=config(); c.lap_length_mm=5000;
    c.left_addr=map?2:1;c.right_addr=3-c.left_addr;
    mission_t m;mission_reset(&m);m.fixed_ir=true;
    mission_input_t i={.imu_ok=true,.encoders_ok=true,.wheels_still=true};
    unsigned frames=0;
    for (i.ms=5;i.ms<60000 && m.phase!=CAR_FINISHED;i.ms+=5) {
        int d=(int)i.distance_mm;
        int slot=(d-500)/1500,offset=d-500-slot*1500;
        i.track=24;
        if(offset>=0 && offset<495) {
            if(slot==a && offset<25) i.track=255;
            if(slot==b) i.track=offset<25 || offset>=470?255:0;
            if(slot!=a && slot!=b && offset<445) i.track=0;
        }
        i.map_bridge=map && !i.track && !mission_pivoting(&m);
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT) fprintf(stderr,"route fault %s at %d\n",m.fault,d);
        assert(m.phase!=CAR_FAULT && m.phase!=CAR_PARTIAL);
        if (o.fire_addr){
            int want=slot==a ? c.left_addr:c.right_addr;
            assert((slot==a || slot==b) && o.fire_addr==want && o.brake);
            float angle=(slot==a?-1:1)*(i.yaw_deg-m.entry_deg);
            float goal=slot==a ? -c.pivot_left_deg:c.pivot_right_deg;
            assert(angle>=goal && angle<=goal+2);
            frames++;
        }
        if(!mission_pivoting(&m) && o.speed_mm_s>0) i.distance_mm+=1;
        i.pivot_left_mm+=o.pivot_pct*.04f;i.pivot_right_mm-=o.pivot_pct*.04f;
        i.yaw_dps=o.pivot_pct*2.3f;i.yaw_deg+=i.yaw_dps*.005f;
        i.wheels_still=!o.pivot_pct;
    }
    assert(m.phase==CAR_FINISHED && m.lap_count==1 && m.shot_count==2 && frames==2 && m.b_verified);
}
int main(void)
{
    for (int side=-1;side<=1;side+=2) {
        replay(side,45,1.25f,42);
        replay(side,45,3,10);
        replay(side,70,1.25f,42);
        replay(side,70,3,10);
        replay(side,58,2.6f,65);
        replay(side,97,2.1f,25);
        replay(side,5,2.5f,5);
        replay(side,180,1.7f,45);
    }
    guards();
    for(int a=0;a<3;a++)for(int b=0;b<3;b++)if(a!=b)
        for(int map=0;map<2;map++)course(a,b,map);
    puts("PASS pivot 12 complete runs, 6 patch orders, 2 address draws, 445 mm gap and second bar");
}
