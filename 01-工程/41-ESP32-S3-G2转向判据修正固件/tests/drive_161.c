#include "mission.h"
#include "runtime_api.h"
#include "manual_drive.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

static void shoulder_gate(int laps,int start,int interval,int through)
{
    car_config_t c;settings_defaults(&c);c.race_laps=laps;c.lap_length_mm=interval;
    mission_t m;mission_reset(&m);m.race_through=through;
    int final=start+interval*(laps-1);
    for(int x=0;x<final+1100 && m.phase==CAR_FOLLOW;x+=2) {
        int relative=x<start ? x-start : (x-start)%interval;
        int mask=relative>=0 && relative<445 ? 0 : relative<0 || relative<580 ? 48 : 24;
        // The final straight contributes distance, with little additional rotation.
        float yaw=360.f*(x/interval)+365.f*fminf(1.f,(float)(x%interval)/start);
        mission_input_t in={.ms=2*x,.track=mask,.distance_mm=x,.course_turn_deg=yaw,
            .imu_ok=x%840>30,.imu_recovering=x%840<=30};
        mission_count_race_lap(&m,&c,in);
        if (x>=start && x<start+445 && laps>1) assert(m.lap.phase==LAP_WHITE);
        if (m.phase==CAR_FINISHED) {
            int tail=x+c.brake_coast_mm-c.tail_offset_mm;
            assert(abs(tail-(final+(through?445+c.tail_clear_mm:0)))<=4);
        }
    }
    if (!m.parking) fprintf(stderr,"laps=%d start=%d interval=%d count=%u phase=%d fault=%s\n",laps,start,interval,m.lap_count,m.phase,m.fault?m.fault:"-");
    assert(m.phase==CAR_FINISHED && (int)m.lap_count==final/interval && m.parking);
}

static void random_white(int mode,int n,int pattern)
{
    int flags=START_V2 | ((int[]){0,RACE_THROUGH,RACE_FULL,RACE_ANY,RACE_ANY|RACE_THROUGH})[mode];
    assert(race_start_valid(n*100+100,flags|TRACK_TAIL|TRACK_MAP|3));
    assert(race_stop_mode(flags)==(unsigned)mode);
    car_config_t c;settings_defaults(&c);c.race_laps=n;
    mission_t m;mission_reset(&m);
    m.race_through=flags&RACE_THROUGH;
    m.ignore_white=mode==2; m.first_white=mode>=3;
    int stops=n*9900, marker=-1;
    for(int l=0;l<n;l++) {
        if(!(pattern&(1<<l)))continue;
        if(m.ignore_white || (!m.first_white && l+1<n))continue;
        marker=9900*l+(l%2?4800:8210);
        stops=marker+232+(m.race_through?480:0);
        break;
    }
    int x=0;
    for(;x<=n*9900+900 && m.phase==CAR_FOLLOW;x+=2) {
        int l=x/9900, pos=x%9900, dx=pos-(l%2?4800:8210);
        bool white=(pattern&(1<<l)) && dx>=0 && dx<445;
        mission_count_race_lap(&m,&c,(mission_input_t){.ms=x,.distance_mm=x,
            .track=(white || (pos>1250 && pos<1260)) ? 0:48,
            .course_turn_deg=360.f*x/9900,.imu_ok=true});
    }
    assert(m.phase==CAR_FINISHED && abs((x-2)-stops)<=2 && m.finish_mm==marker);
    assert(m.lap_count==(unsigned)(stops/9900));
}

int main(void)
{
    for(int i=0;i<5;i++) for(int n=1;n<=8;n++) {
        int masks[]={0,1,0x55,0xaa,0xff,1<<(n-1)};
        for(unsigned k=0;k<6;k++)random_white(i,n,masks[k]);
    }
    assert(!race_start_valid(900,START_V2|RACE_FULL|RACE_THROUGH));
    assert(!race_start_valid(900,START_V2|TRACK_TRACE));
    puts("PASS 240 mixed laps: random/absent strips, 5 start modes, 1-8 laps, 100% duty.");
    for(int i=0;i<2;i++) for(int n=2;n<=8;n++) {
        shoulder_gate(n,8210,9900,i);
        shoulder_gate(n,8238,9700,i);
        shoulder_gate(n,8238,8238,i);
    }
    puts("PASS 42 real-entry scenarios: 0x30 at 8210/8238 mm, 2-8 laps, both rear bumper references.");
    car_config_t c;settings_defaults(&c);
    mission_t m;mission_reset(&m);
    for (int x=0;x<=9900;x+=2) {
        mission_count_race_lap(&m,&c,(mission_input_t){.ms=x,.distance_mm=x,.track=12,
            .course_turn_deg=380.f*x/10650,.imu_ok=x%800>52,.imu_recovering=x%800<=52});
    }
    assert(m.phase==CAR_FOLLOW && m.lap_count==1);
    puts("PASS no-paint 9.90 m deadline with recovered gyro, lap two remains active.");
    mission_reset(&m);c.race_laps=1;
    for(int x=0;x<=9900;x+=2)
        mission_count_race_lap(&m,&c,(mission_input_t){.ms=x,.distance_mm=x,.track=24,
             .encoders_ok=true,.wheel_turn_deg=377.f*x/9900});
    assert(m.phase==CAR_FINISHED && m.lap_count==1);
    puts("PASS independent wheel turn corroboration during missing IMU data.");
    c.mode=1;
    for(int side=0;side<2;side++) {
        mission_reset(&m);m.patch.allow_from_mm=220;
        for(int x=0;x<640;x++) {
            bool white=x>=100 && x<545;
            mission_output_t o=mission_update(&m,&c,(mission_input_t){.distance_mm=x,.ms=5*x,
                .track=white?0:x<100?(side?12:48):24});
            assert(m.phase==CAR_FOLLOW && !o.brake && o.speed_mm_s>0 && !o.fire_addr);
        }
        assert(m.patch_mm[2]<0);
    }
    puts("PASS 445 mm blank after 0x0c or 0x30 within bar rearm range; no duplicate event.");
    mission_reset(&m);m.fixed_ir=true;
    turn_heading_t h={0};
    for(unsigned t=5;t<=4500;t+=5) {
        bool fresh=t%455>=50;
        turn_heading_step(&h,fresh,0,0,5000);
        mission_input_t in={.ms=t,.distance_mm=t*.25f,.track=24,.imu_ok=fresh,
             .imu_recovering=!fresh && h.seen && h.missing_us<=180000};
        if (t<50)continue;
        mission_output_t o=mission_update(&m,&c,in);
        assert(m.phase==CAR_FOLLOW && !o.brake && o.speed_mm_s>0);
    }
    m.phase=CAR_BRAKE;m.phase_ms=4500;
    for(int i=1;i<50;i++) {
        turn_heading_step(&h,false,10000,0,5000);
        mission_output_t o=mission_update(&m,&c,(mission_input_t){.ms=4500+i*5,
            .imu_recovering=h.missing_us<=180000,.track=24,.wheels_still=true});
        assert(o.fire_addr==0 && !o.turn_left_pct && !o.turn_right_pct);
        if (i<36) assert(m.phase==CAR_BRAKE && o.brake);
    }
    assert(m.phase==CAR_FAULT && !strcmp(m.fault,"imu_lost") && h.degrees==0);
    puts("PASS repeated 50 ms gyro gaps, stationary hold, stale yaw exclusion and persistent outage stop.");
    for(int side=-1;side<=1;side+=2) {
        uturn_t u={0};
        for(int t=0;t<1100;t+=5) {
            manual_plan_t o=manual_plan(&u,side*2,32,.18f,t,true,side*t*.1f,side*100,side*.45f,-side*.40f);
            float left,right;
            manual_spin_wheels(o,o.limit,&left,&right);
            if(t<145) assert(!left && !right);
            else assert(left*side>0 && right*side<0 && fabsf(left)<=32 && fabsf(right)<=32);
        }
        u=(uturn_t){0};
        manual_plan_t o=manual_plan(&u,side*2,30,.2f,900,true,30*side,0,15,15);
        assert(o.stop);
    }
    puts("PASS opposed rear motor commands in both directions, linkage lead and same-direction fault.");
    return 0;
}
