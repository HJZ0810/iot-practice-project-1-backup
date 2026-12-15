#include "mission.h"
#include "race_nav.h"
#include "manual_drive.h"
#include "imu_health.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void race(int laps, int through, int paint, int dir) {
    car_config_t c; settings_defaults(&c);
    c.race_laps=laps; c.lap_length_mm=9900;
    mission_t m; mission_reset(&m); m.race_through=through;
    int end=laps*c.lap_length_mm, d;
    for(d=0;d<end+1000 && m.phase==CAR_FOLLOW;d+=5) {
        int lap=d%c.lap_length_mm;
        bool gap=(paint && d>=c.lap_length_mm && lap<445) || (lap>=2050 && lap<2060);
        mission_input_t i={.ms=d,.distance_mm=d,.track=gap ? 0:24,
            .imu_ok=true,.course_turn_deg=dir*360.f*d/c.lap_length_mm};
        mission_count_race_lap(&m,&c,i);
    }
    assert(m.phase==CAR_FINISHED && (int)m.lap_count==laps);
    for(int n=1;n<laps;n++) assert(m.lap_ms[n-1]==(unsigned)(n*9900));
    if (paint) {
        assert(m.finish_mm==end);
        int stop=end+c.tail_offset_mm-c.brake_coast_mm+(through?445+c.tail_clear_mm:0);
        assert(d>=stop && d<=stop+10);
    } else assert(d>=end && d<=end+5 && m.lap_ms[laps-1]==(unsigned)end);
}

int main(void) {
    for(int n=1;n<=8;n++) for(int through=0;through<2;through++)
        for(int paint=0;paint<2;paint++) for(int dir=-1;dir<=1;dir+=2) race(n,through,paint,dir);
    puts("PASS 64 race cases: CW/CCW, 1-8 laps, 445 mm parking/through and unpainted closure.");
    car_config_t c; settings_defaults(&c);
    mission_t m; mission_reset(&m);
    for(int d=0;d<11500;d+=5)
        mission_count_race_lap(&m,&c,(mission_input_t){.distance_mm=d,.ms=d,.imu_ok=true,.track=24});
    assert(m.phase==CAR_FAULT && !m.lap_count && !strcmp(m.fault,"gate_missing"));
    puts("PASS straight distance alone cannot impersonate a circuit.");
    mission_reset(&m);
    m.ignore_white=true;
    for(int d=0;d<21500 && m.phase==CAR_FOLLOW;d+=5) {
        int local=d%10200;
        mission_count_race_lap(&m,&c,(mission_input_t){.ms=d,.distance_mm=d,.imu_ok=true,
           .course_turn_deg=d*360.f/10200,.track=(d>=10200 && local<445)?0:24});
    }
    assert(m.phase==CAR_FINISHED && m.lap_count==2 && m.finish_mm==-1 && m.lap_ms[1]==19800);
    puts("PASS full-lap mode ignores a late 445 mm strip and stops at 19800 mm.");
    for(int dir=-1;dir<=1;dir+=2) {
        course_profile_t p={.verified=true,.count=99,.marked=true,.start_mm=9800};
        for(int n=0;n<99;n++) p.turn[n]=p.steer[n]=46;
        race_nav_t nav; race_nav_start(&nav,&p);
        nav.direction=dir;
        course_run_t r={.phase=COURSE_LOCKED};
        blank_nav_t b={0};
        assert(!blank_nav_step(&b,&nav,&r,&p,false,true,true,.005f,1,0,200,600));
        r.phase=COURSE_DEGRADED;
        c.mode=1; mission_reset(&m);
        for(int d=0;d<660;d++) {
            bool gap=d>=100 && d<545;
            if(gap) assert(blank_nav_step(&b,&nav,&r,&p,true,false,true,.005f,1,dir*.20f,200,600));
            mission_input_t i={.ms=5*d,.distance_mm=d,.track=gap?0:24,.wheel_delta_mm=dir*.20f*d,
                .map_bridge=gap,.gap_steer=b.steer};
            mission_output_t o=mission_update(&m,&c,i);
            assert(m.phase==CAR_FOLLOW && o.speed_mm_s>0 && !o.brake);
            if(gap) assert(o.steering*dir>.30f && o.steering*dir<.50f);
        }
        assert(m.last_patch==3 && m.patch_mm[2]==323);
        assert(!blank_nav_step(&b,&nav,&r,&p,true,false,false,.005f,1,0,200,600));
        assert(!blank_nav_step(&b,&nav,&r,&p,true,false,true,.005f,1,0,200,600));
    }
    puts("PASS forward/reverse curved 445 mm blank, map wrap, recovery and odometry veto.");
    for(int pause=0;pause<2;pause++) {
        mission_reset(&m);m.pause_at_patch=pause;
        int d=0;
        for(int t=0;t<7200 && d<690;t+=5) {
            mission_input_t i={.ms=t,.distance_mm=d,.wheels_still=pause,
                .track=d<100?24:d<125?255:d<570?0:d<595?255:24};
            mission_output_t o=mission_update(&m,&c,i);
            assert(m.phase!=CAR_FAULT);
            if(!o.brake)d++;
        }
        assert(m.b_verified && m.shot_count==1 && d==690);
    }
    puts("PASS two bars separated by 445 mm with and without a stop.");
    mission_reset(&m);
    for(int d=0;d<720;d++) mission_update(&m,&c,(mission_input_t){.ms=5*d,.distance_mm=d,.track=d<100?24:0});
    assert(m.phase==CAR_FAULT && !strcmp(m.fault,"line_lost"));
    puts("PASS sustained blank exceeds 600 mm and stops.");
    c.mode=1;
    for (int side=-1;side<=1;side+=2) {
        mission_reset(&m);
        m.phase=CAR_BRAKE; m.target_side=side; m.fixed_ir=true;
        mission_input_t in={.imu_ok=true,.encoders_ok=true,.wheels_still=true,.track=24};
        bool corrected=false;
        for (int n=0;n<2000 && m.phase!=CAR_FOLLOW;n++) {
            in.ms=n*5;
            mission_output_t o=mission_update(&m,&c,in);
            assert(m.phase!=CAR_FAULT && fabsf(o.steering)<=.941f);
            if (o.pivot_trim) corrected=true;
            in.pivot_left_mm+=(o.pivot_pct+o.pivot_trim)*.041f;
            in.pivot_right_mm+=(-o.pivot_pct+o.pivot_trim)*.036f;
            in.pivot_drift_mm=.5f*(in.pivot_left_mm+in.pivot_right_mm);
            in.yaw_dps=o.pivot_pct*3;in.yaw_deg+=in.yaw_dps*.005f;
            in.wheels_still=!o.pivot_pct;
        }
        assert(m.phase==CAR_FOLLOW && corrected && fabsf(in.yaw_deg)<=3 && m.shot_count==1);
    }
    puts("PASS fixed optical module, asymmetric wheel feedback, return to original heading.");
    for(int dir=-1;dir<=1;dir+=2) {
        uturn_t u={.origin_deg=760};
        manual_plan_t o={0}; int i;
        for(i=0;i<2500 && !o.stop;i+=5) {
            o=manual_plan(&u,dir*2,100,.18f,i,true,760+dir*fminf(180,.09f*i),i<2000?dir*90:0,i<2000?dir*.13f:0,i<2000?-dir*.13f:0);
            if(!o.stop) assert(o.spin && o.steering*dir>.47f && (o.brake || o.split==dir) && o.limit<=38);
        }
        assert(i>2080 && i<2250 && !strcmp(o.stop,"turn_done"));
        assert(manual_plan(&u,dir*2,100,.18f,2000,false,0,0,0,0).stop);
        u=(uturn_t){0};
        assert(!strcmp(manual_plan(&u,dir*2,100,.18f,1200,true,0,0,0,0).stop,"turn_stall"));
        assert(manual_plan(&u,dir,-100,.18f,0,false,0,0,0,0).limit==100);
    }
    puts("PASS held U-turn limits, automatic stop, dropout and stall, full reverse range.");
    for(int laps=1;laps<=8;laps++) for(int speed=12;speed<=100;speed++) {
        int v=100*laps+speed;
        assert(race_start_valid(v,START_V2|RACE_THROUGH|TRACK_MAP|TRACK_TAIL|3));
        assert((v-1)/100==laps && v-100*((v-1)/100)==speed);
    }
    assert(!race_start_valid(901,256) && !race_start_valid(111,256) && !race_start_valid(150,256|8));
    assert(imu_mount_ok(.06f,.09f,1.1f) && !imu_mount_ok(.30f,.12f,1.1f) && !imu_mount_ok(0,0,-1));
    puts("PASS 712 race command combinations, invalid fields and stationary mount checks.");
    return 0;
}
