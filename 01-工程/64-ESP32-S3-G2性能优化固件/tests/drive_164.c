#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "race_drift.h"
#include "mission.h"
#include "g2_inputs.h"

static course_profile_t p;
static race_nav_t nav;
static course_run_t course;
static race_drift_t s;

static drift_input_t prepare(int side,int direction)
{
    p=(course_profile_t){.count=99,.verified=true};
    nav=(race_nav_t){.direction=direction,.confidence=74,.position=direction>0?9890:10};
    course=(course_run_t){.phase=COURSE_LOCKED,.mode=direction?TRACK_MAP:0};
    for (int k=0;k<99;k++) p.turn[k]=42*side*direction;
    s=(race_drift_t){0};
    return (drift_input_t){.dt=.005f,.ds=5,.dyaw=.35f*side,.speed=1000,.duty=100,.length=9900,
        .rate=10*side,.line={.mask=side>0?48:12,.width=2,.center=side},.entry=true,.enabled=true,
        .sensors=true,.ceiling=100,.peak=75,.limit=1,.slew=5.6f};
}
static drift_output_t tick(drift_input_t i) { return race_drift_step(&s,&p,&nav,&course,i); }

static void corner(int side,int dir)
{
    drift_input_t i=prepare(side,dir);
    if (!dir) {
        for (int k=1;k<=1980;k++) {
            i.progress=k*5;
            i.dyaw=k<=200 ? .35f*side:0;
            drift_output_t o=tick(i);
            assert(o.source==1 && !o.phase && !o.brake_mask);
        }
        i.laps=1;
        i.progress=0;
    }
    int brakes=0;
    for (int t=0;t<20;t++) {
        i.progress+=5;
        i.heading+=side*.27f;
        drift_output_t o=tick(i);
        assert(!o.abort && o.left>=0 && o.right>=0 && o.source==(dir?3u:2u));
        if (!t) { assert(!o.phase);continue; }
        assert((side>0 ? o.left:o.right)==100 && side*o.steer>0);
        if (o.brake_mask) {
            brakes++;
            assert(o.brake_mask==(side>0?2u:1u) && (side>0?o.right:o.left)==0);
        } else assert(o.phase==D_DRIVE);
    }
    assert(brakes==11);
    i.line=(line_observation_t){0};
    for (int t=0;t<18;t++) {
        i.heading+=side*.45f;
        drift_output_t o=tick(i);
        assert(!o.abort && o.phase==D_CATCH && o.off && !o.brake_mask);
        assert(fmaxf(o.left,o.right)<=48);
    }
    i.line=(line_observation_t){.mask=24,.width=2};
    for (int t=0;t<10;t++) {
        i.heading+=side*.32f;
        drift_output_t o=tick(i);
        assert(!o.abort && (t<6?o.phase==D_CATCH:1));
    }
    assert(!s.phase && s.brake_count==1 && s.exits==1 && s.rejoins==1);
    i.line.center=side;
    for (int t=0;t<160;t++) assert(!tick(i).phase);
    printf("PASS drift side=%d map_dir=%d lap=%u brake=%d ms outer=100, 90 mm off, stable handover, no repeat.\n",
        side,dir,i.laps+1,brakes*5);
}
static void veto(void)
{
    for (int k=0;k<16;k++) {
        drift_input_t i=prepare(1,1);
        switch(k) {
        case 0: nav.confidence=47;break;
        case 1: nav.conflict=3;break;
        case 2: course.phase=COURSE_LOCATING;break;
        case 3: i.peak=0;break;
        case 4: i.speed=500;break;
        case 5: i.sensors=false;break;
        case 6: i.yield=true;break;
        case 7: i.line.center=-1;break;
        case 8: i.line.mask=0;break;
        case 9: i.ceiling=36;break;
        case 10: course.mode=0;i.laps=1;break;
        case 11: i.enabled=false;break;
        case 12: for(int j=0;j<99;j++) p.turn[j]=0;break;
        case 13: i.entry=false;break;
        case 14: i.rate=NAN;break;
        case 15: p.verified=false;break;
        }
        for(int j=0;j<8;j++) assert(!tick(i).phase);
    }
    drift_input_t i=prepare(1,1);
    i.peak=65;
    tick(i);
    drift_output_t o=tick(i);
    assert(!o.brake_mask && o.phase==D_DRIVE && o.right>=35);
    puts("PASS drift 16 entry vetoes and reduced split mode");
}
static void limits(void)
{
    for(int k=0;k<5;k++) {
        drift_input_t i=prepare(1,1);
        tick(i);
        assert(tick(i).phase==D_BRAKE);
        i.line.mask=0;
        if (k==0) i.ds=0;
        if (k==1) i.sensors=false;
        if (k==2) i.yield=true;
        if (k==3) i.heading=40;
        int t=0;
        for (;t<70;t++) {
            if (k==4) i.line.mask=t%5==3 ? 24:0;
            drift_output_t o=tick(i);
            assert(!o.brake_mask);
            if (!o.phase) { assert(o.abort==(k!=2));break; }
        }
        assert(k==0?t>=63 && t<=65:k==4?t==46:t==0);
    }
    puts("PASS drift brake released on gap, sensor failure, timeout, yaw error and flickering line");
}
static void gates(void)
{
    car_config_t cfg;settings_defaults(&cfg);
    for (int e=0;e<2;e++) {
        mission_t m;mission_reset(&m);m.first_white=true;
        for(int t=0;t<60;t++) {
            mission_input_t x={.distance_mm=5*t,.ms=5*t,.track=t<16?48:0,.imu_ok=true,.drift_edge_loss=e};
            mission_count_race_lap(&m,&cfg,x);
        }
        assert(m.parking==!e);
        cfg.swap_motors=e;
        assert(g2_brake_mask(&cfg,1,false)==(e?2u:1u));
        assert(g2_brake_mask(&cfg,2,false)==(e?1u:2u));
        assert(g2_brake_mask(&cfg,2,true)==3);
    }
    for (int stable=0;stable<2;stable++) {
        mission_t m;mission_reset(&m);
        int end=stable ? 45:5;
        for(int t=0;t<=end+3;t++){
            mission_input_t x={.distance_mm=5*t,.ms=5*t,.imu_ok=true,.yaw_dps=44,
                               .track=t<=1?1:t<end?24:0};
            mission_count_race_lap(&m,&cfg,x);
        }
        assert((m.lap.phase==LAP_WHITE)==stable);
    }
    puts("PASS drift 44 dps sweep across center vetoes false white, settled center restores white gate");
    puts("PASS drift edge rejection, centered white parking, mirrored brakes and stop override");
}
int main(void)
{
    for (int side=-1;side<=1;side+=2) for(int dir=-1;dir<=1;dir++) corner(side,dir);
    veto();limits();gates();
    return 0;
}
