from pathlib import Path
import sys,subprocess
d=Path(sys.argv[1]);app=Path("main/app_main.c").read_text(encoding="utf-8-sig")
s=app[app.index('            if (mission.prepan_deferred && mission.phase'):app.index('            // Read replies before scheduling')]
t=app[app.index('                bool narrow=status.track && !mission_track_wide'):app.index('                status.track_differential=true;',app.index('                bool narrow=status.track && !mission_track_wide'))]
(d/'test54.c').write_text(r'''
#include "mission.h"
#include "race_preview.c"
#include "ai_track.h"
#include "race_nav.h"
#include "prepan_control.h"
#include "white_exit.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static int64_t esp_timer_get_time(void){return 0;}
#include "race_lane.h"
static course_profile_t profile;
static float mission_wheel_duty(const car_config_t *c, float speed, float actual, float dt,
                                float *integral)
{
    if (speed <= 0) {
        *integral = 0;
        return 0;
    }
    float error = (speed - actual) * 0.001f;
    float feed = c->breakaway_pct + c->wheel_ff * speed * 0.001f + c->wheel_kp * error;
    *integral = fminf(c->max_duty_pct, fmaxf(-c->breakaway_pct,
        *integral + c->wheel_ki * error * dt));
    float demand = feed + *integral;
    return fminf(c->max_duty_pct, fmaxf(0, demand));
}


static void drive(int speed,int type,int sign,int mapped) {
    mission_t mission;mission_reset(&mission);mission.prepan=mission.prepan_deferred=mapped==1;preview_reset();
    car_config_t config;settings_defaults(&config);config.mode=1;config.pan_left_deg=40;config.pan_right_deg=36;
    car_config_t competition_config=config;
    course_run_t course={.phase=mapped==3?COURSE_DEGRADED:COURSE_LOCKED,.mode=mapped?TRACK_MAP:0};
    race_nav_t navigator={.direction=1};
    line_follower_t follower={0};blank_nav_t blank={0};ai_observer_t ai={0};
    struct {int cruise_duty;}command={speed};
    float pos=config.pan_center_us,integral[2]={0},dt_s=.005f,dt=5000,track_step_mm=.05f*speed,track_wheel_delta_mm=0;
    int start=type==1?2750:type==2?7478:5028;
    unsigned lanes=0, masked=0;
    float minDuty=-1,at=-1;
    for(int i=0;i<2500;i++){
        float mission_distance=i*track_step_mm;
        float d=mission_distance-3200;
        if(d>850)break;
        bool bend=d>=-1350 && d< -300;
        int mask=24; if(type==4 && d>=-1100 && d< -1080)mask=0;
        if(type==1 && d>=0 && d<25)mask=255;
        if(type==2 && d>=0 && d<495)mask=d<25 || d>=470 ? 255:0;
        if(type==3 && d>=0 && d<445)mask=0;
        if(type==3 && d>=445 && d<510)mask=sign>0?128:1;
        if(type==3 && d>=510 && d<540)mask=0;
        if(type==3 && d>=540 && d<565)mask=sign>0?64:2;
        bool map_odometry=true,pivot=false,fresh=true,encoder_step_valid=true,track_odometry=true;
        float yaw=(type==3 || type==2) && d>=30 && d<150?sign*(d-30)*.02f:0;
        struct {float dps;unsigned us;}imu={bend?35:yaw?sign*15:0,0};
        unsigned now=i*5000,valid_encoders=3;simulated_us=now+500;
        navigator.position=start+d;
        char preview=type==1?'A':type==2?'B':'C';unsigned ahead_mm=d>0?2300:(unsigned)-d;
        course_guidance_t guidance={.curvature=bend?.15f:0};
        mission_input_t mission_input={.track=mask,.ms=i*5,.distance_mm=mission_distance,.imu_ok=true,
            .yaw_deg=yaw,.yaw_dps=imu.dps,.wheel_delta_mm=2.705f*yaw,.encoders_ok=true,
            .map_bridge=mapped && type==3 && !mask && d<445,.straight_bridge=true,
            .pan_command_us=lroundf(pos),.cruise_duty=speed};
        '''+s+r'''
        (void)before_b;(void)before_c;
        mission_output_t output=mission_update(&mission,&config,mission_input);
        assert(mission.phase!=CAR_FAULT && !output.brake);
        if(d< -1350 || type==3)assert(output.pan_us==config.pan_center_us);
        if(mapped==1 && d>=-800 && d<0 && type<3)assert(output.pan_us==pan_goal_us(&config,type==1?-1:1));
        pan_slew(&pos,output.pan_us,5000,5000);
        if(output.fire_addr){at=d;assert(type<3 && output.fire_addr==type);}
        float steer=output.steering,left=25,right=25,shift=.18f*steer;
        bool brake=output.brake;
        float mission_speed=200,wheel_speed[2]={500,500};line_observation_t line={0};
        struct {uint16_t track_ai_peak_us,track_ai_us;int ticks[2];int isolated_edges,track,track_ai,track_ai_inferred,track_ai_used,nav_weight,map_control,bridging,measured_mm_s;}status={
            .track=mask,.bridging=!mask && (mission.crossing_gap || mission.patch.bars || mission.patch.on_bar || mission_input.map_bridge),.measured_mm_s=10*speed};
        unsigned skipped=0;size_t raw_count=5,captured_count=5;
        uint8_t raw_samples[5],unfiltered[5];uint32_t sample_time_us[5];
        for(int n=0;n<5;n++){raw_samples[n]=unfiltered[n]=mask;sample_time_us[n]=5000*i+1000*n;}
        const char *stop=NULL;
        '''+t+r'''
        assert(!stop);
        (void)line;if(speed>=80 && type==3 && mapped==1 && d>=10 && d<410)assert(mission.white.remembered);
        if(!status.track_ai){ai=(ai_observer_t){0};preview_gap();}
        if(mapped && d>=-150 && d<50 && type<3)assert(marker_zone);
        if (marker_zone || !mask || mask==255) {assert(!status.track_ai && !status.track_ai_used && !window.n);masked++;}
        if(status.track_ai)lanes++;
        if((type==4 && d>=-1110 && d< -950) || (d>=-190 && d<=600)){
            if(brake)fprintf(stderr,"brake at %f type %d speed %d\n",d,type,speed);
            assert(!brake);
            minDuty=fminf(minDuty<0?101:minDuty,fmaxf(left,right));
        }
        if((type==3 || type==2) && d>=80 && d<105)assert(sign*steer<0);
    }
    assert(lanes>10);if(mapped)assert(masked>0);
    if(type>=3){assert(!mission.shot_count);if(type==4)assert(minDuty>=speed-1);}
    else {
        assert(mission.shot_count==1 && mission.frame_count==1 && pos==config.pan_center_us);
        if(mapped==1){float expected=type==1?10:25;assert(at>=expected && at<expected+2*track_step_mm);}
        else assert(at>=25 && at<=450);
        if(minDuty<speed-1)fprintf(stderr,"duty=%f speed=%d type=%d map=%d\n",minDuty,speed,type,mapped);
        assert(minDuty>=speed-1);
    }
    printf("PASS speed=%d type=%d sign=%d map=%d fire_mm=%.1f min_outer=%.1f\n",speed,type,sign,mapped,at,minDuty);
}
int main(void){setbuf(stdout,NULL);
    profile.count=99;profile.patch_count=3;profile.patches[2].kind='C';profile.patches[2].mm=5250;profile.patches[0].kind='A';profile.patches[0].mm=2750;profile.patches[1].kind='B';profile.patches[1].mm=7700;
    for(int speed=50;speed<=100;speed+=10){
        if(speed>50 && speed<80)continue;
        drive(speed,4,1,1);drive(speed,1,1,1);drive(speed,2,1,1);
        for(int j=1;j<=2;j++){drive(speed,j,1,0);drive(speed,j,1,2);drive(speed,j,-1,3);}
        for(int sign=-1;sign<=1;sign+=2)for(int map=0;map<=1;map++)drive(speed,3,sign,map);
    }
    for(int side=-1;side<=1;side+=2)for(unsigned ack=0;ack<=3;ack++){
      car_config_t c;settings_defaults(&c);c.mode=1;c.pan_left_deg=c.pan_right_deg=40;
      mission_t m;mission_reset(&m);m.phase=CAR_AIM;m.target_side=side;m.ir_repeat=m.pause_at_patch=m.prepan_deferred=m.prepan=true;
      float pan=c.pan_center_us;
      for(unsigned i=5;i<4500;i+=5){
        mission_input_t in={.ms=i,.pan_command_us=lroundf(pan),.track=24,.wheels_still=i>=180};
        if(ack && m.frame_count==ack && i-m.last_shot_ms>=90)m.ir_acked=true;
        mission_output_t o=mission_update(&m,&c,in);
        if(o.fire_addr){
           int deg=34+3*m.frame_count;
           assert(o.brake && in.wheels_still && in.pan_command_us==c.pan_center_us+lroundf((side<0?333:-333)*deg/45.f));
        }
        assert(m.phase!=CAR_FAULT);
        if(m.phase==CAR_FOLLOW){assert(!o.brake && (ack || i-m.last_shot_ms>=180));break;}
        assert(o.brake);pan_slew(&pan,o.pan_us,c.pan_slew_us_s,5000);
      }
      assert(m.phase==CAR_FOLLOW && m.shot_count==1 && m.frame_count==(ack?ack:3));
    }
    puts("PASS 37/40/43 both sides, ACK 1/2/3 or no reply");
}
''')
subprocess.run(['gcc','-Wall','-Wextra','-Werror','-O2','-std=c11','-DCAR_HOST','-Imain',d/'test54.c',*['main/'+n+'.c' for n in ('mission','settings','line_follow','ai_track','gray_model')],'-lm','-o',d/'control54.exe'],check=True)
subprocess.run([d/'control54.exe'],check=True)
