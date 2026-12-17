#include "mission.c"
#include "exit_shot.h"
#include <assert.h>
#include <stdio.h>

static car_config_t cfg;
static mission_t m;
static mission_input_t in;
static exit_shot_t obs;
static const marker_hints_t marks={9900,2500,7450,5000};
static unsigned sample(float yaw,float rate,float step){
    float delta=1.35263f*(yaw-in.yaw_deg);
    float wheel[]={step+delta,step-delta};
    in.yaw_deg=yaw; in.yaw_dps=rate; in.ms+=5; in.distance_mm+=step;
    return exit_shot_step(&obs,&in,&m,marks,&cfg,wheel,true);
}

static void swing(int sign,int pos,int id){
    obs=(exit_shot_t){0};m=(mission_t){.phase=CAR_FOLLOW};
    in=(mission_input_t){.imu_ok=true,.encoders_ok=true,.distance_mm=pos-530};
    assert(!sample(0,0,0));
    for(int j=1;j<=80;j++) assert(!sample(j*sign,200*sign,5));
    assert(obs.target==(unsigned)id && obs.axis==90*sign);
    if(!id)return;
    unsigned limit=id==1?60:140;
    assert(obs.set_mm==limit);
    float origin=obs.origin;
    int pulses=0;
    for(int j=1;j<=100;j++){
        float yaw=sign*(80+(j<=16?j:j<=32?16:j<=47?48-j:j<=62?j-46:16));
        float prev=obs.progress;
        unsigned r=sample(yaw,(yaw-in.yaw_deg)*200.f,3);
        assert(obs.origin==origin && obs.progress>=prev);
        if(j==10){
            assert(fmaxf(obs.travel[0],obs.travel[1])>43);
            assert(obs.progress>29 && obs.progress<=30.01f);
        }
        if(r){
            assert(r==(unsigned)id && prev<limit && obs.progress>=limit);
            assert(j*3U>=limit && j*3U<=limit+4);
            ++pulses;
        }
    }
    assert(pulses==1);
}
int main(void){
    settings_defaults(&cfg);
    assert(cfg.pan_left_deg==30 && cfg.pan_right_deg==30);
    cfg.exit_shot_cm=6;cfg.exit_second_cm=14; // exercise long countersteer
    double fixed=0,corr=0;int n=0,maxms=0;
    for(int sign=-1;sign<=1;sign+=2){
        swing(sign,2500,1);
        swing(sign,5000,0);
        swing(sign,7450,2); // Slot 2 with no previous successful shot
        in=(mission_input_t){.cruise_duty=100,.exit_speed_mm_s=1050,.imu_ok=true,.axis_valid=true,.aim_axis=90,.exit_shot=true,.map_fast_target=true};
        int base=pan_goal_us(&cfg,sign);
        for(int i=-50;i<=50;i++){
            in.yaw_deg=90+i; in.yaw_dps=0;
            int goal=stabilized_pan(&cfg,sign,in);
            assert(goal>=500 && goal<=2500 && abs(goal-base)<=76 && (goal-base)*i>=0);
        }
        in.yaw_deg=NAN;assert(stabilized_pan(&cfg,sign,in)==base);
        in.yaw_deg=98;in.imu_ok=false;assert(stabilized_pan(&cfg,sign,in)==base);in.imu_ok=true;
        for(int phase=0;phase<360;phase+=5){
            m=(mission_t){.phase=CAR_AIM,.phase_ms=100,.target_side=sign};
            float pulse=cfg.pan_center_us;
            int j;
            for(j=0;j<=30;j++){
                float a=phase*.017453293f+j*.005f*18.849556f;
                in.ms=100+5*j;in.yaw_deg=90+6*sinf(a);in.yaw_dps=6*18.849556f*cosf(a);
                in.pan_command_us=lroundf(pulse);
                mission_output_t out={0};
                aim_step(&m,&cfg,in,&out);
                assert(!out.brake && abs(out.pan_us-base)<=76);
                pan_slew(&pulse,out.pan_us,EXIT_PAN_RATE,5000);
                if(m.phase==CAR_IR_HOLD){
                    float future=6*sinf(a+.020f*18.849556f);
                    float residual=future-(out.pan_us-base)*45.f/333.f;
                    fixed+=future*future;corr+=residual*residual;n++;
                    break;
                }
            }
            assert(m.phase==CAR_IR_HOLD && j*5<=110);
            if(j*5>maxms)maxms=j*5;
        }
    }
    printf("PASS arc removal, both directions, countersteer after 80 ms quiet, no rearm, white skipped, missing first, single trigger\n");
    printf("PASS %d AIM simulations, 3 Hz +/-6 deg, longest to IR hold %d ms, no brakes, clamps and IMU fallback\n",n,maxms);
    printf("Ideal command RMS error (20ms prediction, no shaft model) %.3f -> %.3f degrees\n",sqrt(fixed/n),sqrt(corr/n));
    assert(corr<fixed*.1);
}
