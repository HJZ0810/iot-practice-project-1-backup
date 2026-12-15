#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "manual_drive.h"
#include "line_follow.h"
#include "course.h"

static void spin(int side,int duty,float optimum,float bias)
{
    uturn_t u={0};
    float yaw=0,rate=0,dl=0,dr=0,ramp=0,peak=0,low=1;
    for (int t=0;t<=11600;t+=5) {
        manual_plan_t o=manual_plan(&u,side*2,duty,.18f,t,true,yaw,rate,dl,dr);
        if (o.stop) {
            if (strcmp(o.stop,"turn_done")) fprintf(stderr,
                "stop %s side %d duty %d optimum %.2f bias %.2f t=%d yaw=%.1f arc=%.1f drift=%.1f\n",
                o.stop,side,duty,optimum,bias,t,yaw,u.arc,.5f*(u.travel[0]-u.travel[1]));
            assert(!strcmp(o.stop,"turn_done") && fabsf(180-side*yaw)<=3 && fabsf(rate)<4);
            assert(peak-low>.03f && u.arc>1800 && t>3000);
            return;
        }
        float l,r;
        ramp=drive_ramp_duty(ramp,o.limit,45,.005f);
        manual_spin_wheels(o,ramp,&l,&r);
        assert(l*r<=0 && fmaxf(fabsf(l),fabsf(r))<=fminf(duty,38)+.01f);
        float lock=fabsf(o.steering);
        peak=fmaxf(peak,lock); low=fminf(low,lock);
        // Reproduce the measured high-slip regime, about 40 deg/s at
        // 620 mm/s combined travel. Vary wheel imbalance and best lock.
        dl=.005f*copysignf(fmaxf(0,fabsf(l)-8)*10.5f*(1+bias),l);
        dr=.005f*copysignf(fmaxf(0,fabsf(r)-8)*10.5f*(1-bias),r);
        float target=(dl-dr)*200*fmaxf(.048f,.078f-.086f*fabsf(lock-optimum));
        rate+=.005f/(o.brake?.042f:.075f)*(target-rate);
        yaw+=rate*.005f;
    }
    assert(0);
}

static void bend(int side)
{
    car_config_t c;settings_defaults(&c);
    course_run_t course={0};
    line_follower_t base={.duty=100}, active=base;
    int kicks=0;
    float peak=0;
    for (int i=0;i<180;i++) {
        uint8_t mask=i<80 || i>=150 ? 24 : side>0?192:3;
        line_observation_t obs=line_observe(&c,mask,0,false);
        course_guidance_t g=course_tail(&course,(course_guidance_t){.speed=100},
            true,true,.005f,obs,active.steering,900,false);
        line_feedback_t fb={.odometry_valid=true,.traveled_mm=4.5f,.gyro_valid=true,
            .yaw_dps=i<110?0:side*130};
        line_output_t a=line_follow_with_feedback(&base,&c,mask,&mask,1,.005f,100,true,fb);
        fb.race_tail=true;
        fb.tail_split=g.split;
        line_output_t b=line_follow_with_feedback(&active,&c,mask,&mask,1,.005f,100,true,fb);
        float top=fmaxf(b.left_duty,b.right_duty), inner=fminf(b.left_duty,b.right_duty);
        assert(top<=100 && inner>=.35f*top-.01f && top>=fmaxf(a.left_duty,a.right_duty)-.01f);
        if(!b.tail_active) assert(inner>=.7f*top-.01f);
        peak=fmaxf(peak,(top-inner)/top);
        if(b.tail_active) {
            assert(i>=80 && i<120 && side*b.steering>0);
            kicks++;
        }
        if (i>=150) assert(!b.tail_active && a.steering==b.steering);
    }
    assert(kicks>0 && peak>.5f);
}

int main(void)
{
    for(int side=-1;side<=1;side+=2) {
        for(int n=0;n<3;n++) for(int j=-1;j<=1;j++) {
            spin(side,100,.60f+.14f*n,.08f*j);
            spin(side,24,.60f+.14f*n,.08f*j);
        }
        bend(side);
    }
    for(int side=-1;side<=1;side+=2) {
        uturn_t correction={0};
        manual_plan_t cmd={0};
        int flipped=0;
        for(int t=0;t<2600;t+=5) {
            float a=t<1800?.1f*t:t<1900?180+.07f*(t-1800):t<2250?187:t<2390?187-.05f*(t-2250):180;
            float rate=t<1800?100:t<1900?70:t<2250?0:t<2390?-50:0;
            float step=rate*.003f*side;
            cmd=manual_plan(&correction,2*side,100,.18f,t,true,side*a,side*rate,step,-step);
            if(cmd.stop) break;
            if(cmd.split*side<0 && cmd.limit>0) {assert(t>=2100);flipped++;}
        }
        assert(flipped && cmd.stop && !strcmp(cmd.stop,"turn_done"));
    }
    puts("PASS 7 degree overshoot either side: stop and settle before opposite correction.");
    puts("PASS 36 high-slip simulated U-turns, 24/100% command, both directions, settled within 3 deg.");
    puts("PASS both race bends: sustained corner trigger, outer drive, dedicated race split and exit release.");
    uturn_t u={0};manual_plan_t o={0};
    for(int t=0;t<=1500 && !o.stop;t+=5)
        o=manual_plan(&u,2,100,.18f,t,true,0,0,1,-1);
    assert(o.stop && !strcmp(o.stop,"turn_stall"));
    assert(spin_gap_mm(50,70000,5000)==0);
    assert(spin_gap_mm(50,0,5000)*.36965f<.26f);
    puts("PASS spinning tyres without chassis progress stop; gyro gap estimate fades.");
    return 0;
}
