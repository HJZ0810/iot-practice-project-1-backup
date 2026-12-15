#include "mission.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>

static car_config_t c;

static mission_input_t start(mission_t *m,int side,int pct,bool back)
{
    mission_reset(m);
    m->fixed_ir=true; m->target_side=side; m->phase=CAR_BRAKE;
    mission_input_t in={.ms=150,.imu_ok=true,.encoders_ok=true,.wheels_still=true,
        .track=24,.cruise_duty=pct,.yaw_deg=375};
    mission_update(m,&c,in);
    assert(m->phase==CAR_AIM);
    if(back) {
        m->phase=CAR_RECENTER; in.yaw_deg+=side*45;
    }
    return in;
}

// Independently vary demand while feeding the same slow, balanced traces.
static void live(int side,bool back) {
    mission_t m;
    int sign=back?-side:side;
    mission_input_t i=start(&m,side,20,back);
    for(int t=5;t<=1100;t+=5) {
        i.ms=150+t;
        if(t==605) i.cruise_duty=34;
        if(t==1005) i.cruise_duty=12;
        mission_output_t o=mission_update(&m,&c,i);
        float l=o.pivot_pct+o.pivot_trim, r=-o.pivot_pct+o.pivot_trim;
        if(t==600 || t==1000 || t==1005)
            printf("SLIDER side=%+d %s t=%d requested=%d left=%+.2f right=%+.2f\n",
                side,back?"return":"turn",t,i.cruise_duty,l,r);
        assert(m.phase!=CAR_FAULT && !o.speed_mm_s && l*r<=0);
        if(t<=145) assert(o.brake && !l && !r);
        if(t==600 || t==1000 || t>=1005)
            assert(fabsf(sign*l-i.cruise_duty)<.01f && fabsf(l+r)<.01f);
        if(o.pivot_pct) {
            i.pivot_left_mm+=sign*.3f;i.pivot_right_mm-=sign*.3f;
            i.yaw_deg+=sign*.04f; i.yaw_dps=sign*8; i.wheels_still=false;
        }
    }
}

static void full_range(int side,bool back) {
    mission_t m;
    mission_input_t i=start(&m,side,100,back);
    int sign=back?-side:side;
    // Exercise the command range without claiming actual motor performance.
    for(int t=5;t<=1800;t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.speed_mm_s && m.phase!=CAR_FAULT);
        if(o.pivot_pct) {
            i.pivot_left_mm+=sign*.25f; i.pivot_right_mm-=sign*.25f;
            i.yaw_deg+=sign*.04f; i.yaw_dps=sign*8; i.wheels_still=false;
        }
    }
    for(int pct=100;pct>=12;pct--) {
        i.ms+=5;
        i.cruise_duty=pct;
        mission_output_t o=mission_update(&m,&c,i);
        assert(o.pivot_pct==sign*pct && !o.pivot_trim && !o.brake);
    }
    i.ms+=5;i.imu_ok=false;i.imu_recovering=true;
    assert(mission_update(&m,&c,i).brake);
    i.ms+=5;i.imu_ok=true;i.imu_recovering=false;
    assert(mission_update(&m,&c,i).brake);
    i.ms+=5;i.wheels_still=true;i.yaw_dps=0;
    assert(mission_update(&m,&c,i).brake && !m.pivot_power);
    printf("PASS side=%+d %s: all 89 duty commands 12-100, stop and re-ramp on IMU gap\n",side,back?"return":"turn");
}

static void safeguards(int side,bool back) {
    for(int fault=0;fault<10;fault++) {
        mission_t m;
        int sign=back?-side:side;
        mission_input_t i=start(&m,side,50,back);
        for(int t=5;t<=600;t+=5) {
            i.ms+=5;
            mission_output_t o=mission_update(&m,&c,i);
            assert(m.phase!=CAR_FAULT);
            if(o.pivot_pct && fault!=4) {
                i.pivot_left_mm+=sign*.25f; i.pivot_right_mm-=sign*.25f;
                i.yaw_deg+=sign*.05f;
            }
        }
        switch(fault) {
            case 0: i.pivot_left_mm+=3; i.pivot_right_mm+=3; break;
            case 1: i.pivot_left_mm-=3; i.pivot_right_mm-=3; break;
            case 2: i.pivot_left_mm+=16; break;
            case 3: i.pivot_right_mm-=16; break;
            case 4: i.pivot_left_mm=11*sign; break;
            case 5: i.pivot_left_mm+=60*sign; i.pivot_right_mm-=60*sign;
                    i.yaw_deg=m.pivot_yaw_sample+sign; break;
            case 6: i.encoders_ok=false; break;
            case 7: i.imu_ok=false; break;
            case 8: m.pivot_leg_base=-5; i.pivot_left_mm+=8*sign;
                    if(sign<0) m.pivot_leg_base=5;
                    break;
            case 9: i.pivot_left_mm=NAN; break;
        }
        i.ms+=5;
        i.pivot_drift_mm=.5f*(i.pivot_left_mm+i.pivot_right_mm);
        mission_output_t o=mission_update(&m,&c,i);
        assert(o.brake && !o.pivot_pct && !o.pivot_trim && !o.speed_mm_s && m.phase==CAR_FAULT);
        if(fault==8) assert(!strcmp(m.fault,"pivot_drift"));
    }
    printf("PASS side=%+d %s: 10 translation, slip, jam and sensor cutoffs\n",side,back?"return":"turn");
}

static void imbalance(int side,int pct,float bias) {
    mission_t m;
    mission_input_t i=start(&m,side,pct,false);
    float speed[2]={0},peak=0,peak_power=0;
    unsigned stopped=0;
    for(int t=5;t<22000 && m.phase!=CAR_FOLLOW;t+=5) {
        i.ms+=5;
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT) fprintf(stderr,"fault %s t=%d yaw=%f drift=%f\n",m.fault,t,i.yaw_deg,i.pivot_drift_mm);
        assert(m.phase!=CAR_FAULT && o.speed_mm_s==0);
        float l=o.pivot_pct+o.pivot_trim,r=-o.pivot_pct+o.pivot_trim;
        assert(l*r<=0 && fabsf(l)<=pct+.01f && fabsf(r)<=pct+.01f);
        assert(!o.brake || (!l && !r));
        peak_power=fmaxf(peak_power,fmaxf(fabsf(l),fabsf(r)));
        float k=o.brake?.23f:.09f;
        speed[0]+=k*(copysignf(fmaxf(0,fabsf(l)-10)*10*(1+bias),l)-speed[0]);
        speed[1]+=k*(copysignf(fmaxf(0,fabsf(r)-10)*10*(1-bias),r)-speed[1]);
        i.pivot_left_mm+=speed[0]*.005f; i.pivot_right_mm+=speed[1]*.005f;
        i.pivot_drift_mm=.5f*(i.pivot_left_mm+i.pivot_right_mm);
        i.yaw_dps+=.10f*((speed[0]-speed[1])*.074f-i.yaw_dps);
        i.yaw_deg+=i.yaw_dps*.005f;
        peak=fmaxf(peak,fabsf(i.pivot_drift_mm));
        stopped=fabsf(speed[0])+fabsf(speed[1])<1 ? stopped+5 : 0;
        i.wheels_still=stopped>=120;
    }
    assert(m.phase==CAR_FOLLOW && m.rejoining && fabsf(i.yaw_deg-375)<1.6f && peak<8);
    printf("PASS model side=%+d slider=%d bias=%+.2f peak duty=%.1f peak mean wheel travel=%.2f mm\n",
           side,pct,bias,peak_power,peak);
}

int main(void) {
    setbuf(stdout,NULL);
    settings_defaults(&c); c.mode=1;
    for(int side=-1;side<=1;side+=2) {
        for(int back=0;back<=1;back++) {
            live(side,back);
            full_range(side,back);
            safeguards(side,back);
        }
        for(int j=-1;j<=1;j++) {
            imbalance(side,20,.10f*j);
            imbalance(side,50,.10f*j);
            imbalance(side,100,.10f*j);
        }
    }
    return 0;
}
