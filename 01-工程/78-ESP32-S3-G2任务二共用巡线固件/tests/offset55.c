#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "mission.h"
#include "race_nav.h"
#include "marker_hints.h"
static course_profile_t p;
static car_config_t c;
static float one(int memory,float speed,float lag,float error,float k,float bias,int drop) {
    mission_t m;mission_reset(&m);
    race_nav_t nav;race_nav_start(&nav,&p);white_nav_prepare(&nav,&p);
    nav.sprint=true;
    course_run_t r={.mode=TRACK_MAP,.phase=COURSE_LOCKED};
    blank_nav_t b={0};
    float ds=speed*.005f,yaw=0,rate=0,err=0,servo=0,delta=0;
    int white=0;
    err=bias;
    yaw=error;
    (void)memory;
    for(int i=-35;i*ds<445;i++){
        float x=i*ds;
        // A constant incoming yaw error is invisible to last-heading hold.
        bool gap=i>=0;
        bool fresh=!drop || i<13 || i>24;
        (void)r;(void)b;
        delta+=rate*.005f*2.705f;
        float angle=0;
        bool valid=opposite_error((marker_hints_t){9900,2500,7450,5000},yaw+180,rate,&angle);
        mission_input_t in={.track=gap?0:24,.ms=1000+5*i,.distance_mm=4900+x,.yaw_deg=yaw+180,
            .yaw_dps=rate,.imu_ok=fresh,.encoders_ok=true,.wheel_delta_mm=delta,
            .opposite=memory && fresh && valid,.opposite_deg=angle,
            .pan_command_us=c.pan_center_us,.cruise_duty=100,.map_fast_target=true
#ifndef OLD
            ,.straight_entry=memory && i<30,.race_lane=true
#endif
        };
        mission_output_t out=mission_update(&m,&c,in);
        assert(!out.brake && !out.fire_addr && m.phase==CAR_FOLLOW);
        if(!gap)continue;
        assert(m.white.active && m.white.straight);
#ifndef OLD
        assert(m.white.remembered==memory);
#endif
        if(!(white++%4))servo=out.steering;
        float demand=speed*k*(.365f*servo+.205f*.22f*out.steering)/2.705f;
        rate+=(demand-rate)*.005f/(lag+.005f);
        yaw+=rate*.005f;err+=ds*sinf(yaw*.017453293f);
    }
    (void)memory;
    return fabsf(err+100*sinf(yaw*.017453293f));
}
int main(int argc,char**argv){
    assert(argc==2 && course_profile_parse(argv[1],&p)&&p.start_mm==250);
    settings_defaults(&c);c.mode=1;
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int sign=-1;sign<=1;sign+=2)
    for(int a=1;a<=4;a++)for(int b=-1;b<=1;b++)for(int d=0;d<=1;d++)
    for(int gain=-1;gain<=1;gain++){
        float v=590+i*275,lag=.05f+.025f*j,angle=sign*a*2.f;
        printf("%.2f %.2f\n",one(0,v,lag,angle,1+.12f*gain,b*6,d),one(1,v,lag,angle,1+.12f*gain,b*6,d));
    }
}

