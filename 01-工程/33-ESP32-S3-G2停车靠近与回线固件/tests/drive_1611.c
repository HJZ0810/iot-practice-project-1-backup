#include "arc_model.h"

// Initial encoder and gyro measurements from the 1.6.10 brake log.
// The motion after this observed stop is a simulation.
static void replay(int side,int log_index,int extra,int offset)
{
    car_config_t c;settings_defaults(&c);c.mode=1;
    if (side<0) c.target_advance_mm=extra; else c.right_target_advance_mm=extra;
    c.arc_home_offset_mm=offset;
    assert(!settings_validate(&c));
    mission_t m;
    mission_input_t i=arc_start(&m,&c,side,30);
    const int points[2][2][4]={{{215,305,302,5},{359,317,311,0}},
                              {{180,287,324,11},{329,313,342,0}}};
    unsigned t=i.ms;
    for(int n=0;n<2;n++) {
        const int *p=points[log_index][n];
        i.ms=t+p[0];i.pivot_left_mm=p[1]/7.575f;i.pivot_right_mm=p[2]/7.575f;
        i.pivot_drift_mm=.5f*(i.pivot_left_mm+i.pivot_right_mm);i.yaw_dps=p[3];
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_BRAKE && o.brake && !o.steering);
    }
    float roll=i.pivot_drift_mm;
    i.wheels_still=true;
    for(int n=0;n<118;n++) {
        i.ms+=5;
        i.yaw_dps=n==59 ? 7:0;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_BRAKE && o.brake && !o.steering && !o.fire_addr);
    }
    arc_model_t v={.lag=.09f,.braking=.025f,.rest=150,.x=roll};
    int frames=0,lead_start=0,disturbed=0,seen_home=0;
    for(int n=0;n<9000 && mission_pivoting(&m);n++) {
        i.ms+=5;
        if(m.phase==CAR_AIM && !lead_start)lead_start=i.ms;
        if(lead_start && i.ms-lead_start==320) {
            i.wheels_still=false;disturbed=i.ms;
        }
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"FAIL %s leg=%d X=%.2f Y=%.2f\n",m.fault,m.arc.leg,m.pose_x,m.pose_y);
        assert(m.phase!=CAR_FAULT);
        if(disturbed && i.ms-disturbed<=400)assert(o.brake);
        if(o.fire_addr) {
            assert(i.wheels_still && o.brake && m.arc.leg==ARC_TARGET && !frames);
            assert(fabsf(m.arc.target_mm-extra)<2);
            frames++;
        }
        if(m.arc.leg==ARC_ORIGIN && o.turn_left_pct<0)seen_home++;
        arc_tick(&v,&i,o);
    }
    assert(disturbed && frames==1 && seen_home && m.rejoining);
    assert(fabsf(m.arc.first_mm-70)<2 && fabsf(v.x-offset)<3 && fabsf(v.y)<3);
    printf("PASS coast %.2f mm side=%+d lead=%.1f approach=%d offset=%d home=(%.2f,%.2f) mm yaw=%+.2f\n",
      roll,side,m.arc.first_mm,extra,offset,v.x,v.y,i.yaw_deg-725);
}

int main(void) {
    setbuf(stdout,NULL);
    for(int side=-1;side<=1;side+=2) {
        for(int n=0;n<2;n++) replay(side,n,50,0);
        replay(side,0,0,-8);
        replay(side,1,365,5);
    }
    car_config_t c; settings_defaults(&c);
    c.aim_advance_mm=500;c.right_aim_advance_mm=700;
    c.target_advance_mm=420;c.right_target_advance_mm=620;
    c.arc_rest_ms=3100;c.arc_steer_ms=4100;
    c.pivot_left_deg=-200;c.pivot_right_deg=220;
    assert(!settings_validate(&c));
    puts("PASS manual settings beyond old input caps");
}
