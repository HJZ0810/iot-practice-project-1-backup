#include "arc_model.h"

// Initial encoder and gyro measurements from the 1.6.10 brake log.
// The motion after this observed stop is a simulation.
static void replay(int side,int log_index)
{
    car_config_t c;settings_defaults(&c);c.mode=1;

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
        assert(m.phase==CAR_BRAKE && o.brake && (side>0 ? o.steering>0 : !o.steering));
    }
    float roll=i.pivot_drift_mm;
    i.wheels_still=true;
    int rest=side>0?c.pair_rest_ms:c.arc_rest_ms;
    for(int n=0;n<2*(rest/5);n++) {
        i.ms+=5;
        i.yaw_dps=n==rest/5 ? 7:0;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase==CAR_BRAKE && o.brake && (side>0 ? o.steering>0 : !o.steering && !o.fire_addr));
    }
    arc_model_t v={.lag=.09f,.braking=.025f,.rest=150,.x=roll};
    int frames=0,lead_start=0,disturbed=0;
    for(int n=0;n<9000 && mission_pivoting(&m);n++) {
        i.ms+=5;
        i.track=arc_line(&v);
        if(m.phase==CAR_AIM && !lead_start)lead_start=i.ms;
        if(lead_start && i.ms-lead_start==(side>0?15:320)) {
            i.wheels_still=false;disturbed=i.ms;
        }
        mission_output_t o=mission_update(&m,&c,i);
        if(m.phase==CAR_FAULT)fprintf(stderr,"FAIL %s leg=%d X=%.2f Y=%.2f\n",m.fault,m.arc.leg,v.x,v.y);
        assert(m.phase!=CAR_FAULT);
        if(disturbed && i.ms-disturbed<=(unsigned)rest)assert(o.brake);
        if(o.fire_addr) frames++;
        assert(m.shot_count<=1);
        arc_tick(&v,&i,o);
    }
    assert(disturbed && frames>2 && m.rejoining && m.ir_active==(side>0) && m.shot_count==1);
    printf("PASS coast %.2f mm side=%+d repeated frame count=%d, settled before restart\n",roll,side,frames);
}

int main(void) {
    for(int side=-1;side<=1;side+=2) for(int n=0;n<2;n++)replay(side,n);
    car_config_t c;settings_defaults(&c);
    c.cross_forward_q=400;c.cross_straight_q=600;
    c.pair_forward_q=700;c.pair_reverse_q=800;
    assert(!settings_validate(&c));
    puts("PASS free quarter-turn inputs for four legs");
}
