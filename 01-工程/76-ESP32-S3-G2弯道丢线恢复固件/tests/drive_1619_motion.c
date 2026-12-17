#include "arc_model.h"
int main(void) {
  for(int k=0;k<2;k++)for(int side=-1;side<=1;side+=2)for(int pct=20;pct<=100;pct+=20){
    car_config_t c; settings_defaults(&c);c.mode=1;
    if(side<0){c.cross_forward_q=3;c.q_hundredths[4]=20;}
    mission_t m;mission_input_t i=arc_start(&m,&c,side,pct);
    arc_model_t p={.lag=.075,.braking=k?.075:.025};
    printf("PASS simulation %2d %3d %d ",side,pct,k);
    for(int n=0;n<5000 && mission_pivoting(&m);n++) {
      i.ms+=5;i.track=0;

      mission_output_t o=mission_update(&m,&c,i);
      
      arc_tick(&p,&i,o);
    }
    assert(m.rejoining && m.phase==CAR_FOLLOW);
    printf("exit yaw=%+.1f y=%.1f ",i.yaw_deg-725,p.y);
    i.distance_mm=m.rejoin_mm;
    for(int j=0;j<3000 && m.rejoining && m.phase==CAR_FOLLOW;j++){
        i.ms+=5; i.track=arc_line(&p);
        mission_output_t o=mission_update(&m,&c,i);
        float d=i.pivot_drift_mm;
        float duty=fabsf(m.turn_error)>6?fminf(55,pct):pct;
        if(!o.brake) {
          o.turn_left_pct=duty*(1+fminf(0,.18f*o.steering));
          o.turn_right_pct=duty*(1-fmaxf(0,.18f*o.steering));
        }
        arc_tick(&p,&i,o);
        i.distance_mm+=i.pivot_drift_mm-d;
    }
    assert(!m.rejoining && !m.fault && fabsf(i.yaw_deg-725)<=6);
    printf("final yaw=%+.1f ",i.yaw_deg-725);
    printf("%s dY%.1f X%.1f\n",m.fault?m.fault:"ok",p.y,p.x);
  }
}
