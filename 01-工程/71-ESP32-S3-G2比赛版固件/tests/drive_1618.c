#include "arc_model.h"
#include "ir_reply.h"
static void replay(int run) {
    const int samples[2][2][2]={{{74,180},{117,262}},{{45,119},{120,262}}};
    car_config_t c;settings_defaults(&c);c.mode=1;c.pair_reverse_q=1;
    mission_t m;mission_input_t i=arc_start(&m,&c,1,31);
    arc_model_t v={.lag=.075f,.braking=.074f};
    unsigned n=0;int legs=0;
    for(int t=0;t<4000 && mission_pivoting(&m);t++){
        i.ms+=5;i.track=0;
        int leg=m.arc.leg;
        mission_output_t o=mission_update(&m,&c,i);
        assert(m.phase!=CAR_FAULT);
        if(o.turn_left_pct)legs|=1<<leg;
        if(leg==ARC_REVERSE && m.arc.moving && n<2){
            i.pivot_left_mm=m.arc.origin[0]-samples[run][n][0]/7.575f;
            i.pivot_right_mm=m.arc.origin[1]-samples[run][n][1]/7.575f;
            i.pivot_drift_mm=(i.pivot_left_mm+i.pivot_right_mm)*.5f;
            i.yaw_deg=m.arc.start_yaw-.4f;
            i.yaw_dps=0;i.wheels_still=false;n++;
        }else{
            arc_tick(&v,&i,o);
            if(leg==ARC_REVERSE && m.arc.moving)i.yaw_deg=m.arc.start_yaw-.4f;
        }
    }
    assert(n==2 && legs==7 && m.phase==CAR_FOLLOW && m.rejoining && m.shot_count==1);
    i.ms+=5;i.distance_mm=m.rejoin_mm;
    mission_output_t o=mission_update(&m,&c,i);
    assert(!o.brake && o.speed_mm_s>0);
    printf("PASS 31%% replay L/R=%d/%d ticks, short reverse -> right reverse -> white restart\n",samples[run][1][0],samples[run][1][1]);
}
int main(void){
    replay(0);replay(1);
    const uint8_t b[]={0xfa,0xf1,0x51,0x01,0x01};
    for(int start=0;start<=2;start+=2)for(int cut=start+1;cut<5;cut++){
        ir_reply_t rx={0};char buf[48]={0};
        ir_reply_feed(&rx,buf,b+start,cut-start,10);
        assert(!rx.ack);
        ir_reply_feed(&rx,buf,b+cut,5-cut,15);
        assert(!strcmp(buf,start?"51 01 01":"FA F1 51 01 01"));
    }
    puts("PASS shared acknowledgement, split 3 and 5 byte replies");
}
