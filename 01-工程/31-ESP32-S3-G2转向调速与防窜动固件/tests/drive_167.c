#include "mission.h"
#include <assert.h>
#include <stdio.h>

static int run(int side,int advance)
{
    car_config_t c;
    settings_defaults(&c);
    assert(c.aim_advance_mm==100 && c.right_aim_advance_mm==100);
    assert(c.pivot_left_deg==-45 && c.pivot_right_deg==45);
    c.mode=1;
    if (side<0) c.aim_advance_mm=advance;
    else c.right_aim_advance_mm=advance;
    assert(!settings_validate(&c));
    mission_t m;
    mission_reset(&m);
    m.fixed_ir=true;
    mission_input_t i={.imu_ok=true,.encoders_ok=true,.yaw_deg=531};
    int mark=-1;
    for(int mm=0;mm<520;++mm){
        i.ms=mm*5;
        i.distance_mm=mm;
        i.track=mm<60 ? 24 : mm<85 ? 255 : side<0 ? 24 : 0;
        mission_output_t o=mission_update(&m,&c,i);
        assert(!o.fire_addr && !o.pivot_pct && m.phase!=CAR_FAULT);
        if(m.target_side && mark<0) mark=mm;
        if(mark<0) continue;
        assert(m.target_side==side && m.send_after_mm==mark+advance);
        if(mm<mark+advance) {
            assert(m.phase==CAR_APPROACH && !o.brake && o.speed_mm_s>0 && o.speed_mm_s<=c.crawl_mm_s);
            if(mark+advance-mm<=10) assert(o.speed_mm_s<=105);
            continue;
        }
        assert(m.phase==CAR_BRAKE && o.brake && mm==mark+advance);
        for(int t=0;t<50;t++){
            i.ms+=5;i.wheels_still=t>=35;
            o=mission_update(&m,&c,i);
            assert(!o.fire_addr && !o.pivot_pct);
            if(!i.wheels_still)assert(m.phase==CAR_BRAKE);
        }
        assert(m.phase==CAR_AIM && m.aim_deg==531+side*45);
        printf("PASS approach %s mark=%d mm brake=%d mm advance=%d mm turn=%+d deg after stop\n",
             side<0?"left":"right",mark,mm,advance,side*45);
        return mark;
    }
    assert(0);return -1;
}

int main(void)
{
    for(int side=-1;side<=1;side+=2){
        int start=run(side,0);
        assert(run(side,100)==start);
        assert(run(side,side<0?80:125)==start);
        assert(run(side,350)==start);
    }
    return 0;
}
