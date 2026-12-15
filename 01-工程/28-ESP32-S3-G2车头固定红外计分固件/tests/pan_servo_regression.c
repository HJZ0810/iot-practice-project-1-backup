#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    assert(c.pan_slew_us_s==2500 && c.pan_left_us>c.pan_center_us && c.pan_right_us<c.pan_center_us);
    c.pan_left_us=850; c.pan_right_us=2150; c.pan_center_us=1720;
    int steer=c.steer_center_us;
    pan_from_legacy(&c);
    assert(c.pan_left_us==2150 && c.pan_center_us==1720 && c.pan_right_us==850);
    assert(c.steer_center_us==steer && !settings_validate(&c));
    puts("PASS pan swapped L/C/R 2150/1720/850, steering independent");
    assert(pan_jog_us(&c,-1)==1800 && pan_jog_us(&c,0)==1720 && pan_jog_us(&c,1)==1640);
    c.pan_left_us=1730;
    assert(pan_jog_us(&c,-1)==1730);
    puts("PASS pan jog 1800/1720/1640, clipped to nearer endpoints");
    for (int speed=500;speed<=5000;speed+=500) {
        float pos=1720;
        const int way[]={2150,850,1720};
        for (int j=0;j<3;++j) {
            int goal=way[j],n=0;
            while (pos!=goal) {
                float old=pos;
                unsigned pulse=pan_slew(&pos,goal,speed,5000);
                assert(++n<=521 && fabsf(pos-old)<=speed*.005f+.001f);
                assert(fabsf(pos-goal)<fabsf(old-goal) && pulse>=850 && pulse<=2150);
                if (speed==2500 && n==1 && !j) assert(pulse==1733);
            }
            if(speed==2500) printf("pan destination %d us in %d ms\n",goal,n*5);
        }
    }
    float pos=1720;
    assert(pan_slew(&pos,850,2500,0)==1720);
    assert(pan_slew(&pos,850,2500,100000)==1695);
    assert(pan_slew(&pos,2150,2500,5000)==1708);
    puts("PASS pan speed bounds, reversal, delayed tick and center return");
    return 0;
}
