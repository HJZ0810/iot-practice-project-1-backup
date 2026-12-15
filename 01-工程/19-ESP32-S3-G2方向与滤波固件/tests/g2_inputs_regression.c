#include <assert.h>
#include <stdio.h>
#include "settings.h"
#include "g2_inputs.h"

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    assert(c.swap_motors && c.left_motor_rev && c.right_motor_rev);
    assert(c.left_encoder_rev && !c.right_encoder_rev);
    puts("PASS G2 forward/reverse defaults and encoder polarity");
    gray_stream_t g={0};
    uint32_t t=0xfffff100u;
    const uint8_t input[]={24,24,0,24,255,24,8,4,2,1,1,255,255,0,0,24,24};
    const uint8_t want[]= {24,24,24,24,24,24,24,8,4,2,1,1,255,255,0,0,24};
    for (unsigned i=0;i<sizeof(input);i++) {
        t+=1000;
        assert(gray_push(&g,input[i],t)==want[i]);
    }
    assert(gray_push(&g,128,t+4000)==128);
    for (unsigned i=0;i<256;i++) {
        g=(gray_stream_t){0};
        assert(gray_push(&g,i,0)==i);
        assert(gray_push(&g,255-i,1000)==i);
        assert(gray_push(&g,i,2000)==i);
    }
    puts("PASS G2 256 masks, spikes, sweep, bar, gap and timestamp rollover");
    wheel_check_t w={0};
    const float duty[]={24,24},split[]={60,20},bad[]={1.3f,.055f},good[]={1,1};
    for(int i=0;i<60;i++) assert(wheel_check(&w,split,bad,5000));
    for(int i=0;i<30;i++) wheel_check(&w,duty,bad,5000);
    assert(w.unreliable);
    for(int i=0;i<30;i++) wheel_check(&w,duty,good,5000);
    assert(!w.unreliable);
    puts("PASS G2 odometry mismatch, differential exclusion and recovery");
    return 0;
}
