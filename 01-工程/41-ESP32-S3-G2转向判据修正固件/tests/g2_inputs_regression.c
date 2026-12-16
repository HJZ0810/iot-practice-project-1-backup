#include <assert.h>
#include <stdio.h>
#include "settings.h"
#include "g2_inputs.h"
#include "imu_health.h"

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    assert(!c.swap_motors && c.left_motor_rev && c.right_motor_rev);
    float ab[2];
    g2_bridge_duty(&c,(float[]){100,62},ab);
    assert(ab[0]==-100 && ab[1]==-62);
    g2_bridge_duty(&c,(float[]){74,100},ab);
    assert(ab[0]==-74 && ab[1]==-100);
    g2_bridge_duty(&c,(float[]){-24,-24},ab);
    assert(ab[0]==24 && ab[1]==24);
    puts("PASS G2 inner bridge assignment, both directions and reverse");
    assert(imu_skip_burst(2,4000,0,-.4f));
    assert(!imu_skip_burst(2,16000,0,-.4f));
    assert(imu_skip_burst(2,8000,IMU_NO_DATA,1));
    assert(!imu_skip_burst(2,8000,IMU_IO,1));
    puts("PASS G2 intermittent ready bit and vertical impact age limit");
    assert(!c.left_encoder_rev && c.right_encoder_rev);
    int32_t ticks[2]={0};
    for(int swap=0;swap<2;swap++) {
        c.swap_motors=swap;
        assert(g2_decode_wheels(&c,(int32_t[]){1571,0},3,ticks)==3);
        assert(ticks[0]==1571 && ticks[1]==0);
        g2_decode_wheels(&c,(int32_t[]){0,-1571},3,ticks);
        assert(ticks[0]==0 && ticks[1]==1571);
        g2_decode_wheels(&c,(int32_t[]){248,-176},3,ticks);
        assert(ticks[0]-ticks[1]==72);
    }
    puts("PASS G2 independent left/right PCNT and clockwise yaw sign");
    puts("PASS G2 forward/reverse defaults and encoder polarity");
    imu_stream_t s={.last_us=4000,.continuous=true,.good=4};
    uint8_t fault=0;
    assert(imu_accept(&s,8000,0,1,30,&fault));
    assert(!imu_accept(&s,12000,IMU_IO,1,30,&fault) && fault==IMU_IO && !s.continuous);
    for(int i=1;i<=4;i++) assert(imu_accept(&s,12000+4000*i,0,1,55,&fault)==(i==4));
    s.continuous=true;
    assert(!imu_accept(&s,60000,0,1,55,&fault) && !s.continuous && fault==IMU_GAP);
    assert(!imu_accept(&s,64000,0,-1,0,&fault) && fault==IMU_TILT);
    assert(!imu_accept(&s,68000,0,1,995,&fault) && fault==IMU_SATURATION);
    puts("PASS G2 gyro gap, tilt, saturation and four-sample moving recovery");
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
