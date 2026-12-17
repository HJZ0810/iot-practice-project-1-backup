// Host wire fixture. The Python integration test provides a temporary ESP header.
#include "training.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static char buf[19200], prev[19200];
static void save(const char *file,size_t length)
{
    FILE *f=fopen(file,"wb");
    assert(f && fwrite(buf,1,length,f)==length);
    fclose(f);
}
static void run(unsigned id,unsigned count,int mode)
{
    const unsigned start=0xfff00000u;
    car_config_t c={.race_laps=2,.lap_length_mm=9900,.dark_high=1,.steer_center_us=1500};
    unsigned speed=mode==2?30:100;
    car_status_t s={.state="track",.track_encoders=3,.track_ai=true,.track_differential=true,
        .requested_speed=speed,.track_speed=speed,.measured_mm_s=1000,.steer_us=1500,.track=24,.line_mask=24};
    training_start(&c,id,mode==1?35:3,mode==1?13:0,speed,start);
    for(unsigned i=0;i<count;i++) {
        unsigned now=start+5000*i;
        uint32_t times[5]={now-4100,now-3100,now-2100,now-1100,now-100};
        uint8_t raw[5]={24,24,24,24,24};
        imu_sample_t imu={.us=now-500,.dps=37.2f};
        s.ticks[0]=s.ticks[1]=i*38;
        s.duty_pct[0]=s.duty_pct[1]=speed;
        s.lap_count=mode==2?0:i/1980;
        if(i>=1980)s.lap_ms[0]=9900;
        if(i>=3960)s.lap_ms[1]=19800;
        s.bridging=mode==1 && i==1300;
        bool lost=mode==1 && i>=2400 && i<2410;
        s.state=lost?"recovering":"track";
        training_sample(&s,&imu,true,raw,times,5,0,now,i*5,.1f,.02f,true,false,lost,id==1?(i==1?13:1):0);
    }
    if(id!=5)assert(!training_packet(buf,sizeof buf)); // run 5 rejected when full
    training_finish(&s,mode==2?"stopped":"competition_finished");
}
static void drain(unsigned id,unsigned n)
{
    unsigned end=0;
    for(unsigned off=0;off<n;off=end){
        size_t len=training_packet(buf,sizeof buf);
        uint16_t count;
        memcpy(&count,buf+244,2);
        end=off+count;
        assert(count && end<=n && len>250 && len<=18680);
        memcpy(prev,buf,len);
        training_ack(503,"");
        training_ack(200,"wrong");
        assert(len==training_packet(buf,sizeof buf) && !memcmp(buf,prev,len));
        char file[64];
        snprintf(file,sizeof file,"%u-%u.bin",id,off);
        save(file,len);
        snprintf(file,sizeof file,"4660:%u:%u",id,end);
        training_ack(200,file);
    }
}
int main(void)
{
    training_init();
    size_t len=training_packet(buf,sizeof buf);
    assert(len==18680);
    save("probe.bin",len);
    training_ack(200,"ready44");
    run(1,3961,0);
    run(2,3961,1);
    drain(1,3961);drain(2,3961);
    run(3,1000,2);
    drain(3,1000);
    run(4,90000,2);
    run(5,20,2);
    training_status(buf,sizeof buf);
    unsigned frames=atoi(strstr(buf,"last_frames")+13);
    assert(frames>19200 && frames<90000);
    drain(4,frames);
    assert(training_packet(buf,sizeof buf)==0);
    training_status(buf,sizeof buf);
    puts(buf);
    assert(strstr(buf,"\"last_saved\":4") && strstr(buf,"\"skipped_runs\":1") && strstr(buf,"\"overflow_runs\":1"));
    puts("PASS C queue, active gate, CRC packets, wrong ACK, timer and ring wrap, overflow, no overwrite");
}


