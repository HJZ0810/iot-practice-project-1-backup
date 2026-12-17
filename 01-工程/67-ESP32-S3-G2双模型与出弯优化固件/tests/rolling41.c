// Real producer and consumer, no motor commands. Replay actual 64-byte frames.
#include <assert.h>
#include <stdlib.h>
#include "training.c"

static frame_t input[19200];
static char packet[19200],retry[19200];
static unsigned calls,packets;
static size_t sent;
static const unsigned counts[]={6567,6543,11283,12998,22476};
static void add(unsigned count)
{
    car_config_t cfg={.race_laps=2,.lap_length_mm=9900};
    car_status_t status={0};
    training_start(&cfg,1,3,0,30,0);
    assert(active);
    assert(!training_packet(packet,sizeof packet));
    for(unsigned i=0;i<count;i++){
        if(!append_frame(&input[calls++%19200])){puts("pool exhausted");abort();}
    }
    training_finish(&status,"fixture");
}
static unsigned dump(void)
{
    size_t n=training_packet(packet,sizeof packet);
    sent=n;
    assert(n>250 && n<=PACKET);
    uint32_t off;uint16_t count;
    memcpy(&off,packet+240,4);
    memcpy(&count,packet+244,2);
    char name[64];
    snprintf(name,sizeof name,"%05u.pkt",packets++);
    FILE *file=fopen(name,"wb");
    assert(file && fwrite(packet,1,n,file)==n);
    fclose(file);
    return off+count;
}
static void confirm(unsigned end)
{
    char ack[80];
    const run_t *q=&runs[tail%SLOTS];
    snprintf(ack,sizeof ack,"4660:%u:%u",(unsigned)q->meta.serial,end);
    unsigned before=used(write_at,read_at),bytes=in_flight_bytes;
    training_ack(200,ack);
    assert(before-used(write_at,read_at)==bytes && bytes);
    training_ack(200,ack);
    assert(before-used(write_at,read_at)==bytes);
}
int main(void)
{
    FILE *src=fopen("raw.bin","rb"); assert(src && fread(input,sizeof(frame_t),19200,src)==19200);fclose(src);
    training_init();
    assert(training_packet(packet,sizeof packet)==18680);
    FILE *f=fopen("probe.bin","wb");
    assert(f && fwrite(packet,1,PACKET,f)==PACKET);
    fclose(f);
    training_ack(200,"ready45");
    assert(link_ok);
    for(unsigned i=0;i<2;i++)add(counts[i]);
    printf("Two simulated runs, no idle uploads: %u frames, %u bytes of %u, %.3f bytes/frame\n",
           calls,write_at,capacity,write_at/(double)calls);
    unsigned end=dump(),bytes=in_flight_bytes,old=read_at;
    training_ack(503,"");
    training_ack(200,"4660:1:10");
    assert(read_at==old);
    assert(training_packet(retry,sizeof retry)==sent && !memcmp(packet,retry,sent));
    confirm(end);
    printf("First partial ACK released %u bytes, %u runs still queued\n",bytes,head-tail);
    assert(last_saved==0 && offset==end && head-tail==2);
    // Simulate a completed HTTPS response arriving after a new start.
    end=dump();
    car_config_t cfg={.race_laps=2,.lap_length_mm=9900};
    car_status_t s={0};
    training_start(&cfg,1,3,0,30,0);
    assert(active);
    confirm(end);
    assert(!training_packet(packet,sizeof packet));
    for(int i=0;i<150;i++)assert(append_frame(&input[calls++%19200]));
    training_finish(&s,"fixture");
    while(head!=tail)confirm(dump());
    for(unsigned i=2;i<5;i++){
        add(counts[i]);
        while(head!=tail)confirm(dump());
    }
    for(unsigned i=0;i<18;i++){
        add(9761);
        while(head!=tail)confirm(dump());
    }
    assert(used(write_at,read_at)==0 && !overflow_runs && !dropped && acked_frames==calls);
    printf("PASS byte and slot wrap, exact release, bad and duplicate ACK, race restart, %u frames in %u packets\n",calls,packets);
    return 0;
}

