#include "training.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifndef CAR_HOST
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "esp_app_desc.h"
#endif

// One control-task producer, one idle-time cloud consumer. Commit a whole
// run by publishing head. A slot is immutable until the server acknowledges it.
enum { SLOTS=8, MAX_FRAMES=19200, PART=288 };
typedef struct {
    uint32_t us;
    int32_t ticks[2];
    uint32_t imu_us,mm;
    int16_t yaw10;
    uint16_t pulse;
    int16_t steer1000,diff1000;
    uint16_t speed,map_mm,flags;
    int16_t age_us;
    uint8_t left,right,request,limit,track,line,lap,n,miss,confidence,weight,isolated;
    uint8_t mask[8],delta10[8];
} frame_t;
typedef struct {
    char magic[4];
    uint32_t boot,serial,epoch,options,map,request,goal,length,frames,laps,
             overflow,max_copy_us,copy_us,max_loop_us,start;
    uint32_t lap_ms[8];
    int32_t params[24];
    char reason[32],version[16];
} meta_t;
_Static_assert(sizeof(meta_t)==240 && sizeof(frame_t)==64,"training wire layout");
typedef struct {meta_t meta; uint32_t begin;} run_t;
static run_t runs[SLOTS];
static run_t *active;
static frame_t *pool;
static uint32_t capacity,boot,serial,write_at,read_at,head,tail,dropped,recording;
static uint32_t offset,last_saved,link_ok;
static int last_code;
static uint32_t last_frames,last_overflow;
#define LOAD(v) __atomic_load_n(&(v),__ATOMIC_ACQUIRE)
#define STORE(v,x) __atomic_store_n(&(v),(x),__ATOMIC_RELEASE)
#ifndef CAR_HOST
static inline uint32_t stamp(void){return (uint32_t)esp_timer_get_time();}
static uint32_t checksum(const char *p,size_t n){return esp_rom_crc32_le(0,(const uint8_t *)p,n);}
void training_init(void)
{
    boot=esp_random();
    for (unsigned n=MAX_FRAMES;n>=4800;n-=2400) {
        pool=heap_caps_malloc(n*sizeof(frame_t),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
        if(pool){capacity=n;break;}
    }
}
#else
static frame_t fixture[MAX_FRAMES];
void training_init(void){boot=0x1234;pool=fixture;capacity=MAX_FRAMES;}
static uint32_t stamp(void){static unsigned t;return ++t;}
static uint32_t checksum(const char *p,size_t n){
    uint32_t c=~0U;
    for(size_t i=0;i<n;i++){
        c^=(uint8_t)p[i];
        for(int k=0;k<8;k++) c=(c>>1)^((c&1)?0xedb88320U:0);
    }
    return ~c;
}
#endif

void training_start(const car_config_t *c,uint32_t epoch,uint32_t flags,uint32_t map,
                    unsigned request,uint32_t now)
{
    uint32_t h=LOAD(head);
    if(active || !pool || h-LOAD(tail)>=SLOTS || write_at-LOAD(read_at)>=capacity){
        STORE(dropped,LOAD(dropped)+1);return;
    }
    active=&runs[h%SLOTS];
    active->begin=write_at;
    active->meta=(meta_t){.magic={'G','2','T','1'},.boot=boot,.serial=++serial,
        .epoch=epoch,.options=flags,.map=map,.request=request,.goal=c->race_laps,
        .length=c->lap_length_mm,.start=now,
        .params={c->left_ticks_per_m,c->right_ticks_per_m,c->dark_high,c->reverse_sensors,
        c->steer_left_us,c->steer_center_us,c->steer_right_us,c->steer_kp_milli,c->steer_kd_ms,
        c->track_steer_rate,c->track_diff_assist_pct,c->track_split_bias_pct,c->track_right_steer_pct,
        c->imu_gain_pct,c->track_accel_pct_s,c->track_decel_pct_s,c->track_filter_ms,
        c->tail_peak_pct,c->track_fast_steer_pct,c->track_tight_steer_pct,c->track_steer_limit_pct,
        c->track_diff_start_mm_s,c->track_width_channels,c->track_width_tolerance}};
#ifdef CAR_HOST
    strcpy(active->meta.version,"1.6.40-g2");
#else
    strlcpy(active->meta.version,esp_app_get_description()->version,sizeof(active->meta.version));
#endif
    STORE(recording,serial);
}

static int16_t bounded(int32_t n){return n>32767?32767:n<-32768?-32768:n;}
void training_sample(const car_status_t *s,const imu_sample_t *imu,bool fresh,
                     const uint8_t *raw,const uint32_t *times,unsigned n,unsigned missed,
                     uint32_t now,float distance,float steer,float diff,bool valid,bool brake,bool lost)
{
    if (!active) return;
    meta_t *m=&active->meta;
    if(m->overflow || write_at-LOAD(read_at)>=capacity){++m->overflow;return;}
    uint32_t t=stamp();
    if(n>8){missed+=n-8;n=8;}
    frame_t f={.us=now-m->start,.ticks={s->ticks[0],s->ticks[1]},.imu_us=imu->us-m->start,
        .mm=distance>0?(uint32_t)(distance+.5f):0,.yaw10=bounded((int32_t)(imu->dps*10)),
        .pulse=s->steer_us,.steer1000=(int16_t)(steer*1000),.diff1000=(int16_t)(diff*1000),
        .speed=s->measured_mm_s,.map_mm=s->course_position_mm,
        .flags=(fresh?1:0)|(valid?2:0)|(s->track_ai_used?4:0)|(s->tail_active?8:0)|
          (s->bridging?16:0)|(s->track_rejoining?32:0)|(s->map_control?64:0)|
          (!strcmp(s->state,"recovering")?128:0)|(brake?256:0)|(s->track_odometry?512:0)|
          (s->track_ai_inferred?1024:0)|(s->track_ai?2048:0)|(s->track_differential?4096:0)|
          (!strcmp(s->state,"seeking")?8192:0)|(s->track_encoders==3?16384:0)|(lost?32768:0),
        .age_us=n?bounded((int32_t)(now-times[n-1])):0,
        .left=(uint8_t)(s->duty_pct[0]+.5f),.right=(uint8_t)(s->duty_pct[1]+.5f),
        .request=s->requested_speed,.limit=s->track_speed,.track=s->track,.line=s->line_mask,
        .lap=s->lap_count,.n=n,.miss=missed>255?255:missed,.confidence=s->nav_confidence,
        .weight=s->nav_weight,.isolated=s->isolated_edges};
    for(unsigned i=0;i<n;i++){
        f.mask[i]=raw[i];
        if(i){uint32_t dt=times[i]-times[i-1];f.delta10[i]=dt>2544?255:(dt+5)/10;}
    }
    pool[write_at%capacity]=f;
    write_at++;m->frames++;
    uint32_t cost=stamp()-t;
    m->copy_us+=cost;
    if(cost>m->max_copy_us)m->max_copy_us=cost;
}
void training_finish(const car_status_t *s,const char *reason)
{
    if(!active)return;
    meta_t *m=&active->meta;
    m->laps=s->lap_count;m->max_loop_us=s->track_loop_us;
    memcpy(m->lap_ms,s->lap_ms,sizeof(m->lap_ms));
    if(!reason)reason="interrupted";
    size_t len=0;
    while(len<sizeof(m->reason)-1 && reason[len])len++;
    memcpy(m->reason,reason,len);
    STORE(last_frames,m->frames);STORE(last_overflow,m->overflow);
    active=NULL;
    if(m->frames) STORE(head,LOAD(head)+1);
    else STORE(dropped,LOAD(dropped)+1);
    STORE(recording,0);
}

// One bounded packet following a successful idle poll. Offset advances
// only on an explicit durable server acknowledgement. Never consume a
// partial run, reuse an unacknowledged slot or block the control task.
size_t training_packet(char *dst,size_t cap)
{
    if(LOAD(recording) || cap<sizeof(meta_t)+8+PART*sizeof(frame_t))return 0;
    uint32_t r=LOAD(tail);
    if(r==LOAD(head)){
        if(LOAD(link_ok))return 0;
        // Exercise the largest binary transfer once per boot while idle.
        size_t n=sizeof(meta_t)+4+PART*sizeof(frame_t);
        memcpy(dst,"G2H1",4);
        for(size_t i=4;i<n;i++)dst[i]=(char)i;
        uint32_t crc=checksum(dst,n);
        memcpy(dst+n,&crc,4);
        return n+4;
    }
    const run_t *run=&runs[r%SLOTS];
    uint32_t off=LOAD(offset),n=run->meta.frames-off;
    if(n>PART)n=PART;
    size_t at=(run->begin+off)%capacity,first=capacity-at;
    if(first>n)first=n;
    memcpy(dst,&run->meta,sizeof(meta_t));
    memcpy(dst+sizeof(meta_t),&off,4);
    char *data=dst+sizeof(meta_t)+4;
    memcpy(data,pool+at,first*sizeof(frame_t));
    if(n>first)memcpy(data+first*sizeof(frame_t),pool,(n-first)*sizeof(frame_t));
    size_t len=sizeof(meta_t)+4+n*sizeof(frame_t);
    uint32_t crc=checksum(dst,len);
    memcpy(dst+len,&crc,4);
    return len+4;
}
void training_ack(int code,const char *response)
{
    STORE(last_code,code);
    if(code!=200)return;
    if(!strcmp(response,"ready")){STORE(link_ok,1);return;}
    uint32_t r=LOAD(tail);
    if(r==LOAD(head))return;
    const run_t *run=&runs[r%SLOTS];
    uint32_t end=LOAD(offset)+PART;
    if(end>run->meta.frames)end=run->meta.frames;
    char expect[64];
    snprintf(expect,sizeof(expect),"%"PRIu32":%"PRIu32":%"PRIu32,boot,run->meta.serial,end);
    if(strcmp(response,expect)){STORE(last_code,-1);return;}
    STORE(link_ok,1);
    if(end==run->meta.frames){
        STORE(last_saved,run->meta.serial);
        STORE(read_at,run->begin+end);
        STORE(offset,0);
        STORE(tail,r+1);
    }else STORE(offset,end);
}

int training_status(char *dst,size_t cap)
{
    uint32_t r=LOAD(tail),h=LOAD(head);
    return snprintf(dst,cap,"{\"boot\":%"PRIu32",\"capacity_frames\":%"PRIu32
        ",\"server_ready\":%"PRIu32",\"recording\":%"PRIu32",\"pending\":%"PRIu32
        ",\"sent_frames\":%"PRIu32",\"last_saved\":%"PRIu32",\"skipped_runs\":%"PRIu32
        ",\"last_frames\":%"PRIu32",\"overflow\":%"PRIu32
        ",\"http\":%d}",boot,capacity,LOAD(link_ok),LOAD(recording),h-r,
        LOAD(offset),LOAD(last_saved),LOAD(dropped),LOAD(last_frames),LOAD(last_overflow),LOAD(last_code));
}
