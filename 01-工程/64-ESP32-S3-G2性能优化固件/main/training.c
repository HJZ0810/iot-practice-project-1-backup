#include "training.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifndef CAR_HOST
#include "esp_heap_caps.h"
#include "esp_attr.h"
#define FAST_SAMPLE IRAM_ATTR
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "esp_app_desc.h"
#endif

// G2T2 byte delta codec. Each block starts against a zero frame and can
// be retried independently. Copy the volatile bytes and encode the other
// bytes only when changed. At most 64 data + 10 presence bytes.
enum { SLOTS=16, POOL_BYTES=1920*1024, BLOCK=240,
       PACKET=18680, MAX_RECORD=74 };
_Static_assert(BLOCK*MAX_RECORD+250 <= PACKET,"one block must fit");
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
typedef struct {meta_t meta;} run_t;
static run_t runs[SLOTS];
static run_t *active;
static uint8_t *pool;
static uint32_t peak_dt,peak_work,peak_follow,peak_ai,late_count;
static uint32_t run_bytes,last_bytes,acked_frames,overflow_runs;
static uint32_t in_flight_end,in_flight_bytes;
static bool probing;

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
    for (unsigned n=POOL_BYTES;n>=512*1024;n-=64*1024) {
        pool=heap_caps_malloc(n,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
        if(pool){capacity=n;break;}
    }
}
#else
#define FAST_SAMPLE
static uint8_t fixture[POOL_BYTES];
void training_init(void){boot=0x1234;pool=fixture;capacity=POOL_BYTES;}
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

// Positions run modulo twice the buffer size. Single producer owns
// write_at, single consumer owns read_at. Counters wrap at a ring boundary.
static uint32_t advance(uint32_t pos,uint32_t amount)
{
    pos+=amount;
    return pos>=capacity*2 ? pos-capacity*2 : pos;
}
static uint32_t used(uint32_t w,uint32_t r)
{
    return w>=r ? w-r : 2*capacity-r+w;
}
static size_t encode(uint8_t *dst,const frame_t *current,const frame_t *prev)
{
    const uint8_t *a=(const uint8_t *)current,*b=(const uint8_t *)prev;
    static const uint8_t fixed[]={0,1,4,8,12,13,16,20,34,35,57,58,59,60};
    static const uint8_t common[]={22,24,26,28,36,37,40,41};
    static const uint8_t rare[]={2,3,5,6,7,9,10,11, 14,15,17,18,19,21,23,25,
        27,29,30,31,32,33,38,39, 42,43,44,45,46,47,48,49,
        50,51,52,53,54,55,56,61, 62,63};
    uint8_t *p=dst+2;
    dst[0]=dst[1]=0;
    for(unsigned i=0;i<sizeof(fixed);i++)*p++=a[fixed[i]];
    for(unsigned i=0;i<sizeof(common);i++){
        unsigned j=common[i];
        if(a[j]!=b[j]){dst[0]|=1u<<i;*p++=a[j];}
    }
    for(unsigned k=0;k<sizeof(rare);k+=8){
        uint8_t *mask=p++;
        *mask=0;
        for(unsigned i=0;i<8 && k+i<sizeof(rare);i++){
            unsigned j=rare[k+i];
            if(a[j]!=b[j]){*mask|=1u<<i;*p++=a[j];}
        }
        if(*mask)dst[1]|=1u<<(k/8);
        else --p;
    }
    return p-dst;
}

// Single producer. Slots are 64-byte aligned relative to the ring start.
// No delta encoder, allocation, queue or waits on the control path.
static inline bool append_frame(const frame_t *f)
{
    uint32_t w=LOAD(write_at);
    if(capacity-used(w,LOAD(read_at))<sizeof(*f))return false;
    memcpy(pool+(w>=capacity?w-capacity:w),f,sizeof(*f));
    STORE(write_at,advance(w,sizeof(*f)));
    run_bytes+=sizeof(*f);
    ++active->meta.frames;
    return true;
}

void training_timing(uint32_t dt,uint32_t work,uint32_t follow,unsigned ai)
{
    if(dt>LOAD(peak_dt))STORE(peak_dt,dt);
    if(work>LOAD(peak_work))STORE(peak_work,work);
    if(follow>LOAD(peak_follow))STORE(peak_follow,follow);
    if(ai>LOAD(peak_ai))STORE(peak_ai,ai);
    if(dt>10000)STORE(late_count,LOAD(late_count)+1);
}

void training_start(const car_config_t *c,uint32_t epoch,uint32_t flags,uint32_t map,
                    unsigned request,uint32_t now)
{
    uint32_t h=LOAD(head);
    if(active || !pool || h-LOAD(tail)>=SLOTS || capacity-used(LOAD(write_at),LOAD(read_at))<sizeof(frame_t)){
        STORE(dropped,LOAD(dropped)+1);return;
    }
    active=&runs[h%SLOTS];
    STORE(peak_dt,0);STORE(peak_work,0);STORE(peak_follow,0);STORE(peak_ai,0);STORE(late_count,0);
    run_bytes=0;
    active->meta=(meta_t){.magic={'G','2','T','2'},.boot=boot,.serial=++serial,
        .epoch=epoch,.options=flags,.map=map,.request=request,.goal=c->race_laps,
        .length=c->lap_length_mm,.start=now,
        .params={c->left_ticks_per_m,c->right_ticks_per_m,c->dark_high,c->reverse_sensors,
        c->steer_left_us,c->steer_center_us,c->steer_right_us,c->steer_kp_milli,c->steer_kd_ms,
        c->track_steer_rate,c->track_diff_assist_pct,c->track_split_bias_pct,c->track_right_steer_pct,
        c->imu_gain_pct,c->track_accel_pct_s,c->track_decel_pct_s,c->track_filter_ms,
        c->tail_peak_pct,c->track_fast_steer_pct,c->track_tight_steer_pct,c->track_steer_limit_pct,
        c->track_diff_start_mm_s,c->track_width_channels,c->track_width_tolerance}};
#ifdef CAR_HOST
    strcpy(active->meta.version,"1.6.42-g2");
#else
    strlcpy(active->meta.version,esp_app_get_description()->version,sizeof(active->meta.version));
#endif
    STORE(recording,serial);
}

static int16_t bounded(int32_t n){return n>32767?32767:n<-32768?-32768:n;}
void FAST_SAMPLE training_sample(const car_status_t *s,const imu_sample_t *imu,bool fresh,
                     const uint8_t *raw,const uint32_t *times,unsigned n,unsigned missed,
                     uint32_t now,float distance,float steer,float diff,bool valid,bool brake,bool lost)
{
    if (!active) return;
    meta_t *m=&active->meta;
    if(m->overflow){++m->overflow;return;}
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
    if(!append_frame(&f)){++m->overflow;return;}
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
    STORE(last_bytes,run_bytes);
    if(m->overflow)STORE(overflow_runs,LOAD(overflow_runs)+1);
    STORE(last_frames,m->frames);STORE(last_overflow,m->overflow);
    active=NULL;
    if(m->frames) STORE(head,LOAD(head)+1);
    else STORE(dropped,LOAD(dropped)+1);
    STORE(recording,0);
}

#ifdef CAR_HOST
static bool paused(void){return LOAD(recording)!=0;}
#else
static bool paused(void){return LOAD(recording) || car_race_active();}
#endif
// One transaction in flight. A response must match boot, run and end
// offset. Only the exact bytes in that transaction become writable again.
size_t training_packet(char *dst,size_t cap)
{
    if(paused() || cap<PACKET)return 0;
    uint32_t r=LOAD(tail);
    size_t len=0;
    probing=false;
    in_flight_bytes=0;
    if(r==LOAD(head)){
        if(LOAD(link_ok))return 0;
        probing=true;
        memcpy(dst,"G2H2",4);
        frame_t f={0},prev={0};
        for(unsigned i=0;i<240;i++){
            if(paused())return 0;
            uint8_t *raw=(uint8_t *)&f;
            for(unsigned j=0;j<sizeof(f);j++)raw[j]=(uint8_t)(i*31+j);
            size_t n=encode((uint8_t *)dst+4+len,&f,&prev);
            prev=f;
            len+=n;
        }
        len+=4;
        for(;len<PACKET-4;len++)dst[len]=(char)len;
    }else{
        const run_t *run=&runs[r%SLOTS];
        uint32_t off=LOAD(offset),end=off;
        uint32_t pos=LOAD(read_at);
        len=246;
        // Encode whole independent blocks only during idle. The next start
        // discards this partial packet without advancing the read cursor.
        while(end<run->meta.frames){
            frame_t prev={0};
            unsigned stop=end+BLOCK;
            if(stop>run->meta.frames)stop=run->meta.frames;
            size_t next=len;
            for(unsigned i=end;i<stop;i++){
                if(paused())return 0;
                frame_t f;
                memcpy(&f,pool+(pos>=capacity?pos-capacity:pos),sizeof(f));
                uint8_t buf[MAX_RECORD];
                size_t n=encode(buf,&f,&prev);
                if(next+n+4>PACKET){next=0;break;}
                memcpy(dst+next,buf,n);
                next+=n;
                prev=f;
                pos=advance(pos,sizeof(f));
            }
            if(!next)break;
            len=next;
            end=stop;
        }
        if(end==off || paused())return 0;
        in_flight_bytes=(end-off)*sizeof(frame_t);
        in_flight_end=end;
        uint16_t count=(uint16_t)(end-off);
        memcpy(dst,&run->meta,240);
        memcpy(dst+240,&off,4);
        memcpy(dst+244,&count,2);
    }
    if(paused())return 0;
    uint32_t crc=checksum(dst,len);
    memcpy(dst+len,&crc,4);
    return len+4;
}
void training_ack(int code,const char *response)
{
    STORE(last_code,code);
    if(code!=200)return;
    if(probing){
        probing=false;
        if(!strcmp(response,"ready2"))STORE(link_ok,1);
        else STORE(last_code,-1);
        return;
    }
    uint32_t r=LOAD(tail);
    if(r==LOAD(head) || !in_flight_bytes)return;
    const run_t *run=&runs[r%SLOTS];
    uint32_t end=in_flight_end;
    char expect[64];
    snprintf(expect,sizeof(expect),"%"PRIu32":%"PRIu32":%"PRIu32,boot,run->meta.serial,end);
    if(strcmp(response,expect)){STORE(last_code,-1);return;}
    STORE(link_ok,1);
    STORE(acked_frames,LOAD(acked_frames)+end-LOAD(offset));
    STORE(read_at,advance(LOAD(read_at),in_flight_bytes));
    in_flight_bytes=0;
    if(end==run->meta.frames){
        STORE(last_saved,run->meta.serial);
        STORE(offset,0);
        STORE(tail,r+1);
    }else STORE(offset,end);
}

int training_status(char *dst,size_t cap)
{
    uint32_t r=LOAD(tail),h=LOAD(head);
    uint32_t w=LOAD(write_at),taken=used(w,LOAD(read_at));
    if(taken>capacity)taken=0; // status snapshot raced a release
    return snprintf(dst,cap,"{\"boot\":%"PRIu32",\"capacity_bytes\":%"PRIu32
        ",\"free_bytes\":%"PRIu32",\"used_bytes\":%"PRIu32
        ",\"server_ready\":%"PRIu32",\"recording\":%"PRIu32",\"pending\":%"PRIu32
        ",\"sent_frames\":%"PRIu32",\"last_saved\":%"PRIu32",\"skipped_runs\":%"PRIu32
        ",\"last_frames\":%"PRIu32",\"overflow\":%"PRIu32
        ",\"last_bytes\":%"PRIu32",\"acked_frames\":%"PRIu32",\"overflow_runs\":%"PRIu32
        ",\"peak_us\":[%"PRIu32",%"PRIu32",%"PRIu32",%"PRIu32"],\"over10ms\":%"PRIu32
        ",\"http\":%d}",boot,capacity,capacity-taken,taken,LOAD(link_ok),LOAD(recording),h-r,
        LOAD(offset),LOAD(last_saved),LOAD(dropped),LOAD(last_frames),LOAD(last_overflow),
        LOAD(last_bytes),LOAD(acked_frames),LOAD(overflow_runs),
        LOAD(peak_dt),LOAD(peak_work),LOAD(peak_follow),LOAD(peak_ai),LOAD(late_count),LOAD(last_code));
}

bool training_drained(void)
{
    return !LOAD(recording) && LOAD(tail)==LOAD(head) && LOAD(read_at)==LOAD(write_at);
}

#ifndef CAR_HOST
void *training_reserve_trace(size_t bytes)
{
    const uint32_t reserve=640*1024;
    if(!pool || bytes>reserve || capacity<1280*1024+reserve || !training_drained())return NULL;
    STORE(write_at,0);
    STORE(read_at,0);
    STORE(capacity,capacity-reserve);
    return pool+capacity;
}
// One short diagnostic window on the first confirmed OTA boot. Calculations are private and never feed vehicle I/O.
#include "ai_track.h"
static uint32_t bench[2][11],bench_at;
static line_follower_t test_follower;
static ai_observer_t test_ai;
static uint8_t *scratch;
static void bench_tick(const car_config_t *c,uint32_t now,uint32_t dt,unsigned missing)
{
    if(now<4000000 || now>150000000)return;
    if(!scratch)scratch=heap_caps_malloc(8192,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    unsigned mode=(now/5000000)%2;
    uint32_t *p=bench[mode];
    static const uint8_t pattern[]={24,24,12,6,3,6,12,24,24,48,96,192,96,48};
    uint8_t raw[5];uint32_t times[5];
    unsigned j=bench_at++;
    for(unsigned i=0;i<5;i++){
        raw[i]=pattern[((5*j+i)/42)%sizeof(pattern)];
        times[i]=now-4000+1000*i;
    }
    line_feedback_t fb={.traveled_mm=4.3f,.yaw_dps=((int)(j%201)-100)*.9f,.gyro_valid=true,
        .odometry_valid=true,.sprint=true,.race_patch=true,.unmapped_sprint=true};
    uint32_t a=stamp();
    fb.hint=ai_observer_update(&test_ai,raw,times,5,0,true);
    uint32_t b=stamp();
    line_output_t out=line_follow_with_feedback(&test_follower,c,raw[4],raw,5,.005f,80,true,fb);
    uint32_t d=stamp();
    if(mode && scratch){
        frame_t f={.us=now,.imu_us=now-500,.ticks={34*j,33*j},.mm=4*j,.yaw10=(int16_t)(fb.yaw_dps*10),
            .steer1000=(int16_t)(out.steering*1000),.pulse=(uint16_t)(1700+out.steering*400),
            .left=(uint8_t)out.left_duty,.right=(uint8_t)out.right_duty,.n=5,.track=raw[4]};
        memcpy(f.mask,raw,5);
        memcpy(scratch+64*(j%128),&f,sizeof(f));
    }
    uint32_t end=stamp();
    ++p[0];p[1]+=dt>10000;p[2]+=missing;p[3]+=b-a;p[4]+=d-b;p[5]+=end-d;
    uint32_t vals[]={dt,b-a,d-b,end-d,end-now};
    for(unsigned i=0;i<5;i++)if(vals[i]>p[6+i])p[6+i]=vals[i];
}
int bench_json(char *buf,size_t cap)
{
    size_t n=0;
    for(unsigned mode=0;mode<2;mode++){
        int len=snprintf(buf+n,cap-n,",\"bench%u\":[",mode);
        if(len<0 || (size_t)len>=cap-n)return -1;
        n+=len;
        for(int i=0;i<11;i++){
            len=snprintf(buf+n,cap-n,"%s%lu",i?",":"",(unsigned long)bench[mode][i]);
            if(len<0 || (size_t)len>=cap-n)return -1;
            n+=len;
        }
        buf[n++]=']';
    }
    buf[n++]='}';return n;
}
static uint32_t bench_armed;
void bench_enable(void){STORE(bench_armed,1);}
void bench_idle(const car_config_t *c,uint32_t now,uint32_t dt,unsigned missed,bool ready,bool idle)
{
    if(!LOAD(bench_armed))return;
    if(!idle || now>150000000){
        STORE(bench_armed,0);
        return;
    }
    if(ready)bench_tick(c,now,dt,missed);
}
#endif
