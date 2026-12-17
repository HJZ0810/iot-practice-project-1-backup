#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "mission.h"
#include "race_nav.h"
#include "ai_track.h"
#include "g2_inputs.h"
#include "pan_servo.h"
static course_profile_t p;
static car_config_t config;
static line_follower_t follower;
static ai_observer_t ai;
static int64_t esp_timer_get_time(void){return 0;}
static int inferred,used,votes,total;
#include "race_lane.h"
static line_output_t follow(blank_nav_t blank,uint8_t mask,uint8_t *unfiltered,uint8_t *raw_samples,
    uint32_t *sample_time_us,unsigned captured_count,unsigned skipped,float dt_s,float track_step_mm,float track_wheel_delta_mm,float yaw){
    struct {int cruise_duty;}command={70};
    struct {int track,track_ai,track_ai_used,track_ai_inferred,isolated_edges;uint16_t track_ai_us,track_ai_peak_us;}status={.track=mask};
    struct {float dps;}imu={yaw};
    course_guidance_t guidance={0};
    (void)unfiltered;
    course_run_t course={.mode=TRACK_MAP};
    bool race_loss=false,marker_zone=false,short_loss=false,narrow=true,map_odometry=true;
    mission_t mission={0};
    bool model_lane=true,fresh=true,track_odometry=true;
    size_t raw_count=captured_count;
    const char *stop=NULL;
    #include "visible.inc"
    assert(!stop);
    total++;used+=status.track_ai_used;inferred+=status.track_ai_inferred;votes+=fb.hint.mask!=0;
    assert(isfinite(o.steering)&&fabs(o.steering)<=1.001 && o.left_duty<=70.1 && o.right_duty<=70.1);
    return o;
}
static void replay(void){
    int reset,us,age,n,miss,mask,speed,delta,yaw;
    gray_stream_t gray={0};
    while(scanf("%d%d%d%d%d%d%d%d%d",&reset,&us,&age,&n,&miss,&mask,&speed,&delta,&yaw)==9){
        if(reset){ai=(ai_observer_t){0};follower=(line_follower_t){0};gray=(gray_stream_t){0};}
        uint8_t raw[8],fil[8];uint32_t ts[8];
        for(int i=0;i<n;i++){unsigned m,t;assert(scanf("%u%u",&m,&t)==2);raw[i]=m;ts[i]=t;}
        if(!n||!mask||race_obscured(mask)){ai=(ai_observer_t){0};continue;}
        if(miss)gray.ready=false;
        for(int i=0;i<n;i++)fil[i]=gray_push(&gray,raw[i],ts[i]);
        follow((blank_nav_t){0},mask,raw,fil,ts,n,miss,us*.000001f,speed*us*.000001f,delta*.001f,yaw*.1f);
    }
    printf("70%% optical replay: visible ticks %d, inferred %d, corroborated votes %d, applied %d\n",total,inferred,votes,used);
}
static float wrap(float x){return fmodf(x+9900,9900);}
static void boundaries(void){
    race_nav_t s;race_nav_start(&s,&p);white_nav_prepare(&s,&p);s.position=7100;
    course_run_t r={.phase=COURSE_LOCKED};
    blank_nav_t b={0};
    #define tick(w,e,h,o,t,d) white_nav_step(&b,&s,&r,&p,w,e,h,o,t,d,0,700,600)
    assert(!tick(1,0,0,1,.005,3.5));
    assert(!tick(0,1,0,1,.005,3.5));
    assert(!tick(0,0,1,1,.005,3.5));
    assert(tick(1,0,0,1,.005,3.5)&&b.anchored && fabsf(b.position-7460)<.1);
    assert(!tick(1,0,0,0,.005,3.5) && !tick(1,0,0,1,.005,3.5));
    tick(0,1,0,1,.005,3.5);assert(!tick(1,0,0,1,.081,3.5));
    tick(0,1,0,1,.005,3.5);assert(!tick(1,0,0,1,.005,NAN));
    r.phase=COURSE_DEGRADED;
    tick(0,1,0,1,.005,3.5);assert(!tick(1,0,0,1,.005,3.5));
    r.phase=COURSE_LOCKED;
    tick(0,1,0,1,.005,3.5);
    for(int i=0;i<7;i++) tick(0,0,1,1,.005,3.5);
    assert(!tick(1,0,0,1,.005,3.5));
    s.position=6150;
    tick(0,1,0,1,.005,3.5);assert(tick(1,0,0,1,.005,3.5)&&!b.anchored);
    s.position=7300;
    tick(0,1,0,1,.005,3.5);p.verified=false;assert(!tick(1,0,0,1,.005,3.5));
    p.verified=true;
    tick(0,1,0,1,.005,3.5);
    for(int i=1;i<=170;i++){
        if(i==60)assert(!tick(0,1,0,1,.005,3.5));
        else assert(tick(1,0,0,1,.005,3.5));
        assert(b.anchored && b.distance==i*3.5);
    }
    assert(tick(1,0,0,1,.005,3.5)); assert(!tick(1,0,0,1,.005,3.5));
    tick(0,1,0,1,.005,3.5);
    for(int i=0;i<958;i++)assert(tick(1,0,0,1,.005,0));
    for(int i=0;i<5;i++)tick(1,0,0,1,.005,0);
    assert(!b.armed);
    for(int width=380;width<=630;width+=5){
        mission_t m; mission_reset(&m);b=(blank_nav_t){0};
        for(int i=0;i<260;i++){
            float d=i*3.5f;
            int gap=d>=150&&d<150+width;
            bool bridge=tick(gap,!gap,0,1,.005f,3.5f);
            mission_input_t in={.ms=5*i,.distance_mm=d,.cruise_duty=70,.encoders_ok=true,
                .map_bridge=bridge,.gap_steer=b.steer,.track=gap?0:24};
            mission_output_t o=mission_update(&m,&config,in);
            if(m.phase==CAR_FAULT)break;
            if(gap){assert(!o.brake);follower=(line_follower_t){.duty=70,.steering=b.steer};}
            else if(d>150){
                uint8_t a[5]={24,24,24,24,24},z[5]={24,24,24,24,24};
                uint32_t ts[5];for(int j=0;j<5;j++)ts[j]=5000*i+j*1000;
                line_output_t v=follow(b,24,a,z,ts,5,0,.005f,3.5,0,0);
                if(width<590) assert(!v.brake);
            }
        }
        if(width<590)assert(m.phase==CAR_FOLLOW && m.patch_mm[2]>=0);
        if(width>=610)assert(m.phase==CAR_FAULT);
    }
    config.pan_left_deg=30;config.pan_right_deg=36;
    assert(pan_goal_us(&config,0)==config.pan_center_us);
    assert(pan_goal_us(&config,-1)==config.pan_center_us+lroundf((config.pan_left_us-config.pan_center_us)*30/45.f));
    assert(pan_goal_us(&config,1)==config.pan_center_us+lroundf((config.pan_right_us-config.pan_center_us)*36/45.f));
    puts("PASS firmware 30/36 and center, 51 white lengths, optical handoff, distance/time cutoffs, bad odom, stale/shoulder/isolated return, far mark");
}
// Independent road model from the measured straight boundaries and arc radii.
static float road(float pos){
    float x=wrap(pos);
    return x<1200?0:x<2500?155.f/896:x<3000?0:x<4300?155.f/859:
        x<6200?0:x<7400?155.f/840:x<8000?0:x<9200?155.f/826:0;
}
static float simulate(int newer,float center,int dir,float bias,float mark,float width,float v,float lag,float gain){
    // A draw moves C to another side by swapping it with the old patch.
    p.patches[0].mm=center==2750 ? 7679 : 2816;
    p.patches[1].mm=center==5250 ? 7679 : 5427;
    float x=wrap(center-dir*.5f*width),ds=v*.005f;
    race_nav_t s;race_nav_start(&s,&p);white_nav_prepare(&s,&p);s.position=wrap(x+bias-dir*ds);s.direction=dir;
    course_run_t r={.phase=COURSE_LOCKED};
    blank_nav_t b={0};p.patches[2].mm=lroundf(wrap(center+mark));
    float y=0,heading=0,yaw=dir*road(x-dir*90),servo=yaw/.45f;
    if(newer)white_nav_step(&b,&s,&r,&p,0,1,0,1,.005,ds,yaw*ds,v,600);
    else blank_nav_step(&b,&s,&r,&p,0,1,1,.005,ds,yaw*ds,v,600);
    r.phase=COURSE_DEGRADED;
    for(int i=0;i*ds<width;i++){
        float actual=dir*road(x);
        bool ok=newer?white_nav_step(&b,&s,&r,&p,1,0,0,1,.005,ds,yaw*ds,v,600):
            blank_nav_step(&b,&s,&r,&p,1,0,1,.005,ds,yaw*ds,v,600);
        assert(ok && isfinite(b.steer) && fabs(b.steer)<=.801 && fabs(b.mix)<=.231);
        if(i%4==0)servo=b.steer;
        float mix=b.anchored?b.mix:.18f*b.steer;
        float request=gain*(.365f*servo+.205f*mix);
        yaw+=(request-yaw)*.005f/(lag+.005f);
        heading+=ds*(yaw-actual)/155.f;
        y+=ds*sinf(heading);
        x=wrap(x+dir*ds);
    }
    return fabsf(y+100*sinf(heading));
}
int main(int argc,char **argv){
    assert(argc==3&&course_profile_parse(argv[1],&p)&&p.count==99&&p.patch_count==3&&p.patches[2].kind=='C');
    settings_defaults(&config);config.mode=1;
    setbuf(stdout,NULL);
    replay();assert(total>20000 && inferred>0 && used>0);boundaries();
    for(int k=0;k<4;k++){
        float pos=(float[]){7367,7242,7362,7088}[k],v=k==3?730:660;
        float actual=(float[]){49,54,48,68}[k];
        race_nav_t s;race_nav_start(&s,&p);white_nav_prepare(&s,&p);
        course_run_t r={.phase=COURSE_LOCKED};
        float ds=v*.005f;
        s.position=pos-2*ds;
        blank_nav_t b={0};
        white_nav_step(&b,&s,&r,&p,false,true,false,true,.005,ds,0,v,600);
        float first=0;
        for(int i=0;i<150 && ds*i<445;i++){
            float measure=2.70526f*actual*.005f*expf(-.005f*i/.075f);
            assert(white_nav_step(&b,&s,&r,&p,true,false,false,true,.005,ds,measure,v,600));
            assert(b.anchored && b.steer<.23);
            if(!i)first=b.steer;
            race_nav_update(&s,&r,&p,70,true,.005,ds,measure,(line_observation_t){0},v);
        }
        assert(r.phase!=COURSE_LOCKED);
        printf("PASS sampled pose %.0f mm, yaw %.0f dps, synthetic decay, initial steer %.3f, exit %.3f\n",pos,actual,first,b.steer);
    }
    FILE *fp=fopen(argv[2],"w");assert(fp);
    int centers[]={7700,2750,5250,6900,7400,7500,7900,8000,50};
    int offsets[]={-375,-250,-100,0,150,300};
    for(int c=0;c<9;c++)for(int dir=-1;dir<=1;dir+=2)for(int k=0;k<6;k++)
    for(int m=-1;m<=1;m++)for(int w=-1;w<=1;w++)for(int t=-1;t<=1;t++)
    for(int j=-1;j<=1;j++){
        int center=centers[c],bias=offsets[k],mark=m*60,width=445+w*55;
        float speed=730+60*j,lag=.075f+t*.025f,gain=1.f+.12f*j;
        float old=simulate(0,center,dir,bias,mark,width,speed,lag,gain);
        float now=simulate(1,center,dir,bias,mark,width,speed,lag,gain);
        fprintf(fp,"%d,%d,%d,%d,%d,%.0f,%.3f,%.3f,%.3f\n",center,dir,bias,mark,width,speed,lag,old,now);
    }
    fclose(fp);
    return 0;
}
