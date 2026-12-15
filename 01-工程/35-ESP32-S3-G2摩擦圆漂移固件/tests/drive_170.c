#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "race_drift.h"
#include "mission.h"
#include "g2_inputs.h"

static course_profile_t p;
static race_nav_t nav;
static course_run_t course;
static race_drift_t s;

static drift_input_t prepare(int side,int direction)
{
    p=(course_profile_t){.count=40,.verified=true};
    nav=(race_nav_t){.direction=direction,.confidence=74,.position=1000};
    course=(course_run_t){.phase=COURSE_LOCKED,.mode=TRACK_MAP};
    for (int k=0;k<40;k++) p.turn[k]=k>=5 && k<=14 ? 71*side*direction : 0;
    s=(race_drift_t){0};
    return (drift_input_t){.dt=.005f,.ds=5,.dyaw=.573f*side,.speed=1050,.duty=100,
        .length=4000,.ceiling=100,.peak=75,.limit=1,.slew=5.6f,
        .rate=114*side,.heading=0,.line={.mask=side>0?48:12,.width=2,.center=1.2f*side},
        .entry=true,.enabled=true,.sensors=true,.laps=1};
}
static drift_output_t tick(drift_input_t i) { return race_drift_step(&s,&p,&nav,&course,i); }

static void corner(int side,int dir)
{
    drift_input_t i=prepare(side,dir);
    nav.position=1000;
    i.line.center=1.0f*side;
    int brakes=0,reversed=0;
    drift_output_t o=tick(i);
    o=tick(i); /* 8 ms optical evidence */
    assert(o.phase==D_BRAKE && o.source==3);
    for (int t=0;t<26;t++) {
        if (t) { i.ds=5; i.heading+=side*.573f; i.progress+=5; nav.position+=5; }
        float outer=side>0 ? o.left:o.right, inner=side>0 ? o.right:o.left;
        assert(fabsf(outer-100)<0.01f);
        if (o.brake_mask) {
            brakes++;
            assert(o.brake_mask==(side>0?2u:1u) && fabsf(inner)<0.01f);
        }
        if (inner<-20) reversed++;
        o=tick(i);
        if (o.phase==D_CATCH) break;
    }
    assert(brakes>=4 && reversed>=6);
    printf("PASS drift map side=%d dir=%d: lock=%d ticks, inner reverse=%d ticks, outer=100\n",
        side,dir,brakes,reversed);

    // Driving phase must stay counter-steered once slip has built, and the
    // idle line controller must not get the wheel back until the catch phase.
    int catch_ticks=0;
    for (int t=0;t<170;t++) {
        i.heading+=side*.50f;
        i.rate=100*side;
        i.progress+=5; nav.position+=5;
        drift_output_t q=tick(i);
        if (q.phase==D_CATCH) { catch_ticks++; assert(q.left>=0&&q.left<=75&&q.right>=0&&q.right<=75); }
        if (!q.phase) break;
    }
    assert(catch_ticks>=1 && !s.phase && s.brake_count==1);
    puts("PASS drift returns to line following with both wheels forward");
}

static void reactive(void)
{
    // No map, first lap: a 90 mm straight, then a curve whose gyro yaw is
    // 0.10 deg/mm. Once the 60 mm rolling window is complete the controller
    // must recognise the bend without any stored profile.
    course.mode=0; course.phase=0; s=(race_drift_t){0};
    p=(course_profile_t){0};
    drift_input_t i={.dt=.005f,.ds=5,.speed=960,.duty=100,.ceiling=100,.peak=65,
        .limit=1,.slew=5.6f,.entry=true,.enabled=true,.sensors=true,.laps=0,.length=4000};
    int start=-1;
    for (int t=0;t<70;t++) {
        int turning=t>=18;
        i.progress=t*5+5;
        i.dyaw=turning ? .50f : 0;
        i.rate=turning ? 100 : 0;
        i.heading+=i.dyaw;
        i.steering=turning ? 0.25f : 0.0f;
        i.line=(line_observation_t){.mask=48,.width=2,.center=turning?1.2f:0};
        drift_output_t o=tick(i);
        if (start<0 && o.phase) start=t;
        assert(o.source==1);
    }
    assert(start>=30 && start<=45);
    assert(s.brake_count==1 && s.side==1);
    printf("PASS drift reactive first lap triggers at tick %d (no map, no learned bins)\n",start);
}

static void throttle_and_peak(void)
{
    for (int mode=0;mode<2;mode++) {
        drift_input_t i=prepare(1,1);
        i.ceiling=mode?70:100;
        i.duty=mode?70:100;
        i.peak=mode?40:75;
        drift_output_t o=tick(i);
        o=tick(i);
        assert(o.phase==D_BRAKE);
        if (mode) assert(fabsf(o.left-85)<0.01f);   // outer boosted, never below 85
        for (int t=0;t<12;t++) {
            i.heading+=.573f; i.rate=114; i.progress+=5; nav.position+=5;
            o=tick(i);
            float outer=o.left, inner=o.right;
            assert(outer>=85 && outer<=100);
            if (i.peak==75) assert(inner<=0.01f || o.phase==D_CATCH);
        }
    }
    puts("PASS drift works at 70% base throttle with 40% reverse and at 100% / 75%");
}

static void limits(void)
{
    // Loss of line mid-slide: bounded blind budget then abort.
    drift_input_t i=prepare(1,1);
    for (int k=15;k<40;k++) p.turn[k]=71;
    drift_output_t o=tick(i);
    o=tick(i);
    assert(o.phase==D_BRAKE);
    int t=0;
    for (;t<400;t++) {
        i.heading+=.45f; i.rate=90; i.progress+=5; nav.position+=5;
        if (t==3) { i.line=(line_observation_t){0}; }
        o=tick(i);
        if (o.abort) break;
    }
    assert(o.abort && !o.phase && t>=160 && t<=210);
    // Sensor failure must release cleanly, never leave a wheel command.
    i=prepare(1,1); tick(i); tick(i);
    i.sensors=false;
    o=tick(i);
    assert(o.abort && !o.phase);
    puts("PASS drift aborts when the line stays lost past the blind budget and on sensor loss");
}

static void gates(void)
{
    car_config_t cfg;settings_defaults(&cfg);
    for (int e=0;e<2;e++) {
        mission_t m;mission_reset(&m);m.first_white=true;
        for(int t=0;t<60;t++) {
            mission_input_t x={.distance_mm=5*t,.ms=5*t,.track=t<16?48:0,.imu_ok=true,.drift_edge_loss=e};
            mission_count_race_lap(&m,&cfg,x);
        }
        assert(m.parking==!e);
        cfg.swap_motors=e;
        assert(g2_brake_mask(&cfg,1,false)==(e?2u:1u));
        assert(g2_brake_mask(&cfg,2,false)==(e?1u:2u));
        assert(g2_brake_mask(&cfg,2,true)==3);
    }
    puts("PASS drift mirrored single-wheel brake routing and white-gate edge rejection");
}

/* ---- friction-circle vehicle model --------------------------------------- */
typedef struct { double x,y,psi,vx,vy,r; } car_t;
#define SIM_DT 0.005
#define SIM_M 0.8
#define SIM_LF 0.11
#define SIM_LR 0.11
#define SIM_T 0.155
#define SIM_MU 0.55
#define SIM_G 9.81
#define SIM_CA 9.0
#define SIM_R 0.50

typedef struct {
    double peak_slip, peak_rate, min_inner, max_offset, final_offset, final_slip;
    int drive_ticks, drive_low, kick_ticks, catch_ticks;
    int outer_ok;
} sim_stats_t;

static void path_pt(double s,double *px,double *py,double *psi)
{
    const double s1=0.50, arc=SIM_R*1.5707963268;
    if (s<s1) { *px=s; *py=0; *psi=0; }
    else if (s<s1+arc) { double th=(s-s1)/SIM_R; *px=s1+SIM_R*sin(th); *py=SIM_R*(1-cos(th)); *psi=th; }
    else { double th=1.5707963268; *px=s1+SIM_R+ (s-s1-arc)*cos(th); *py=SIM_R+(s-s1-arc)*sin(th); *psi=th; }
}

static void sim_step(car_t *c,double dl,double dr,bool bl,bool br,double steer)
{
    double Nf=0.5*SIM_M*SIM_G, Nr=0.5*SIM_M*SIM_G, Nt=Nr*0.5;
    double cap=SIM_MU*Nt;
    double delta=steer*0.48;
    double vx=fmax(c->vx,0.05);
    double vyf=c->vy+c->r*SIM_LF, vyr=c->vy-c->r*SIM_LR;
    double af=atan2(vyf,vx)-delta, ar=atan2(vyr,vx);
    /* Rear tyres: longitudinal demand from motor speed error uses the friction
       circle first; the lateral force gets whatever grip is left over. */
    double vfree=1.45, kt=cap/0.18;
    double fxl=bl?fmax(-cap,fmin(cap,-vx/0.18*cap)):fmax(-cap,fmin(cap,kt*(dl*0.01*vfree-vx)));
    double fxr=br?fmax(-cap,fmin(cap,-vx/0.18*cap)):fmax(-cap,fmin(cap,kt*(dr*0.01*vfree-vx)));
    double cy_l=sqrt(fmax(0,cap*cap-fxl*fxl)), cy_r=sqrt(fmax(0,cap*cap-fxr*fxr));
    double fyl=fmax(-cy_l,fmin(cy_l,-SIM_CA*ar));
    double fyr_r=fmax(-cy_r,fmin(cy_r,-SIM_CA*ar));
    double fyf=fmax(-SIM_MU*Nf,fmin(SIM_MU*Nf,-2*SIM_CA*af));
    double fx=fxl+fxr-fyf*sin(delta), fy=fyf*cos(delta)+fyl+fyr_r;
    double M=SIM_LF*fyf*cos(delta)-SIM_LR*(fyl+fyr_r)+(SIM_T*0.5)*(fxl-fxr);
    double Iz=SIM_M*((SIM_LF+SIM_LR)*(SIM_LF+SIM_LR)+SIM_T*SIM_T)/12.0;
    c->vx+=(fx/SIM_M+c->r*c->vy)*SIM_DT;
    c->vy+=(fy/SIM_M-c->r*c->vx)*SIM_DT;
    c->r+=(M/Iz)*SIM_DT;
    double fxw=c->vx*cos(c->psi)-c->vy*sin(c->psi);
    double fyw=c->vx*sin(c->psi)+c->vy*cos(c->psi);
    c->x+=fxw*SIM_DT; c->y+=fyw*SIM_DT; c->psi+=c->r*SIM_DT;
}

static double nearest_s(const car_t *c,double guess)
{
    double best=guess,bd=1e9;
    for (double s=fmax(0,guess-0.03); s<guess+0.10; s+=0.002) {
        double px,py,ps; path_pt(s,&px,&py,&ps);
        double d=(px-c->x)*(px-c->x)+(py-c->y)*(py-c->y);
        if (d<bd) { bd=d; best=s; }
    }
    return best;
}

static void simulate(int side,int peak,sim_stats_t *st)
{
    car_t c={0};
    c.vx=0.55;
    if (side<0) c.psi=0;                     // mirrored run uses line/pitch sign only
    double s=0;
    race_drift_t d={0};
    course_profile_t prof={.count=40,.verified=true};
    for (int k=5;k<=13;k++) prof.turn[k]=(int8_t)(side>0?71:-71);
    race_nav_t nv={.direction=1,.confidence=80,.conflict=0,.position=0};
    course_run_t cr={.phase=COURSE_LOCKED,.mode=TRACK_MAP};
    *st=(sim_stats_t){.peak_slip=0,.peak_rate=0,.min_inner=1e9,.outer_ok=1};
    double pitch_prev=0;
    for (int t=0;t<520;t++) {
        s=nearest_s(&c,s);
        double px,py,ps; path_pt(s+0.06,&px,&py,&ps);
        // sensor sits 100 mm ahead of the CG
        double sx=c.x+0.10*cos(c.psi), sy=c.y+0.10*sin(c.psi);
        double rx=-sin(c.psi), ry=cos(c.psi);
        double off_mm=((px-sx)*rx+(py-sy)*ry)*1000.0*(side>0?1:-1);
        double pitch=fmax(-3.5,fmin(3.5,off_mm/12.0));
        line_observation_t line={.mask=fabs(off_mm)<=42?48:0,.width=2,.center=(float)pitch};
        double steer,dl,dr; bool bl=false,br=false;
        double rate_deg=c.r*57.29578;
        drift_input_t in={.dt=SIM_DT,.ds=c.vx*SIM_DT*1000.0,.dyaw=rate_deg*SIM_DT,
            .speed=c.vx*1000.0,.duty=100,.ceiling=100,.peak=peak,.limit=1,.slew=5.6f,
            .heading=c.psi*57.29578f,.rate=rate_deg,.progress=(float)(s*1000.0),
            .line=line,.entry=true,.enabled=true,.sensors=true,.laps=1,.length=4000};
        drift_output_t o=race_drift_step(&d,&prof,&nv,&cr,in);
        if (o.phase) {
            dl=o.left; dr=o.right; steer=o.steer;
            bl=(o.brake_mask&1)!=0; br=(o.brake_mask&2)!=0;
            double outer=side>0?dl:dr;
            if (o.phase==D_BRAKE) { st->kick_ticks++; if (outer<99.0) st->outer_ok=0; }
            else if (o.phase==D_DRIVE) { st->drive_ticks++; if (outer<85.0) st->drive_low++; }
            else if (o.phase==D_CATCH) st->catch_ticks++;
            double inner=side>0?dr:dl;
            if (inner<st->min_inner) st->min_inner=inner;
        } else {
            // simple line follower used only before the drift / after release
            double dpdt=(pitch-pitch_prev)/SIM_DT;
            steer=fmax(-1,fmin(1,0.22*pitch+0.012*dpdt-0.0012*rate_deg));
            dl=dr=fmax(35,fmin(100,100*(0.72+0.5*(1.05-c.vx))));
        }
        pitch_prev=pitch;
        sim_step(&c,dl,dr,bl,br,steer);
        nv.position=(float)(s*1000.0);
        double sp=hypot(c.vx,c.vy);
        if (sp>0.35 && c.vx>0.05) {
            double slip=fabs(atan2(c.vy,c.vx))*57.29578;
            if (slip>st->peak_slip) st->peak_slip=slip;
        }
        if (fabs(rate_deg)>st->peak_rate) st->peak_rate=fabs(rate_deg);
        double lat=fabs((c.y-0.0))*1000.0;
        if (t>40 && s>0.55 && lat>st->max_offset) st->max_offset=lat;
        if (t==519) {
            st->final_offset=fabs(c.y)*1000.0;
            st->final_slip=fabs(atan2(c.vy,c.vx))*57.29578;
        }
    }
}

static void physics(void)
{
    const int side=1;
    sim_stats_t a,b;
    simulate(side,75,&a);
    simulate(side,40,&b);
    fprintf(stderr,"SIM side=+1 peak=75: slip=%.1f deg peak_rate=%.0f inner_min=%.0f kick=%d drive=%d lift=%d catch=%d end_slip=%.1f\n",
        a.peak_slip,a.peak_rate,a.min_inner,a.kick_ticks,a.drive_ticks,a.drive_low,a.catch_ticks,a.final_slip);
    fprintf(stderr,"SIM side=+1 peak=40: slip=%.1f deg peak_rate=%.0f inner_min=%.0f kick=%d drive=%d lift=%d catch=%d end_slip=%.1f\n",
        b.peak_slip,b.peak_rate,b.min_inner,b.kick_ticks,b.drive_ticks,b.drive_low,b.catch_ticks,b.final_slip);
    assert(a.outer_ok && a.kick_ticks>5 && a.drive_ticks>30);
    assert(a.drive_low*2<=a.drive_ticks);
    assert(a.peak_slip>=12.0 && a.peak_slip<=55.0 && a.peak_rate>=180.0);
    assert(a.min_inner<=-60.0 && a.final_slip<8.0);
    assert(b.peak_slip>=8.0 && b.final_slip<8.0);
    puts("PASS friction-circle bicycle model: inner reverse breaks rear balance, body slip >= 12 deg, recovers");
}

int main(void)
{
    for (int side=-1;side<=1;side+=2) for(int dir=-1;dir<=1;dir+=2) corner(side,dir);
    reactive(); throttle_and_peak(); limits(); gates();
    physics();
    return 0;
}
