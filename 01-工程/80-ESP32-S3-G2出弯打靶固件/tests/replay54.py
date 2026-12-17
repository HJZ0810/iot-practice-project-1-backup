from pathlib import Path
import sys,subprocess,zipfile
sys.path.insert(0,'cloud')
from training_store import metadata,frames
w=Path(sys.argv[1]); model=Path('../1.6.45-g2/model45')
app=Path('main/app_main.c').read_text('utf8')
t=app[app.index('                bool narrow=status.track && !mission_track_wide'):app.index('                status.track_differential=true;',app.index('                bool narrow=status.track && !mission_track_wide'))]
base=(w/'test54.c').read_text().split('static void drive')[0].replace('static course_profile_t profile;','#include "g2_inputs.h"')
code=base+r'''
int main(int argc,char **argv){
    static course_profile_t p;assert(argc==2 && course_profile_parse(argv[1],&p) && p.id==13);
    static race_nav_t nav;course_run_t course={.mode=TRACK_MAP};
    static line_follower_t ref;static ai_observer_t observer;
    unsigned inferred_ai=0,ref_used=0,locks=0;
    bool map_odometry=true;
    line_observation_t line={0};
    float mission_speed=240,wheel_speed[2]={0};
    car_config_t config;settings_defaults(&config);config.mode=1;
    car_config_t competition_config=config;
    line_follower_t follower={0};blank_nav_t blank={0};ai_observer_t ai={0};
    mission_t mission;mission_reset(&mission);
    mission_input_t mission_input={0};
    struct {int cruise_duty;} command={0};
    struct {float dps;unsigned us;} imu={0};
    course_guidance_t guidance={0};
    gray_stream_t gray={0};
    int reset,mask,n,lt,rt,speed,delta,yaw,req;unsigned now,dt,skipped;
    unsigned count=0,masked=0,inferences=0,applied_out=0,hints=0,diff=0,valid_encoders=3;
    while(scanf("%d%u%u%d%d%d%d%d%d%d%d%u",&reset,&now,&dt,&mask,&speed,&delta,&yaw,&lt,&rt,&req,&n,&skipped)==12){
        if(reset){
            race_nav_start(&nav,&p);nav.sprint=req>=80;course=(course_run_t){.mode=TRACK_MAP};
            ref=(line_follower_t){0};observer=(ai_observer_t){0};ai=(ai_observer_t){0};follower=(line_follower_t){0};gray=(gray_stream_t){0};
            preview_gap();
        }
        command.cruise_duty=req;
        simulated_us=now+500;
        imu.dps=yaw*.1f;
        uint32_t sample_time_us[8];uint8_t raw_samples[8],unfiltered[8];
        assert(n<=8);
        if(skipped)gray.ready=false;
        for(int j=0;j<n;j++){unsigned x;assert(scanf("%u%u",&x,&sample_time_us[j])==2);
            unfiltered[j]=x;raw_samples[j]=gray_push(&gray,x,sample_time_us[j]);}
        if(!mask || !n || race_obscured(mask)){observer=(ai_observer_t){0};ai=(ai_observer_t){0};preview_gap();continue;}
        size_t captured_count=n,raw_count=n;
        float dt_s=dt*1e-6f,track_step_mm=speed*dt_s,track_wheel_delta_mm=.001f*delta;
        float mission_distance=lt/15.15f+rt/15.15f;
        float steer=0,left=0,right=0,shift=0,integral[2]={0};
        bool fresh=true,track_odometry=true,brake=false,fast=true;
        char preview=0;unsigned ahead_mm=0;
        // Synthetic windows over real unmarked inputs exercise both transitions.
        bool marker_zone=(count%450)<70;
        struct {uint16_t track_ai_peak_us,track_ai_us;int ticks[2],isolated_edges;int track,track_ai,track_ai_inferred,track_ai_used,nav_weight,map_control,bridging,measured_mm_s;}status={
            .ticks={lt,rt},.track=mask,.measured_mm_s=speed};
        unsigned before=calls,old=applied;
        if(!marker_zone) {
            guidance=race_nav_update(&nav,&course,&p,req,true,dt_s,track_step_mm,
                nav_turn_mm(track_step_mm,track_wheel_delta_mm,imu.dps,dt_s,true),
                line_observe(&config,mask,0,false),ref.speed_mm_s);
            locks+=guidance.pace_lock;
        }
        // Reference uses the original task-one mapped AI + differential, tail disabled.
        line_feedback_t want={.traveled_mm=track_step_mm,.wheel_delta_mm=track_wheel_delta_mm,
            .yaw_dps=imu.dps,.gyro_valid=true,.odometry_valid=true,.course_steer=guidance.steer,
            .course_curvature=guidance.curvature,.course_locked=guidance.locked,
            .course_assist=guidance.assist,.map_blend=guidance.blend,.race_patch=true,
            .sprint=req>=80,.pace_lock=guidance.pace_lock && dt_s>0 && dt_s<=.020f,.road_dps=guidance.road_dps};
        if(marker_zone)observer=(ai_observer_t){0};
        else want.hint=ai_observer_update(&observer,raw_samples,sample_time_us,n,skipped,
            ref.recent_duty>=25.f || ref.speed_mm_s>=280.f);
        line_output_t ref_out=line_follow_with_feedback(&ref,&config,mask,raw_samples,n,dt_s,req,true,want);
        ref_used+=ref_out.ai_used;
        const char *stop=NULL;
        '''+t+r'''
        assert(!stop);
        if(!status.track_ai){ai=(ai_observer_t){0};preview_gap();}
        if(marker_zone){
            assert(!status.track_ai && !status.track_ai_used && before==calls && old==applied && !window.n);
            ++masked;
        }
        assert(isfinite(steer) && isfinite(left) && isfinite(right) && fabsf(steer)<=1.001);
        count++;inferences+=calls-before;applied_out+=applied-old;diff+=fabsf(left-right)>1;
        inferred_ai+=status.track_ai_inferred;hints+=status.track_ai_used;
        (void)integral;(void)line;
        if(!marker_zone)assert(steer==ref_out.steering && left==ref_out.left_duty &&
            right==ref_out.right_duty && brake==ref_out.brake && status.track_ai_used==ref_out.ai_used);
        else {ref=follower;observer=ai;}
    }
    printf("PASS %d%% visible=%u synthetic_zone=%u preview_calls=%u corrections=%u any_ai_used=%u differential=%u\n",command.cruise_duty,count,masked,inferences,applied_out,hints,diff);
    printf("optical_inferred=%u\n",inferred_ai);fflush(stdout);
    assert(count>1000 && masked && diff && inferred_ai && hints==ref_used);
    printf("PASS identical ordinary outputs=%u pace_lock=%u reference_votes=%u\n",count-masked,locks,ref_used);
    assert(!inferences && !applied_out);
    if (command.cruise_duty>=80) assert(locks);
}
'''
(w/'replay.c').write_text(code)
(w/'freertos').mkdir(exist_ok=True)
(w/'freertos/FreeRTOS.h').write_text("typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(lock) ((void)(lock))\n#define portEXIT_CRITICAL(lock) ((void)(lock))\n")
packet=(w/'packet.txt').read_text().strip().replace(':9474:',':250:').replace(':A2816:B5427:C7679',':A2750:B7700:C5250')
(w/'official.txt').write_text(packet)
subprocess.run(['gcc','-I'+str(w),'-Wall','-Wextra','-Werror','-O2','-std=c11','-DCAR_HOST','-Imain',w/'replay.c',*['main/'+n+'.c' for n in ('mission','settings','line_follow','ai_track','gray_model','course','race_nav')],'-lm','-o',w/'replay.exe'],check=True)
for req in [70,80,90,100]:
 data=[]
 with zipfile.ZipFile(model/('runs42.zip' if req==80 else 'runs44.zip')) as z:
  for f in sorted(z.namelist()):
   if not f.endswith('.bin'):continue
   m=metadata(z.read(f[:-4]+'.header'))
   if m['request']!=req or m['options']&64:continue
   for i,r in enumerate(frames(z.read(f))):
    delta=0 if not i else round(1e6*((r.left_ticks-prev.left_ticks)/m['params']['left_ticks_per_m']-(r.right_ticks-prev.right_ticks)/m['params']['right_ticks_per_m']))
    args=[int(i==0),r.us,5000 if not i else r.us-prev.us,r.track,r.speed,delta,r.yaw10,r.left_ticks,r.right_ticks,req,r.n,r.miss]
    for j in range(r.n):args.extend([r.raw[j],max(0,r.us-r.age_us-10*sum(r.delta10[j+1:r.n]))])
    data.append(' '.join(map(str,args)));prev=r
 subprocess.run([w/'replay.exe',packet],input='\n'.join(data),check=True,text=True)

