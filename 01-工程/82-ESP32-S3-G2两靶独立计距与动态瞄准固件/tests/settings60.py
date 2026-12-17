import sys,subprocess,tempfile,struct,json,zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'cloud'))
from training_store import metadata,analyze,HEADER
from relay import expand_state
for extra in [None,0,80,500]:
 n=106 if extra is None else 107
 body=(b'G27' if n==106 else b'G28')+b'v\0idle\0\0\0\0'+struct.pack('<%dI4f'%n,*([0]*106+([] if n==106 else [extra])+[0.]*4))
 assert expand_state(body).get('finish_extra_cm')==extra
print('PASS G27 and G28')
with zipfile.ZipFile(sys.argv[1])as z:
 key=next(k[:-4] for k in z.namelist()if k.endswith('.bin'))
 h=list(HEADER.unpack(z.read(key+'.header')))
 raw=z.read(key+'.bin')
 h[-1]=b'1.6.46-g2';h[4]|=80<<16
 h[9]+=160
 tail=bytearray(raw[-64:])
 t=struct.unpack_from('<I',tail)[0];dist=struct.unpack_from('<I',tail,16)[0]
 for i in range(1,161):
  struct.pack_into('<I',tail,0,t+5000*i);struct.pack_into('<I',tail,16,dist+5*i);raw+=tail
 q=analyze(metadata(HEADER.pack(*h)),raw)
 print(q['extension'],q['faults'])
 assert q['extension']['travel_mm']==800 and q['run_ms']==21080 and not q['faults'] and len(q['laps'])==2
with tempfile.TemporaryDirectory() as tmp:
 p=Path(tmp)
 (p/'nvs.h').write_text("""
#include <assert.h>
typedef int nvs_handle_t;
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_STATE 1
#define NVS_READONLY 0
#define NVS_READWRITE 1
static char flash[2048];static size_t len;
static int nvs_open(const char *k,int flags,int *h){*h=1;return 0;}
static void nvs_close(int h){}
static int nvs_get_blob(int h,const char*k,void *buf,size_t *n){assert(len<=*n);memcpy(buf,flash,len);*n=len;return 0;}
static int nvs_set_blob(int h,const char*k,const void*buf,size_t n){assert(n<=sizeof(flash));memcpy(flash,buf,n);len=n;return 0;}
static int nvs_commit(int h){return 0;}
""")
 (p/'run.c').write_text("""
#include "settings.c"
#include "mission.h"
#include <stdio.h>
int main(void){
 car_config_t c;settings_defaults(&c);assert(!c.finish_extra_cm);
 c.steer_kp_milli=911;c.race_laps=3;c.track_accel_pct_s=51;
 saved_config_t old={.version=29,.config=c};
 len=offsetof(saved_config_t,config.finish_extra_cm);
 memcpy(flash,&old,len);
 car_config_t restored;assert(settings_load(&restored)==0 && !memcmp(&restored,&c,sizeof(c)));
 assert(c.exit_shot_cm==6 && c.exit_second_cm==14);
 old.version=30;old.config.finish_extra_cm=23;old.config.pan_left_deg=30;old.config.pan_right_deg=20;
 len=offsetof(saved_config_t,config.exit_shot_cm);memcpy(flash,&old,len);
 assert(!settings_load(&restored) && !memcmp(&old.config,&restored,sizeof(restored)));
 old.version=31;old.config.exit_shot_cm=0;len=offsetof(saved_config_t,config.exit_min_deg);
 memcpy(flash,&old,len);old.config.exit_shot_cm=6;assert(!settings_load(&restored) && !memcmp(&old.config,&restored,sizeof(restored)));
 assert(restored.exit_min_deg==80 && restored.exit_max_deg==95 && restored.exit_shot_cm==6);
 old.version=32;old.config.exit_min_deg=85;old.config.exit_shot_cm=11;
 len=offsetof(saved_config_t,config.exit_second_cm);memcpy(flash,&old,len);
 assert(!settings_load(&restored)); c.pan_left_deg=30;c.pan_right_deg=20;c.finish_extra_cm=23;
 assert(!memcmp(&c,&restored,sizeof(c)));
 c.exit_second_cm=-1;assert(settings_validate(&c));c.exit_second_cm=201;assert(settings_validate(&c));
 c=restored;c.exit_min_deg=95;assert(settings_validate(&c));c.exit_min_deg=96;assert(settings_validate(&c));
 c.exit_min_deg=29;assert(settings_validate(&c));c.exit_min_deg=78;c.exit_max_deg=97;assert(!settings_validate(&c));
 c.exit_shot_cm=201;assert(settings_validate(&c));c.exit_shot_cm=-1;assert(settings_validate(&c));
 c.exit_shot_cm=0;assert(!settings_validate(&c));c.exit_shot_cm=200;
 c.exit_second_cm=123;c.finish_extra_cm=80;assert(!settings_save(&c));assert(!settings_load(&restored) && !memcmp(&restored,&c,sizeof(c)));
 c.finish_extra_cm=501;assert(settings_validate(&c));c.finish_extra_cm=-1;assert(settings_validate(&c));
 puts("PASS v29/v30/v31/v32 migrations, retained tuning and pan, v33 independent distances, angle range and persistence, exit 0-200, finish 0-500");
 for(int laps=1;laps<=8;laps++)for(int cm=0;cm<=500;cm++){
   c.race_laps=laps;c.finish_extra_cm=cm;
   mission_t m;mission_reset(&m);mission_race_start(&m);
   mission_input_t in={.encoders_ok=true,.imu_ok=true,.track=24};
   mission_count_race_lap(&m,&c,in);
   for(int j=1;j<=laps;j++){
    in.ms=j*10000;in.distance_mm=j*c.lap_length_mm+3.5f;
    in.course_turn_deg=j*360;mission_count_race_lap(&m,&c,in);
    assert(m.lap_count==j && m.lap_ms[j-1]==in.ms);
    if(j<laps)assert(m.phase==CAR_FOLLOW && !m.finish_target_mm);
   }
   if(!cm){assert(m.phase==CAR_FINISHED);continue;}
   assert(m.phase==CAR_FOLLOW && !m.parking && m.finish_target_mm==in.distance_mm+10*cm);
   mission_t fail=m;mission_input_t bad=in;bad.encoders_ok=false;
   mission_count_race_lap(&fail,&c,bad);assert(fail.phase==CAR_FAULT);
   fail=m;bad=in;bad.ms+=1000*c.max_run_s;
   mission_count_race_lap(&fail,&c,bad);assert(fail.phase==CAR_FAULT);
   in.distance_mm+=10*cm-1;in.ms+=10*cm;in.track=255;in.course_turn_deg+=360;
   mission_count_race_lap(&m,&c,in);assert(m.phase==CAR_FOLLOW);
   in.distance_mm+=1;in.ms+=5;in.track=24;mission_count_race_lap(&m,&c,in);
   assert(m.phase==CAR_FINISHED && m.lap_count==laps && m.lap_ms[laps-1]==laps*10000);
 }
 puts("PASS 4008 lap-distance cases; 8-lap cap, actual closure origin, encoder fault, timeout");
}""")
 subprocess.run(['gcc','-I.', '-I',str(root/'main'),'-O2','-Wall','-Werror','-std=c11','run.c',str(root/'main/mission.c'),'-o','run.exe'],cwd=p,check=True)
 subprocess.run([str(p/'run.exe')],cwd=p,check=True)
