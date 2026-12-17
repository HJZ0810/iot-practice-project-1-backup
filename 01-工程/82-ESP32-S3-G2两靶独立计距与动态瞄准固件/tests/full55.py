from pathlib import Path
import sys,subprocess,zipfile,numpy as np
w=Path(sys.argv[1]);root=Path(sys.argv[2]) if len(sys.argv)>2 else Path('.')
p=root/'main'
tag='base' if root!=Path('.') else 'test'
src=(p/'app_main.c').read_text('utf-8-sig')
def extract(a,b):
 i=src.index(a);return src[i:src.index(b,i)]
(w/'freertos').mkdir(exist_ok=True)
(w/'freertos/FreeRTOS.h').write_text("typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(lock) ((void)(lock))\n#define portEXIT_CRITICAL(lock) ((void)(lock))\n")
(w/'esp_err.h').write_text('typedef int esp_err_t;\n#define ESP_OK 0\n')
body=extract('        uint8_t raw_samples[TRACK_SAMPLE_CAPACITY];','        bool servo_ok = board_servo_output')
body=body.replace('test_command_t command = read_command();','test_command_t command = remote;')
code=r'''
#include <stdio.h>
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ir_reply.h"
#include "pan_servo.h"
#include "white_exit.h"
#include "prepan_control.h"
#include "g2_inputs.h"
#include "ai_track.h"
#include "race_preview.c"
#include "course.h"
#include "race_nav.h"
#include "manual_drive.h"
#include "imu.h"
#include "imu_health.h"
#include "freertos/FreeRTOS.h"
static int64_t esp_timer_get_time(void){return simulated_us;}
#include "race_lane.h"
#define board_boot_pressed() false
#define board_encoder_levels() 0
#define board_motors_available() true
#define board_ir_frame(a,b,c) 0
#define board_ir_read(a,b) 0
#define imu_stationary_allowed(a) ((void)0)
static imu_sample_t reading={.state=2};
imu_sample_t imu_snapshot(void){return reading;}
static int n,lt,rt,miss;
static uint8_t bits[8];static uint32_t ts[8];
static size_t read_track_samples(uint32_t *cursor,uint8_t *o,uint32_t *t,unsigned *s){
 (void)cursor;memcpy(o,bits,n);memcpy(t,ts,n*4);*s=miss;return n;
}
static car_config_t saved_config;
static course_profile_t saved_course;
static car_status_t public_status;
static int settings_busy,io_lock;
static uint8_t board_encoder_counts(int32_t *a){
 a[0]=saved_config.left_encoder_rev?-lt:lt;a[1]=saved_config.right_encoder_rev?-rt:rt;return 3;
}
''' +extract('enum {\n    LOCAL_LEASE_US','static const char *TAG')+'''
static test_command_t remote;
'''+extract('static bool drives','bool car_race_active')+extract('bool car_test_command','void car_status_snapshot')+extract('static int pulse','static esp_err_t motors')+extract('static void listen_ir','static void IRAM_ATTR capture_track_sample')+r'''
int main(int argc,char **argv) {
 assert(argc==4 && course_profile_parse(argv[1],&saved_course));
 int task=atoi(argv[2]),req=atoi(argv[3]);
 settings_defaults(&saved_config);
 public_status.ready=true;public_status.track_encoders=3;
 assert(car_test_command(task==1?TEST_RACE:TEST_TARGET,0,task==1?100+req:1001+4*req,
              task==1?256+516+3:256+(task==2?8:0),false,task==2?(marker_hints_t){9900,2500,7450,5000}:(marker_hints_t){0}));
 int io_lock=0;
'''+extract('    ir_reply_t rx={0};\n    (void)unused;','    int64_t previous = esp_timer_get_time();').replace('(void)unused;','')+r'''
 int64_t now=200000;int64_t lost_at=0,brake_until=0,ir_preview_until=0;
 int us,yaw;int tick=0;
 while(scanf("%d%d%d%d%d%d",&us,&lt,&rt,&yaw,&n,&miss)==6){
    int64_t dt=us; now+=dt;simulated_us=now;reading.us=now;reading.dps=yaw*.1f;reading.yaw_deg+=reading.dps*us*1e-6f;
    assert(n<=8 && us>0);
    for(int i=0;i<n;i++){unsigned m,age;assert(scanf("%u%u",&m,&age)==2);ts[i]=now-age;bits[i]=m;}
'''+body+r'''
    printf("%d %.1f %d %d %.4f %.4f %d %.1f %d %d %d %d %d %d %d %d %.2f %d %d %d %d %.1f %u %.3f %.3f %s\n",tick++,mission_distance,status.track,status.steer_us,left,right,brake,heading.degrees,course.mode,status.track_ai,status.track_ai_used,mission_input.map_bridge,mission.white.active,mission.crossing_gap,follower.tracked,mission.phase,follower.speed_mm_s,mission.prepan_side,mission.shot_count,mission.white.remembered,follower.patch_active,mission.white.error,(unsigned)mission_input.opposite,mission_input.opposite_deg,mission.white.rate,stop?stop:"run");
    status.duty_pct[0]=left;status.duty_pct[1]=right;
    if(stop)break;
 }
}
'''
(w/'full.c').write_text(code)
exe=w/(tag+'drive.exe')
subprocess.run(['gcc','-I'+str(w),'-I'+str(p),'-DCAR_HOST','-std=c11','-O2',w/'full.c',*[p/(i+'.c') for i in ['course','line_follow','race_nav','settings','mission','ai_track','gray_model']],'-lm','-o',exe],check=True)

sys.path.insert(0,'cloud')
from training_store import metadata,frames
packet=(w/'official.txt').read_text().strip()
def drive(data,name,speed=100):
 outs=[]
 for task in [1,2]:
  f=w/f'{tag}-{name}-{task}.txt'
  f.write_bytes(subprocess.check_output([exe,packet,str(task),str(speed)],input=data.encode()))
  outs.append(np.loadtxt(f,usecols=range(21),ndmin=2))
 a,b=outs;l=min(len(a),len(b));a=a[:l];b=b[:l]
 diff=np.nonzero(np.any(a[:,3:7]!=b[:,3:7],axis=1))[0]
 print(name,l,'divergences',len(diff),'first mm',b[diff[0],1] if len(diff) else '-','bridges',int(b[:,11].sum()),'brakes',int(a[:,6].sum()),int(b[:,6].sum()),'arm',int((b[:,17]!=0).sum()),'shots',int(b[-1,18]))
 return a,b
for ver in [44]:
 with zipfile.ZipFile(Path('../1.6.45-g2/model45')/f'runs{ver}.zip') as z:
  for f in sorted(z.namelist()):
   if not f.endswith('.bin'):continue
   m=metadata(z.read(f[:-4]+'.header'))
   if m['request']!=100 or m['options']&64:continue
   rows=list(frames(z.read(f)));data=[]
   for i,r in enumerate(rows):
    if r.mm>=9650:break
    args=[5000 if not i else r.us-rows[i-1].us,r.left_ticks-rows[0].left_ticks,r.right_ticks-rows[0].right_ticks,r.yaw10,r.n,r.miss]
    for j in range(r.n):args.extend([r.raw[j],max(0,r.age_us+10*sum(r.delta10[j+1:r.n]))])
    data.append(' '.join(map(str,args)))
   drive('\n'.join(data),'hist'+str(m['serial']))
def track(mode,yaw_bias=0,sign=1):
 rows=[];lt=rt=0
 for i in range(1930):
  x=i*5;pos=x+250;turn=0
  for start,end in [(1200,2500),(3000,4250),(6200,7400),(8000,9200)]:
   if start<=pos<end:turn=90000/(end-start)
  turn*=sign
  if 3300<=pos<4200:turn+=yaw_bias/0.9
  mask=24
  if mode!='plain':
   if 2750<=pos<2775 or 7475<=pos<7500 or 7945<=pos<7970:mask=255
   if 5025<=pos<5470 or 7500<=pos<7945:mask=0
  if mode=='blink' and any(d<=pos<d+15 for d in [1550,3250,6450,8380]):mask=0
  if mode=='sustained' and pos>=1650:mask=0
  if mode in ('edge','sustained') and any(d<=pos<d+100 for d in [1550,3250,6450,8380]):
   mask=[48,96,192,128,128,0,0,0,0,0,0,0,0,0,0,0,128,64,48,24][(pos%100-50)//5%20]
  rows.append(' '.join(map(str,[5000,round(lt),round(rt),round(turn*10),5,0]+sum(([mask,4000-j*1000] for j in range(5)),[]))))
  lt+=7.575*(5+turn*2.705*.0025);rt+=7.575*(5-turn*2.705*.0025)
 return '\n'.join(rows)
for mode in ('plain','patch','blink','edge','sustained'):
 a,b=drive(track(mode),mode)

def read_case(name,task):
 return np.loadtxt(w/f'{tag}-{name}-{task}.txt',usecols=range(25),ndmin=2)
if tag=='test':
 for name in ['hist10','hist11','plain','patch','blink','edge']:
  a,b=read_case(name,1),read_case(name,2)
  assert len(a)==len(b) and len(a)>=1930 and np.isfinite(b).all()
  assert not b[3:,6].any(),name
  assert not b[b[:,1]<2250,11].any()
  if name.startswith('hist') or name=='plain':
   # The marker windows deliberately use conventional gyro control.
   # Verify all outputs from launch through the first bend, then every
   # input between the windows after the 105 ms history is replenished.
   x=b[:,1]
   ordinary=(x<2364)|((x>3000)&(x<4469))|((x>5900)&(x<7110))|(x>8300)
   assert np.array_equal(a[ordinary,3:7],b[ordinary,3:7]) and b[-1,18]==0,name
   assert not b[:,8].any() and not b[:,11].any()
   assert not b[x<800,17].any()
   print('PASS identical unmarked outputs',name,ordinary.sum(),'of',len(x))
  else:
   assert (a[:500,3:7]==b[:500,3:7]).all()
   assert b[-1,18]==2 and b[958,19] and not b[960:1040,9].any()
   assert not b[1445:1547,9].any()
   assert not b[:,8].any()
   assert (b[1445:1546,4:6].max(axis=1)>98).all()
 b=read_case('sustained',2)
 assert b[-1,15]==8 and b[-1,6]==1 and b[-1,1]<1790
 abort_mm=b[-1,1]
 for speed in [50,80,90,100]:
  for sign in [-1,1]:
   mode='offset'+str(speed)+'_'+str(sign)
   a,b=drive(track('patch',sign*6,sign),mode,speed)
   assert len(b)==1930 and not b[:,8].any() and not b[3:,6].any()
   assert b[-1,18]==2 and b[955,19] and (b[955,3]-1780)*sign<0,(speed,sign,b[955])
   assert not b[:190,17].any() and b[495,17]==-1 and b[1438,17]==1
   assert b[500,18]==0 and b[502,18]==1 and b[1449,18]==1 and b[1450,18]==2
 print('PASS matching ordinary steering/wheels, all loss frames, no false blank, no map, 2 shots, C memory, sustained loss abort at',abort_mm)

