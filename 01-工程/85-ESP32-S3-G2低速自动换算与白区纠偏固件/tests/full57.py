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
#include "patch_ai.h"
#include "exit_shot.h"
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
 int places[3]={2500,5000,7450};
 int task=atoi(argv[2]),req=atoi(argv[3]);
 settings_defaults(&saved_config);
 public_status.ready=true;public_status.track_encoders=3;
 assert(car_test_command(task==1?TEST_RACE:TEST_TARGET,0,task==1?100+req:1001+4*req,
              task==1?256+516+3:256+(task==3||task==5?0:8),false,
              task>=6?(marker_hints_t){9900,places[(task-6)/9],places[(task-6)/3%3],places[(task-6)%3]}:task==4?(marker_hints_t){9900,7450,2500,5000}:
              task==2?(marker_hints_t){9900,2500,7450,5000}:(marker_hints_t){0}));
 int io_lock=0;
'''+extract('    ir_reply_t rx={0};\n    (void)unused;','    int64_t previous = esp_timer_get_time();').replace('(void)unused;','')+r'''
 int64_t now=200000;int64_t lost_at=0,brake_until=0,ir_preview_until=0;
 int us,yaw;int tick=0;
 while(scanf("%d%d%d%d%d%d",&us,&lt,&rt,&yaw,&n,&miss)==6){
    int64_t dt=us; now+=dt;simulated_us=now;reading.us=now;reading.dps=yaw*.1f;reading.yaw_deg+=reading.dps*us*1e-6f;
    if (task==5 && tick==1500)
        assert(car_test_command(TEST_STOP,0,0,0,false,(marker_hints_t){0}));
    assert(n<=8 && us>0);
    for(int i=0;i<n;i++){unsigned m,age;assert(scanf("%u%u",&m,&age)==2);ts[i]=now-age;bits[i]=m;}
'''+body+r'''
    printf("%d %.1f %d %d %.4f %.4f %d %.1f %d %d %d %d %d %d %d %d %.2f %d %d %d %d %.1f %u %.3f %.3f %u %u %u %u %u %u %u %s\n",tick++,mission_distance,status.track,status.steer_us,left,right,brake,heading.degrees,course.mode,status.track_ai,status.track_ai_used,mission_input.map_bridge,mission.white.active,mission.crossing_gap,follower.tracked,mission.phase,follower.speed_mm_s,mission.prepan_side,mission.shot_count,mission.white.remembered,follower.patch_active,mission.white.error,(unsigned)mission_input.opposite,mission_input.opposite_deg,mission.white.rate,status.splits[0],status.splits[1],status.splits[2],status.lap_ms[0],mission_input.ai_event,mission_input.ai_hold,status.b_verified,stop?stop:"run");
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
 return np.loadtxt(w/f'{tag}-{name}-{task}.txt',usecols=range(32),ndmin=2)

if tag=='test':
 for speed in [50,80,90,100]:
  for sign in [-1,1]:
   drive(track('patch',sign*6,sign),'offset'+str(speed)+'_'+str(sign),speed)
 for name in ['hist10','hist11','plain','patch','blink','edge','sustained']+['offset'+str(j)+'_'+str(k) for j in (50,80,90,100) for k in (-1,1)]:
  a,b=read_case(name,1),read_case(name,2)
  assert not b[:,8].any() and not b[:,11].any() and np.isfinite(b).all()
  if name=='sustained':
   assert len(b)==1930 and len(a)<len(b) and b[341,4]>0 and not b[3:,6].any()
   assert np.array_equal(a[:-1,3:7],b[:len(a)-1,3:7])
   print('PASS sustained search',len(b),'ticks, no loss latch, duty',b[-1,4:6])
   continue
  assert len(a)==len(b) and len(b)>=1930 and not b[3:,6].any(),name
  if name in ('hist10','hist11','plain'):
   assert np.array_equal(a[:,3:7],b[:,3:7]) and np.array_equal(a[:,9:11],b[:,9:11]),name
   assert b[-1,18]==0 and not b[:,30].any()
  else:
   first=np.nonzero(b[:,30])[0][0]
   assert np.array_equal(a[:first,3:7],b[:first,3:7])
  if name not in ('plain','hist10','hist11'):
   assert b[-1,18]==2 and b[495,17]==-1 and b[1438,17]==1,name
   assert b[505,18]==1 and b[1450,18]==2 and b[955,20] and b[-1,27]==5220,name
 print('PASS history steering, wheels, brake, AI, patches, no map')

 def run_extra(t,data):
  text=subprocess.check_output([exe,packet,str(t),'100'],input=data.encode()).decode().splitlines()
  return np.loadtxt(text,usecols=range(32)),text[-1].split()[-1]
 patch=track('patch')
 ref=read_case('patch',1)
 unmarked,_=run_extra(3,patch)
 assert unmarked[-1,18]==2 and unmarked[-1,27]==5220 and not unmarked[:,8].any()
 def swap(row):
  x=row.split()
  pos=round(int(x[1])/7.575+int(x[2])/7.575)/2+250
  mask=255 if (2524<=pos<2549 or 2970<=pos<2995 or 7700<=pos<7725) else 0 if (2549<=pos<2970 or 5025<=pos<5470) else 24
  for i in range(6,len(x),2):x[i]=str(mask)
  return ' '.join(x)
 swapped='\n'.join(map(swap,patch.splitlines()))
 r,_=run_extra(1,swapped)
 b,_=run_extra(4,swapped)
 assert not b[3:,6].any() and b[-1,18]==2 and b[400,17]==1 and b[1400,17]==-1
 stop,reason=run_extra(5,track('sustained'))
 assert len(stop)==1501 and reason=='stopped' and stop[-2,4]>0 and not stop[-1,4:6].any()
 back,reason=run_extra(3,'\n'.join(track('sustained').splitlines()[:1500]+track('plain').splitlines()[1500:]))
 assert len(back)==1930 and reason=='run' and back[-1,14] and back[-1,4]>0
 print('PASS swapped A/B, no hints, manual stop during >5 s loss, re-acquisition')

 import itertools
 def scenario(kinds,v,white,sign,gap,noise,offset):
  data=[];l=r=0;end=int(10200/(5*v));last=0
  for tick in range(end):
   mm=tick*5*v
   yaw=0;mask=24
   for x in (925,2920,5950,7870):
    if x<=mm<x+1210:yaw=sign*90000*v/1210
   for kind,mid in zip(kinds,[2500,5000,7450]):
    x=mm-mid
    if kind=='A' and 0<=x<24:mask=255
    if kind=='B':
     if -gap/2-24<=x<-gap/2 or gap/2<=x<gap/2+24:mask=255
     if -gap/2<=x<gap/2:mask=0
    if kind=='C' and -white/2<=x<white/2:
     mask=0
     if noise and -60<=x<-60+v*15:mask=128 if sign>0 else 1
     if noise and 70<=x<70+v*15:mask=24
   data.append(' '.join(map(str,[5000,round(l),round(r),round(yaw*10),5,0]+sum(([mask,4000-j*1000] for j in range(5)),[]))))
   l+=7.575*(5*v+yaw*2.705*.0025);r+=7.575*(5*v-yaw*2.705*.0025)
  return '\n'.join(data)
 cases=0
 for perm in itertools.permutations('ABC'):
  task=6+9*perm.index('A')+3*perm.index('B')+perm.index('C')
  for speed,v in [(50,.55),(80,.87),(90,1.02),(100,1.14)]:
   for sign in [-1,1]:
    for length,gap in [(540,75),(600,140),(680,445)]:
     data=scenario(perm,v,length,sign,gap,True,0)
     out=subprocess.check_output([exe,packet,str(task),str(speed)],input=data.encode()).decode().splitlines()
     b=np.loadtxt(out,usecols=range(32))
     ids=np.flatnonzero(b[:,29]); shots=np.flatnonzero(np.diff(b[:,18],prepend=0)>0)
     case=(''.join(perm),speed,sign,length,gap)
     assert len(ids)==2 and np.array_equal(ids,shots) and b[-1,18]==2 and b[-1,31],(case,ids,shots,b[-1])
     assert (b[ids,29]==[1 if i=='A' else 2 for i in perm if i!='C']).all(),case
     c=[2500,5000,7450][perm.index('C')]
     assert abs(b[-1,27]*v-(c+length/2))<9 and abs(b[-1,28]*v-9900)<9,(case,b[-1,25:29])
     assert not b[3:-1,6].any() and not b[:,8].any(),case
     assert all(b[-1,24+int(b[i,29])]==i*5 for i in ids),case
     # At the side position a 680 mm gap starts 50 mm before turn exit.
     # Keep task-one bridging until gyro settles. Check the full crossing.
     k=np.abs(b[:,1]-c)<length/2-1
     entry=max(c-length/2,7160 if c==7450 else 0)
     assert np.all(b[k,20]) and np.all(b[k & (b[:,1]>=entry+6),30]),case
     assert np.max(np.abs(b[k,3]-1780))<150,(case,b[k,3].min(),b[k,3].max())
     if case==("BCA",100,1,600,140): (w/"example.txt").write_text("\n".join(out))
     cases+=1
 print('PASS',cases,'runs: 6 orders, 4 duty/speed pairs, 2 directions, C 540/600/680 mm, B gap 75/140/445 mm, noise')
 print('PASS first IR same tick as AI decision; C return, finish and shot times checked')
