"""Replay the two actual C controllers on identical optical / odometry traces.
No closed-loop simulation: raw optical AI hints and lap memory are not regenerated.
"""
from pathlib import Path
import sys,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root.parent/'1.6.45-g2'/'model45'))
sys.path.insert(0,str(root/'cloud'))
from retrain import *
code=r"""
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "course.h"
int main(void){
 car_config_t c;settings_defaults(&c);
 PARAMS
 FILE *in=fopen("input","rb"), *out=fopen("output","wb");
 line_follower_t f={0};course_run_t course={0};
 float r[19];
 while(fread(r,sizeof(r),1,in)){
   if(r[0]){f=(line_follower_t){0};course=(course_run_t){0};}
   uint8_t raw[8];for(int j=0;j<8;j++)raw[j]=r[j+11];
   float dt=r[1];int mask=r[2],req=r[3],flags=r[4],n=r[5],lim=r[6],tail=r[7];
   bool odo=(flags&2)!=0;
   course_guidance_t g=course_tail(&course,(course_guidance_t){.speed=lim},tail,odo,dt,
        line_observe(&c,mask,0,false),f.steering,f.speed_mm_s,false);
   line_feedback_t fb={.traveled_mm=r[8],.wheel_delta_mm=r[9],.yaw_dps=r[10],
        .gyro_valid=flags&1,.odometry_valid=odo,.sprint=lim>=80,.race_patch=true,
        .unmapped_sprint=true,.entry_pulse=tail && lim>=70,.tail_split=g.split};
#if defined(NEW45) || defined(NEW46)
   fb.exit100=req==100;
#else
   (void)req;
#endif
   line_output_t o=line_follow_with_feedback(&f,&c,mask,raw,n,dt,lim,true,fb);
   float v[]={o.steering,o.steering_target,o.left_duty,o.right_duty,o.differential_target_duty,o.brake,o.recovering,o.tail_active,o.bridging,o.exhausted,0,0};
#if defined(NEW45) || defined(NEW46)
   v[10]=f.exit_gain;v[11]=f.exit_hold;
#endif
   for(int k=0;k<12;k++)assert(isfinite(v[k]));
   assert(fabsf(v[0])<=1.001 && v[2]>=0 && v[3]>=0 && v[2]<100.01 && v[3]<100.01);
   fwrite(v,sizeof(v),1,out);
 }
 fclose(in);fclose(out);return 0;
}"""
def run():
 zip45=Path(sys.argv[1]).resolve()
 _,_,runs=read_runs()
 for j,d in enumerate(sc.batch(zip45)):runs[201+j]=d
 with tempfile.TemporaryDirectory()as t:
  p=Path(t)
  with (p/'input').open('wb')as stream:
   for i,d in runs.items():
    with zipfile.ZipFile(zip45 if i>=201 else f'runs{44 if i>=100 else 42}.zip') as z:
     raw=np.array([list(a.raw)for a in frames(z.read(d.k+'.bin'))])
    l=np.diff(d.left_ticks,prepend=d.left_ticks[0])/7.575
    r=np.diff(d.right_ticks,prepend=d.right_ticks[0])/7.575
    x=np.c_[np.arange(len(l))==0,np.diff(d.us,prepend=-5000)*1e-6,d.track,d.request,d.flags,d.n,d.limit,np.full(len(l),d.tail),(l+r)*.5,l-r,d.y,raw]
    assert x.shape[1]==19
    x.astype('f').tofile(stream)
  cfg=''.join(f'c.{k}={v};'for k,v in runs[110].m['params'].items())
  (p/'replay.c').write_text(code.replace('PARAMS',cfg))
  freertos = p / "freertos" / "FreeRTOS.h"
  freertos.parent.mkdir()
  freertos.write_text(
      "typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n"
      "#define portENTER_CRITICAL(lock) ((void)(lock))\n#define portEXIT_CRITICAL(lock) ((void)(lock))\n",
      encoding="utf-8",
  )
  results=[]
  for version in (45,46):
   src=root.parent/f'1.6.{version}-g2'/'main'
   subprocess.run(['gcc','-Wall','-Werror','-O2','-std=c11','-DCAR_HOST','-I.',f'-DNEW{version}','-I',str(src),'replay.c',*[str(src/(f+'.c')) for f in ['course','line_follow','settings']],'-o','replay.exe'],cwd=p,check=True)
   subprocess.run([str(p/'replay.exe')],cwd=p,check=True)
   results.append(np.fromfile(p/'output',dtype='f').reshape(-1,12))
  start=low=0;events=[];active=0
  for i,d in runs.items():
   a,b=[r[start:start+len(d.t)] for r in results];start+=len(a)
   if d.req<=90:
    assert a.tobytes()==b.tobytes(),i
    low+=len(a);continue

   if i<201:continue
   def score(q):
    outer=np.maximum(q[:,2],q[:,3])
    view=(d.t>900)&(q[:,6]==0)&(d.line>0)
    return [round(float(d.t[np.where(outer>=95)[0][0]]),1),round(float(d.dt[view&(outer<80)].sum()),1),round(float(d.dt[view&(outer<90)].sum()),1),round(float(outer[view].mean()),2)]
   print(i,'launch to 95, visible ms <80, visible ms <90, mean',score(a),score(b))
   print('per return',[(round(float(d.t[j])),round(float(max(a[j+65,2:4])),1),round(float(max(b[j+65,2:4])),1))for k,j in sc.groups(d.loss) if j-k>20 and j+65<len(a)])
   assert score(b)[0]<score(a)[0] and score(b)[1]<score(a)[1]
  print('PASS unchanged <=90',low,'frames')
if __name__=='__main__':run()

