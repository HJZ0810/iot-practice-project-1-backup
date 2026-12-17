import tempfile,subprocess,zipfile,sys
import numpy as np
from pathlib import Path
root=Path.cwd()
sys.path.insert(0,str(root/'cloud'))
from training_store import frames,metadata
w=Path(sys.argv[1])
with tempfile.TemporaryDirectory() as td:
 d=Path(td)
 (d/'freertos').mkdir()
 (d/'freertos/FreeRTOS.h').write_text("typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(lock) ((void)(lock))\n#define portEXIT_CRITICAL(lock) ((void)(lock))\n")
 s=(root/'main/app_main.c').read_text(encoding='utf8').split('} else if (free_run) {')[1].split('white_exit_control(')[0]
 (d/'visible.inc').write_text(s,encoding='utf8')
 subprocess.run(['gcc','-DCAR_HOST','-std=c11','-O2','-I'+td,'-Imain','-Wall','-Wextra','-Werror','tests/gap47.c',*['main/'+x+'.c'for x in ['mission','course','race_nav','settings','line_follow','ai_track','gray_model']],'-lm','-o',d/'sim.exe'],check=True)
 data=[];runs=0
 with zipfile.ZipFile(sys.argv[2]) as z:
  for f in z.namelist():
   if not f.endswith('.bin'):continue
   m=metadata(z.read(f[:-4]+'.header'))
   if m['request']!=70:continue
   runs+=1
   for i,r in enumerate(frames(z.read(f))):
    delta=0 if not i else round(1e6*((r.left_ticks-prev.left_ticks)/m['params']['left_ticks_per_m']-(r.right_ticks-prev.right_ticks)/m['params']['right_ticks_per_m']))
    args=[int(i==0),5000 if not i else r.us-prev.us,r.age_us,r.n,r.miss,r.track,r.speed,delta,r.yaw10]
    for j in range(r.n):args.extend([r.raw[j],max(0,r.us-r.age_us-10*sum(r.delta10[j+1:r.n]))])
    data.append(' '.join(map(str,args)));prev=r
 print(runs,'runs',len(data),'ticks',flush=True)
 subprocess.run([d/'sim.exe',(w/'packet.txt').read_text().strip(),w/'gap.csv'],input='\n'.join(data),check=True,text=True)
 a=np.loadtxt(w/'gap.csv',delimiter=',')
 for k in [0,7700,2750,5250,6900,7400,7500,7900,8000,50]:
  b=a[a[:,0]==k] if k else a
  print(k,len(b),'mean/p95/max mm',*[np.round(f(b[:,-2:],axis=0),1)for f in (np.mean,lambda x,axis:np.percentile(x,95,axis=axis),np.max)],'over 40 mm',(b[:,-2:]>40).sum(0))
 print('worst',a[np.argmax(a[:,-1])])
 assert len(a)==8748 and np.isfinite(a).all()
 assert np.percentile(a[:,-1],95)<40 and np.mean(a[:,-1])<.4*np.mean(a[:,-2])
 assert np.max(a[np.isin(a[:,0],[2750,5250,7700]),-1])<30
 assert np.max(a[(a[:,3]==0)&(a[:,4]==445),-1])<30
 for c in np.unique(a[:,0]):
  sub=a[a[:,0]==c]
  assert sub[:,-1].mean()<=sub[:,-2].mean()
 print("PASS stress comparison, all nine zones and confirmed entry geometry")

