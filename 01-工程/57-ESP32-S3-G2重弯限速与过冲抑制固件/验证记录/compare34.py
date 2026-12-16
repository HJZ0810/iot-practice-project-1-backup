from pathlib import Path
import sys,numpy as np,subprocess
names=['run1771','run2069','run1077','run71','classic33','video32','fast32','trace31']
for path in sys.argv[1:]:
 v=Path(path);tag=v.name[4:6]
 exe=Path.cwd()/f'rep34_{tag}.exe'
 subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST','-DNEW32','-I','stub','-I',str(v/'tests'),'-I',str(v/'main'),'replay34.c',*[str(v/'main'/f) for f in ['line_follow.c','mission.c','settings.c','race_nav.c']],'-lm','-o',str(exe)],check=True)
 for name in names:
  req=96 if name=='run1077' else 100
  with open(name+'.txt','rb') as inp, open(f'{name}_r{tag}.out','wb') as out:subprocess.run([exe,str(req)],stdin=inp,stdout=out,check=True)
  a=np.loadtxt(f'{name}_r{tag}.out')
  assert len(a)==len(np.loadtxt(name+'.txt')) and np.isfinite(a).all() and not a[:,8].any() and max(a[:,6])<=req+.001
def metrics(a):
 q=(a[:,7]>0)&(abs(a[:,3])>=90)&(a[:,2]==0)
 t=np.sum(np.maximum(0,np.sign(a[:,3:4])*a[:,4:6])[q])*.005
 return [round(float(x),4) for x in (t,np.abs(np.diff(a[:,4:6],axis=0)).sum(),a[:,6].mean(),a[:,6].max())]
for name in names:
 a,b=[np.loadtxt(f'{name}_r{v}.out')for v in [33,34]]
 print(name,metrics(a),metrics(b),'change',round((metrics(b)[0]/metrics(a)[0]-1)*100,1) if metrics(a)[0] else None)
 if name in ['run1771','run2069']:
  for l,h in ([(1914,1938),(1972,1993)] if name=='run1771' else [(2097,2121),(2217,2228)]):
   q=(a[:,0]>=l)&(a[:,0]<=h)
   print(l,h,metrics(a[q]),metrics(b[q]))
