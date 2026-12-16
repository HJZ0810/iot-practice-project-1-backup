from pathlib import Path
import sys,numpy as np,subprocess
names=['run14','run230','run1482','run2674','run1771','run2069','run1077','run71','classic33','video32','fast32','trace31']
for path in sys.argv[1:]:
 v=Path(path);tag=v.name[4:6]
 exe=Path.cwd()/f'rep35_{tag}.exe'
 subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST','-DNEW32','-I','stub','-I',str(v/'tests'),'-I',str(v/'main'),*(['-DFREE35'] if tag=='35' else []),'replay35.c',*[str(v/'main'/f) for f in ['line_follow.c','mission.c','settings.c','race_nav.c']],'-lm','-o',str(exe)],check=True)
 for name in names:
  req=96 if name=='run1077' else 100
  with open(name+'.txt','rb') as inp, open(f'{name}_r{tag}.out','wb') as out:subprocess.run([exe,str(req)],stdin=inp,stdout=out,check=True)
  a=np.loadtxt(f'{name}_r{tag}.out')
  assert len(a)==len(np.loadtxt(name+'.txt')) and np.isfinite(a).all() and not a[:,8].any() and max(a[:,6])<=req+.001
def metrics(x,q):
 d=np.abs(np.diff(x[:,4:6],axis=0))
 return d[q[1:]&q[:-1]].sum(axis=0)
for name in names:
 a,b=[np.loadtxt(f'{name}_r{v}.out')for v in [34,35]]
 def row(q):
  x,y=[metrics(t,q) for t in (a,b)]
  return ' '.join(f'{v:.3f}' for v in (*x,*y,100*(y.sum()/x.sum()-1),*[t[q,6].mean() for t in (a,b)]))
 print(name,row(a[:,0]>=0))
 if name in ('run2674','run14'):
  print('center',row(np.isin(a[:,2],[12,24,28,56,48,8,16])&(abs(a[:,3])<25)&(a[:,6]>85)))
  if name=='run2674':
   for l,h in [(2810,2822),(3022,3035),(3059,3069)]:
    print(l,row((a[:,0]>=l)&(a[:,0]<=h)))
