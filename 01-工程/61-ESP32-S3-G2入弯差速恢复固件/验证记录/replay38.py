from pathlib import Path
import numpy as np,subprocess as sp,sys
names=['new12','new480','run14','run2674','run1771','run2069','classic33','trace31','fast32','video32']
for i,v in enumerate(map(Path,sys.argv[1:])):
 tag=str(i+37)
 sp.run(['gcc','-std=c11','-O2','-Wall','-Werror','-Wextra','-DCAR_HOST','-Istub','-I'+str(v/'tests'),'-I'+str(v/'main'),'replay38.c',*[str(v/'main'/x)for x in ['line_follow.c','settings.c','mission.c','course.c']],'-lm','-o','replay'+tag+'.exe']+(['-DPULSE'] if i else []),check=True)
 for name in names:
  for on in range(i+1):
   with open(name+'.txt','rb') as inp, open(f'rc{name}_{tag}_{on}.out','wb') as out:
    sp.run(['replay'+tag+'.exe',str(on)],stdin=inp,stdout=out,check=True)
def get(name):
 return [np.loadtxt(f'rc{name}_{tag}.out') for tag in ('37_0','38_0','38_1')]
for name in names:
 a,b,c=get(name)
 assert np.isfinite(c).all() and len(a)==len(b)==len(c)==len(np.loadtxt(name+'.txt'))
 assert not b[:,8].any() and np.array_equal(b[:,4],c[:,4]) and np.array_equal(b[:,6],c[:,6])
 center=np.isin(a[:,2],[12,24,28,56,48,8,16])&(abs(a[:,3])<25)&(a[:,6]>85)&(a[:,7]==0)
 def diff(x):return np.abs(np.diff(x[:,5]))[center[:-1]&center[1:]].sum()
 print(name,'centre',round(diff(a),3),round(diff(b),3),'pct',round((diff(b)/diff(a)-1)*100,1),'assist ms',5*sum(abs(c[:,8])>.01),'peak extra',round(max(abs(c[:,8])),3),'pulse count',sum(np.diff((abs(c[:,8])>.01).astype(int))>0),'throttle',round(a[:,6].mean(),3),round(b[:,6].mean(),3))
 if name in ['new12','new480']:
  print('active seq',np.unique(c[abs(c[:,8])>.01,0]).astype(int))
  for first,second in ([(201,206)] if name=='new12' else [(561,565),(673,678),(793,797)]):
   def metrics(x):
    q=x[(x[:,0]>=first)&(x[:,0]<second)&(x[:,2]>0)&(x[:,7]==0)][-16:]
    return np.round([q[:,4].mean(),100*q[:,5].mean()],3)
   print(first,metrics(a),metrics(b))
