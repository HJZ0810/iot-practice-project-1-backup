import numpy as np,subprocess as sp,sys
from pathlib import Path
for tag,path in zip(['dec14','dec17'],sys.argv[1:]):
 v=Path(path)
 old=tag=='dec14'
 cmd=['gcc','-std=c11','-O2','-DCAR_HOST','-Istub','-I'+str(v/'tests'),'-I'+str(v/'main'),'simulator36.c',*[str(v/'main'/f)for f in ['line_follow.c','settings.c','mission.c']],'-lm','-o',tag+'.exe']
 sp.run(cmd+([str(v/'main/course.c')] if old else ['-DNEW']),check=True)
 for name in ['new12','new480','run14','run2674']:
  for r,d,m in ([(450,26,0),(450,26,1)] if old else [(560,30,1),(560,30,0),(450,30,1),(560,26,1),(450,26,1),(500,28,1)]):
   with open(name+'.txt','rb') as f:
    a=np.loadtxt(sp.run([tag+'.exe',str(r),str(d),str(m)],stdin=f,stdout=sp.PIPE,check=True).stdout.splitlines())
   center=np.isin(a[:,2],[12,28,24,56,48,8,16]) & (abs(a[:,3])<25) & (np.loadtxt(name+'.txt')[:,2]>800)
   # Include only adjacent tracking samples
   valid=~a[:,7].astype(bool)&(a[:,2]>0)
   variation=np.abs(np.diff(a[:,4:6],axis=0))
   def delta(q):return variation[q[1:]&q[:-1]].sum(axis=0)
   print(tag,name,r,d,m,*np.round([*delta(valid),*delta(valid&center),np.mean(a[valid,6]),np.sum(a[:,9])*.005,np.sum(a[:,8])],3))
