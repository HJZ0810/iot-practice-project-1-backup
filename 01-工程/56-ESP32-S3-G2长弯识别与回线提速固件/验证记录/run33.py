from pathlib import Path
import sys,numpy as np,subprocess
v=Path(sys.argv[1]);tag=v.name[4:6]
exe=Path.cwd()/f'rep33_{tag}.exe'
subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST','-DNEW32','-I','stub','-I',str(v/'tests'),'-I',str(v/'main'),'replay33.c',*[str(v/'main'/f) for f in ['line_follow.c','mission.c','settings.c','race_nav.c']],'-lm','-o',str(exe)],check=True)
for name in ['classic33','video32','fast32','trace31']:
 with open(name+'.txt','rb') as inp, open(f'{name}_v{tag}.out','wb') as out:subprocess.run([exe],stdin=inp,stdout=out,check=True)
 a=np.loadtxt(f'{name}_v{tag}.out')
 assert len(a)==len(np.loadtxt(name+'.txt')) and np.isfinite(a).all() and not a[:,8].any()
 print(name,tag,round(np.abs(np.diff(a[:,4:6],axis=0)).sum(),3),round(a[:,6].mean(),3),'max',a[:,6].max(),'exhausted',int(a[:,8].sum()))
 if name=='classic33':
  for seq in [738,743,744,765,794,825,826,856,857,858,902,927,928]:
   b=a[a[:,0]==seq];print(seq,' '.join('%.3f'%x for x in b[:,[4,5,9,10,11,12,13]].mean(axis=0)))
