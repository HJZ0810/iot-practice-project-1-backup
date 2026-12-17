from pathlib import Path
import subprocess as sp,sys,numpy as np
v=Path(sys.argv[1])
cases={'new12':[(201,206)],'new480':[(561,565),(673,678),(793,797)]}
trial=Path('simulator36.c').read_text().replace('o.tail_active);','(int)roundf(1000*f.catch_s));')
Path('measure37.c').write_text(trial)
for ms in [190,160,130]:
 src=(v/'main/line_follow.c').read_text()
 assert src.count('straight_duty>50 ? 0.190f : 0.145f')==1
 Path('study37.c').write_text(src.replace('straight_duty>50 ? 0.190f : 0.145f',f'straight_duty>50 ? 0.{ms}f : 0.145f'))
 sp.run(['gcc','-std=c11','-DNEW','-O2','-DCAR_HOST','-Istub','-I'+str(v/'tests'),'-I'+str(v/'main'),'measure37.c','study37.c',str(v/'main/settings.c'),str(v/'main/mission.c'),'-lm','-o','study37.exe'],check=True)
 for name,ranges in cases.items():
  with open(name+'.txt','rb') as f:
   a=np.loadtxt(sp.run(['study37.exe','560','30','1'],stdin=f,stdout=sp.PIPE,check=True).stdout.splitlines())
  assert not np.any(a[:,8])
  for first,second in ranges:
   w=a[(a[:,0]>=first)&(a[:,0]<second)&(a[:,2]>0)&(a[:,7]==0)]
   q=w[-16:]
   print(ms,first,len(w)*5,int(w[0,9]),round(q[:,4].mean(),3),round(100*q[:,5].mean(),2),round(100*q[:,5].max(),2))
