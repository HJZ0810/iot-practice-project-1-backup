from pathlib import Path
import sys
sys.path.insert(0,str(Path(sys.argv[1])/'model45'))
from screen import *
for d in batch(Path(__file__).parent/'runs45.zip'):
 outer=np.maximum(d.left,d.right);inner=np.minimum(d.left,d.right)
 print('run',d.k,'throttle ceiling',np.unique(d.limit,return_counts=True))
 for l,h in [(0,60),(60,70),(70,80),(80,90),(90,99),(99,101)]:
  m=(outer>=l)&(outer<h)
  print(l,h,round(d.dt[m].sum()),round(d.dt[m&d.loss].sum()),round(d.dt[m&((d.flags&32)>0)].sum()))
 print('first 95%', d.t[np.where(outer>=95)[0][0]],'first 1m/s',d.t[np.where(d.speed>=1000)[0][0]])
 print('windows outer<90')
 for i,j in groups(outer<90):
  if j-i<3:continue
  print(round(d.t[i]),round(d.t[j-1]),int(d.mm[i]%9900),int(d.mm[j-1]%9900),'min outer/inner',min(outer[i:j]),min(inner[i:j]),'loss',round(d.dt[i:j][d.loss[i:j]].sum()),'min v',min(d.speed[i:j]))
 print('ms dist v outer inner yaw line loss rejoin')
 for i in range(0,len(d.t),15):
  if d.t[i]>800 and outer[i]>=96:continue
  print(round(d.t[i]),int(d.mm[i]),int(d.speed[i]),outer[i],inner[i],round(d.y[i]),hex(d.line[i]),int(d.loss[i]),int(bool(d.flags[i]&32)))
