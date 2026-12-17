from bench62 import trial
import numpy as np
starts=dict(spot=4950,edge=5300,outer=5300,bias=4700,pair=2570,whitebend=5800,singlebend=7520,doublebend=2640)
cases=0
for sign in (1,-1):
 for v in (1.,1.14):
  for mode,start in starts.items():
   b=trial(mode,sign,False,v)
   case=mode,sign,v
   def at(x):
    return b[np.searchsorted(b[:,1],x-.15)]
   assert b[-1,18]==2 and not b[3:-1,6].any() and not b[:,8].any(),case
   assert list(b[b[:,32]>0,32])==[2,1],case
   assert abs(b[-1,27]*v-5300)<8,case
   if mode=='spot':
    assert b[(b[:,1]>4950)&(b[:,1]<5299),30].all(),case
   elif mode=='bias':
    assert abs(at(4800)[3]-1780)<25,case
   else:
    r=at(start+26)
    assert not r[20] and not r[30] and sign*(r[3]-1780)>50,case
    assert 0<min(r[4:6]) and max(r[4:6])<=84.01,case
    if mode.endswith('bend'):
     r=at(start+70)
     assert not r[20] and sign*(r[3]-1780)>150,case
   cases+=1
print('PASS',cases,'100-duty injected exits, both steering signs, two speeds, C return, two shots, no stop')
for mode in ('edge','outer','pair','spot','bias'):
 start=starts[mode]
 for old in (True,False):
  b=trial(mode,1,old)
  row=b[round((start+30)/5)]
  print(mode,'61' if old else '62','30mm steer us',int(row[3]),'bridge',int(row[20]),'white ms',int(b[-1,27]))
