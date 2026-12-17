from tune61 import *
cases={}
for a,b in ((2,13),(3,13),(4,13),(5,13),(2,15)):
 r=np.array([play(80,a,b,30,v)['at'] for v in (1.18,1.25,1.35,1.40)])
 cases[a,b]=r
 assert ((0<=r)&(r<=17)).all()
 delta=r-cases[2,13]
 i=int(b!=13)
 assert np.allclose(delta[:,1-i::2],0)
 active=delta[:,i::2]
 assert active.min()>=0
 print(a,b,'cm, first',r[:,::2].min(),r[:,::2].max(),'third',r[:,1::2].min(),r[:,1::2].max(),'shift',active.min().round(2),active.mean().round(2),active.max().round(2))
print('PASS independent first and third bend settings, 80 simulated submissions, B-C-A')
