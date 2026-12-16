import numpy as np
for v in [32,33]:
 a=np.loadtxt('classic33_v%d.out'%v)
 print(v)
 for lo,hi in [(742,745),(855,859),(926,929),(742,929),(826,834)]:
  x=a[(a[:,0]>=lo)&(a[:,0]<=hi)]
  print(lo,hi,'motion',round(np.abs(np.diff(x[:,4:6],axis=0)).sum(),3),'min steering',x[:,4].min(),'mean pwm',round(x[:,6].mean(),2))
 print('timings rejoin')
 for lo,hi in [(749,765),(770,790),(799,821),(863,887),(907,927)]:
  x=a[(a[:,0]>=lo)&(a[:,0]<=hi)]
  print(lo, '95%', np.nonzero(x[:,6]>=95)[0][:1]*5, 'ms')
