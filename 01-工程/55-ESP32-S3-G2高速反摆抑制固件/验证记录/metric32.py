import numpy as np
def metrics(a):
 q=(a[:,2]!=0)&(abs(a[:,3])>=35)
 return round(abs(np.diff(a[:,4:6],axis=0)).sum(),3),round((np.maximum(0,np.sign(a[:,3:4])*a[:,4:6])[q]).sum()*.005,5),round(a[:,6].mean(),2),int(a[:,7].sum()),a[a[:,8]>0,0][:1].tolist()
for name in ['video32','fast32','trace31']:
 for tag in ['30','31','32']:
  a=np.loadtxt(name+'_'+tag+'.out')
  print(name,tag,metrics(a))
  if name=='video32':
   for lo,hi in [(226,336),(849,860),(861,885),(890,929)]:print(lo,hi,metrics(a[(a[:,0]>=lo)&(a[:,0]<=hi)]))
