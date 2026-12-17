from retrain import *
# Causal predictors only. Event is line loss or pronounced reverse yaw 100..350 ms later.
def features(d):
 x=CT[d.line,0]*3.5
 t=d.t
 prev=np.searchsorted(t,t-50)
 side=np.sign(d.y)
 ok=(d.speed>740)&(abs(d.y)>=40)&(t>110)&(t<t[-1]-360)&(d.line!=0)&(d.miss==0)&((d.flags&0xa133)==3)&(CT[d.line,1]>0)
 a=np.flatnonzero(ok)[::4]
 l=np.searchsorted(t,t[a]+100);h=np.searchsorted(t,t[a]+350)
 y=np.array([np.any(d.loss[b:c]|(s*d.y[b:c]<-55)) for b,c,s in zip(l,h,side[a])])
 X=np.c_[np.ones(len(t)),(d.speed-900)/100,abs(d.y)/90,x*side/3,side*(x-x[prev])/3,side*(d.y-d.y[prev])/45]
 return X[a],y.astype(bool)
def train():
 _,_,runs=read_runs()
 def collect(ids):
  return [np.concatenate(z)for z in zip(*(features(runs[k]) for k in ids))]
 x,y=collect(fit_on)
 w=np.zeros(x.shape[1])
 for _ in range(18):
  p=1/(1+np.exp(-x@w));R=np.eye(len(w))*3;R[0,0]=0
  w-=np.linalg.solve((x.T*(p*(1-p)))@x+R,x.T@(p-y)+R@w)
 def score(ids):
  X,Y=collect(ids)
  v=X@w;neg=np.sort(v[~Y]);pos=v[Y]
  if not len(neg) or not len(pos):return {}
  auc=np.mean((np.searchsorted(neg,pos)+np.searchsorted(neg,pos,side='right'))*.5)/len(neg)
  return dict(n=len(Y),events=int(Y.sum()),auc=float(auc),recall=float(np.mean(pos>=0)),false_alarm=float(np.mean(neg>=0)))
 report=dict(weights=w.tolist(),dev=score(val_off+val_on),held100=score([14,111,112]),off=score([111]),on=score([112]))
 write('risk45.json',report);print(report)
if __name__=='__main__':train()
