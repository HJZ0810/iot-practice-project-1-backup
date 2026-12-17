from dataset import *
def forward(x,p):
 w,b,u,c,v,d=p
 h=np.maximum(x@w+b,0)
 g=np.maximum(h@u+c,0)
 return h,g,g@v+d
def predict(model,ds):
 p,blend=model
 return ds['b']+forward(ds['x'][:,:len(p[0])],p)[2]*RES*blend
def fit(ds,dim,epochs,pre=None,seed=4217,post=False):
 rng=np.random.default_rng(seed)
 x=ds['x'][:,:dim].astype('f')
 y=((ds['y']-ds['b'])/RES).astype('f')
 def init(a,b):return [(rng.standard_normal((a,b))*(2/a)**.5).astype('f'),np.zeros(b,'f')]
 if pre is None:
  p=init(dim,32)+init(32,16)+init(16,4)
  p[-2]*=.1
 else:p=[z.copy()for z in pre]
 mm=[np.zeros_like(z) for z in p];vv=[z.copy()for z in mm]
 prob=np.zeros(len(x))
 for s in np.unique(ds['request']):
  ix=ds['request']==s
  prob[ix]=(3 if s==100 else 2 if s==80 else 1)/ix.sum()
 if pre is not None:
  prob*=np.where(np.isin(ds['serial'],[16,103,107,108]),5,1)*np.where(ds['tail'],2,1)
 if post:
  # Extra emphasis on clean high-rate unwinding and differential accuracy.
  yaw=ds['b'][:,2];st=ds['b'][:,0]
  returning=(abs(yaw)>42)&((st*yaw<0)|(abs(ds['y'][:,0])+.035<abs(st)))
  prob*=1+1.6*returning+.7*(ds['request']==90)
 prob/=prob.sum()
 it=0
 for epoch in range(epochs):
  lr=(.003 if pre is None else .00065)*(.25+.75*(1-epoch/epochs))
  if post:lr*=.40
  for ids in rng.choice(len(x),size=(120 if pre is None else 40,256),p=prob):
   it+=1
   a=x[ids];h,g,dy=forward(a,p)
   # Huber gradient with smaller weight on speed forecast.
   dz=np.clip(dy-y[ids],-1,1)*np.array([1,1.4,.65,.52] if post else [1,1,.55,.3],dtype='f')/len(ids)
   dg=(dz@p[4].T)*(g>0);dh=(dg@p[2].T)*(h>0)
   grads=(a.T@dh,dh.sum(0),h.T@dg,dg.sum(0),g.T@dz,dz.sum(0))
   for w,m,v,grad in zip(p,mm,vv,grads):
    m*=.9;m+=.1*grad
    v*=.999;v+=.001*grad**2
    w-=lr*((m/(1-.9**it))/(np.sqrt(v/(1-.999**it))+1e-7)+.0001*w)
  if epoch+1 in [5,10,20,30,45,60,epochs]:
   yield epoch+1,[w.copy() for w in p]
def mae(d,pred):
 return np.mean(np.abs((pred-d['y'])*[100,100,1,1]),axis=0)
def select(p,dev):
 # Tune a constant blend on development data only. Always include zero.
 vals=np.arange(0,1.01,.125)
 err=np.array([mae(dev,predict((p,w),dev)) for w in vals])
 blend=vals[np.argmin(err,axis=0)]
 return float(np.mean((err.min(axis=0)/err[0])[:3])),blend
def assess(d,model):
 base=mae(d,d['b']);pred=predict(model,d)
 err=mae(d,pred)
 valid=(np.diff(d['t'])>0)&(np.diff(d['t'])<=10000)&(np.diff(d['serial'])==0)
 def tv(y):return np.mean(abs(np.diff(y,axis=0)[valid,:2])*100,axis=0).tolist() if valid.any()else []
 return dict(samples=len(d['y']),hold=base.tolist(),preview=err.tolist(),gain_pct=(100*(1-err/base)).tolist(),p95=np.percentile(abs(pred-d['y'])*[100,100,1,1],95,axis=0).tolist(),variation=[tv(d['b']),tv(pred),tv(d['y'])])
def save(name,model):
 p,blend=model
 np.savez(name,**{k:v for k,v in zip('wbucvd',p)},blend=blend.astype('f'))
def load(name):
 z=np.load(name+'.npz')
 return ([z[k]for k in 'wbucvd'],z['blend'])
def take(d,mask):return {k:v[mask]for k,v in d.items()}
if __name__=='__main__':
 data=prepare()
 train=cat(data,FIT);dev=cat(data,DEV)
 grid=[];best=None
 for dim in [36,48]:
  for e,p in fit(train,dim,60):
   score,blend=select(p,dev);grid.append([dim,e,score,blend.tolist()])
   print('off',grid[-1],flush=True)
   if best is None or score<best[0]:best=score,e,(p,blend)
 off=best[-1]
 save('off',off)
 # Split first two laps internally for choosing adaptation duration. Later refit on both.
 first=data[161];a=take(first,first['t']<11094000-70000);b=take(first,first['t']>=11094000+120000)
 dim=len(off[0][0])
 score,blend=select(off[0],b)
 chosen=(score,0,blend)
 grid.append(['on',0,score,blend.tolist()])
 d=cat({0:train,1:a},[0,1])
 for e,p in fit(d,dim,30,off[0]):
  score,blend=select(p,b);grid.append(['on',e,score,blend.tolist()])
  print('on',grid[-1],flush=True)
  if score<chosen[0]:chosen=score,e,blend
 # Keep common training schedule after model selection
 _,e,blend=chosen
 tuned=off[0]
 if e:
  d=cat({0:train,1:first},[0,1])
  for it,p in fit(d,dim,30,off[0]):
   if it==e:tuned=p;break
 on=(tuned,blend);save('on',on)
 write('selection.json',dict(off_dim=dim,off_epoch=best[1],on_epoch=e,grid=grid))
 results={}
 for label,ds,model in [('off30',data[5],off),('off80',data[11],off),('off100',cat(data,[13,14]),off),('off100_13',data[13],off),('off100_14',data[14],off),('on_transfer_all',cat(data,[161,162]),off),('on_transfer_last',data[162],off),('on_last',data[162],on),('on_active',take(data[162],data[162]['tail']),on),('on_active_transfer',take(data[162],data[162]['tail']),off)]:
  r=assess(ds,model);results[label]=r
  print(label,r['samples'],np.round(r['hold'],3),np.round(r['preview'],3),np.round(r['gain_pct'],1))
 write('evaluation.json',results)


