"""Replay causal smoothing. No samples past t go into the smoother."""
from train import *
from contextlib import redirect_stdout
import io
def get():
 with redirect_stdout(io.StringIO()):
  return prepare(),prepare(True)
def stream_pred(model,d,alpha):
 pred=predict(model,d)
 pairs=np.diff(d['idx'])==1
 for i in range(1,len(pred)):
  if pairs[i-1]:
   pred[i,:2]=pred[i-1,:2]+alpha*(pred[i,:2]-pred[i-1,:2])
 return pred
def evaluate(model,parts,ds,live,alpha,tail=False):
 d=cat(ds,parts)
 p=np.concatenate([stream_pred(model,live[k],alpha)[np.searchsorted(live[k]['idx'],ds[k]['idx'])] for k in parts])
 if tail:p=p[d['tail']];d=take(d,d['tail'])
 y=d['y'];hold=d['b']
 valid=(np.diff(d['idx'])==1)&(np.diff(d['serial'])==0)&(np.diff(d['t'])>0)
 def tv(a):return np.mean(abs(np.diff(a[:,:2],axis=0)[valid])*100,axis=0)
 def calc(mask):
  if not mask.any():return {}
  base=mae(take(d,mask),hold[mask]);err=mae(take(d,mask),p[mask])
  return dict(n=int(mask.sum()),hold=base.tolist(),mae=err.tolist(),gain_pct=(100*(1-err/base)).tolist())
 r=calc(np.ones(len(p),bool))
 r.update(tv_hold=tv(hold).tolist(),tv_preview=tv(p).tolist(),tv_target=tv(y).tolist(),
          straight=calc((abs(hold[:,2])<12)&(abs(hold[:,0])<.15)),
          bend=calc(abs(hold[:,2])>=45),
          p95=np.percentile(abs(p-y)*[100,100,1,1],95,axis=0).tolist())
 return r
if __name__=='__main__':
 ds,live=get()
 off=load('off');on=load('on')
 for k in ds:
  assert np.isin(ds[k]['idx'],live[k]['idx']).all()
 grid=[]
 for alpha in [.1,.15,.2,.25,.3,.35,.4,.45,.5,.6,.75,1.]:
  r=evaluate(off,DEV,ds,live,alpha)
  ratio=np.array(r['tv_preview'])/r['tv_hold']
  error=np.mean(np.array(r['mae'][:2])/r['hold'][:2])
  grid.append([alpha,error,*ratio])
  print(np.round(grid[-1],3))
 alpha=min([row for row in grid if max(row[2:])<=.97],key=lambda row:row[1])[0]
 print('selected',alpha)
 res={}
 for name,ids,model in [('off30',[5],off),('off80',[11],off),('off100',[13,14],off),('off100_13',[13],off),('off100_14',[14],off),('on_transfer_last',[162],off),('on_last',[162],on),('on_active',[162],on),('on_active_transfer',[162],off)]:
  r=evaluate(model,ids,ds,live,alpha,'active' in name)
  res[name]=r
  print(name,r['n'],np.round(r['mae'],3),np.round(r['gain_pct'],1),np.round(100*(1-np.array(r['tv_preview'])/r['tv_hold']),1))
 write('smoothed.json',dict(dev=grid,alpha=alpha,results=res))

