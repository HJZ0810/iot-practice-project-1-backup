from retrain import *
def tune():
 ds,live,_=read_runs()
 result={}
 for name,tr,dev in [('off',fit_off,val_off),('on',fit_on,val_on)]:
  initial=load('first_'+name)
  val=cat(ds,dev)
  def grade(m):
   # Score entire validation starts equally, with extra weight on the 100% exit.
   rows=[]
   for i in dev:
    d=ds[i];idx=live[i]['idx']
    y=stream_pred(m,live[i],.4)[np.searchsorted(idx,d['idx'])]
    err=np.abs(y-d['y'])/RES
    u=(abs(d['b'][:,2])>42)&(d['b'][:,0]*d['b'][:,2]<0)
    tv=np.mean(abs(np.diff(y[:,:2],axis=0)[np.diff(d['idx'])==1])/RES[:2])
    rows.append((err.mean(0)+.5*err[u].mean(0))@[1,1,.35,.15]+.85*tv)
   return float(np.average(rows,weights=[2 if i==13 else 1 for i in dev]))
  trials=[(grade(initial),0,initial)]
  for e,p in fit(cat(ds,tr),36,30,initial[0],seed=4523,post=True):
   _,b=select(p,val)
   for blend in [initial[1],b,.5*(initial[1]+b)]:
    trials.append((grade((p,blend)),e,(p,blend)))
  score,e,model=min(trials,key=lambda r:r[0])
  print(name,'before',trials[0][0],'after',score,'epochs',e)
  result[name]=dict(epoch=e,score=score,before=trials[0][0],blend=model[1].tolist())
  save(name,model)
 write('post45.json',result)
 write('smoothed.json',dict(alpha=.4))
 emit()
def evaluate_final():
 ds,live,_=read_runs()
 results={}
 for name,ids in [('off',[14,111]),('on',[112])]:
  for i in ids:
   scores={v:evaluate(load(v+name),[i],ds,live,.4) for v in ['previous_','first_','']}
   results[i]=dict(zip(['old','first','final'],scores.values()))
   print(name,i,*[np.round(q['mae'],3)for q in scores.values()])
 write('held45.json',results);verify()
 copyfile(P/'g2_preview.h',P.parent/'main/g2_preview.h')
 print('PASS',digest(Path('g2_preview.h').read_bytes()))
if __name__=='__main__':tune();evaluate_final()
