from export import *
import screen as sc
from shutil import copyfile
fit_off=FIT+[101,105,110]
fit_on=fit_off+[16,103,107,108]
val_off=DEV+[102,13]
val_on=[109]
held=[5,11,14]+[104,106,111,112]
def read_runs():
 data={};live={};audit={};runs={}
 for ver in [42,44]:
  z=zipfile.ZipFile(f'runs{ver}.zip')
  for d in (sc.D if ver==44 else sc.batch(P/'runs42.zip')):
   i=d.id+(100 if ver==44 else 0)
   if i in SKIP:continue
   assert d.m['version']==f'1.6.{ver}-g2' and not d.r['faults'] and d.m['reason']=='competition_finished' and d.m['group'][5]=='c4e5a659e8ac1e59' and not d.m['map']
   r=sc.select(d);runs[i]=d
   f=fields(frames(z.read(d.k+'.bin')))
   live[i]=make(f,i,False,True)
   cand=make(f,i,False)
   mask=np.zeros(len(f),bool)
   for a,b in r['candidate_ranges']:mask[a:b]=1
   # Targets are pre-preview base controller requests, never imitated servo or wheel commands.
   data[i]=take(cand,mask[cand['idx']])
   audit[i]=dict(id=d.k,sha=r['sha256'],n=len(data[i]['x']),request=d.req,tail=d.tail,severe=sum(p['severe'] for p in r['exits']))
 assert set(runs)==set(fit_on+val_off+val_on+held) and len(runs)==len(fit_on+val_off+val_on+held)
 write('split45.json',dict(fit_off=fit_off,adapt=fit_on,val_off=val_off,val_on=val_on,held=held,runs=audit))
 return data,live,runs
def retrain():
 ds,live,_=read_runs()
 result={}
 for name,tr,dev,tests in [('off',fit_off,DEV+[102],DEV+[102]),('on',fit_on,val_on,val_on)]:
  val=cat(ds,dev);best=None
  for e,p in fit(cat(ds,tr),36,60 if name=='off' else 30,None if name=='off' else load('first_off')[0],seed=4517):
   score,b=select(p,val)
   if best is None or score<best[0]:best=(score,e,(p,b))
  _,e,model=best
  save('first_'+name,model)
  old=load(str(P/('previous_'+name)))
  result[name]=dict(epoch=e,fit_samples=len(cat(ds,tr)['x']),scores={})
  for k in tests:
   row={v:evaluate(m,[k],ds,live,.4) for v,m in [('old',old),('new',model)]}
   result[name]['scores'][k]=row
   print(name,e,k,row['new']['n'],*[np.round(row[t]['mae'],3) for t in ['old','new']])
 write('scores45.json',result)
 write('smoothed.json',dict(alpha=.4))
 # Export only after calibration.


if __name__=='__main__':retrain()


