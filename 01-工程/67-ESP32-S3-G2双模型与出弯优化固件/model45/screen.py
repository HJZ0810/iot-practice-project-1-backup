from audit import *
import csv
def intervals(d,mask):
 return [[int(i),int(j)] for i,j in groups(mask)]
def metrics(d):
 angle=np.cumsum(d.y*d.dt)/1000
 peaks=[];unstable=np.zeros(len(d.t),bool)
 # Identify alternating yaw signs crossing +/-45 dps at least twice in 1 s.
 last=[];sign=0
 for i,x in enumerate(d.y):
  if abs(x)<45 or np.sign(x)==sign:continue
  sign=np.sign(x);last.append(i)
  if len(last)>=3 and d.t[i]-d.t[last[-3]]<=1000:
   unstable|=(d.t>=d.t[last[-3]]-200)&(d.t<=d.t[i]+450)
 for lap in range(len(d.m['lap_ms'])):
  origin=360*lap
  region=(d.mm>=lap*9900+3900)&(d.mm<lap*9900+5900)
  ii=np.where(region&(angle>=origin+180))[0]
  if not len(ii):continue
  i=ii[0];idx=(d.t>=d.t[i])&(d.t<d.t[i]+1200);q=np.where(idx)[0]
  severe=d.y[q].min()<-60 and d.y[q].max()>60 and (d.pulse[q].min()<1450 and d.pulse[q].max()>2250)
  if severe:unstable|=(d.t>=d.t[i]-250)&(d.t<=d.t[i]+1500)
  neg=q[d.pulse[q]<1450]
  peaks.append(dict(lap=lap+1,start=int(i),time_ms=round(d.t[i],2),pos=int(d.mm[i]%9900),speed=int(d.speed[i]),start_yaw=d.y[i],min_yaw=d.y[q].min(),max_yaw=d.y[q].max(),span=np.ptp(d.y[q]),min_pulse=int(d.pulse[q].min()),max_pulse=int(d.pulse[q].max()),min_diff=int(d.diff[q].min()),max_diff=int(d.diff[q].max()),applied=int(d.ai[q].sum()),loss_ms=round(d.dt[q][d.loss[q]].sum(),2),severe=bool(severe),late=int(sum(d.dt[q]>10)),missed=int(d.miss[q].sum()),first_reverse_ms=round(d.t[neg[0]]-d.t[i],1) if len(neg) else None,first_reverse_ai=bool(d.ai[neg[0]]) if len(neg) else None))
 return peaks,unstable
def select(d):
 peaks,unstable=metrics(d)
 # Conservative, contiguous 0.5 m segment mask on top of server clean checks.
 clean=np.zeros(len(d.t),bool)
 for lap in d.r['laps']:
  for s in lap['segments']:
   if s['clean']:clean[s['start_frame']:s['stop_frame']]=True
 # Keep full input and label support away from losses, controls, invalid data and rejoin events.
 bad=d.loss|((d.flags&(16|32|128|256|8192|32768))!=0)|(d.line==0)|(d.width>=6)|(d.isolated!=0)
 bad|=(d.miss>0)|(d.n==0)|(d.dt>10)|((d.flags&16387)!=16387)|(d.speed<120)
 # Require more recovery time after losing the line. Exclude spin at the center and weak signal.
 def any_in(mask,before,after):
  cs=np.r_[0,np.cumsum(mask.astype(int))]
  return cs[np.searchsorted(d.t,d.t+after,side='right')]-cs[np.searchsorted(d.t,d.t-before)]>0
 label=(d.t>=105)&(d.t<d.t[-1]-70)&~any_in(bad|unstable|~clean,105,65)&~any_in(d.loss,450,180)
 label&=~any_in((d.pulse<1450)|(d.pulse>2250),150,100)
 # Never bridge two lap labels. Include only uninterrupted chunks of >= 100 ms.
 for b in d.m['lap_ms'][:-1]:label&=~((d.t>=b-65)&(d.t<b+105))
 for i,j in groups(label):
  if d.t[j-1]-d.t[i]<100:label[i:j]=False
 return dict(id=d.k,serial=d.id,req=d.req,tail=d.tail,params=d.m['group'][5],sha256=d.r['sha256'],policy=d.m.get('policy','base'),laps=d.m['lap_ms'],frames=len(d.t),clean_segments=int(sum(s['clean'] for l in d.r['laps'] for s in l['segments'])),hz=d.r['control_hz'],raw=int(d.n.sum()),miss=int(d.miss.sum()),late=int((d.dt>10).sum()),loss_ms=round(d.dt[d.loss].sum(),1),preview_applied=int(d.ai.sum()),label_candidates=int(label.sum()),preview_in_candidates=int((label&d.ai).sum()),candidate_ranges=intervals(d,label),quarantine_ranges=intervals(d,unstable|d.loss),exits=peaks)
if __name__=='__main__':
 rows=[select(d)for d in D]
 (P/'screen.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
 with (P/'summary.csv').open('w',encoding='utf-8-sig',newline='') as f:
  names=list(rows[0])[:-3]
  w=csv.DictWriter(f,names,extrasaction='ignore');w.writeheader();w.writerows(rows)
 print('total shots',sum(r['frames'] for r in rows),sum(r['label_candidates']for r in rows))
 for r in rows:print(r['serial'],r['req'],r['tail'],r['clean_segments'],r['label_candidates'],r['preview_in_candidates'],[p['severe'] for p in r['exits']])
 for speed in [70,90,100]:
  sub=[r for r in rows if r['req']==speed];peaks=[p for r in sub for p in r['exits']]
  print(speed,[sum(r[k] for r in sub) for k in ['frames','raw','miss','label_candidates','preview_applied','loss_ms']],len(peaks),sum(p['severe'] for p in peaks))
  for k in ['start_yaw','span','speed','loss_ms','min_pulse','max_pulse']:
   print(k,np.median([p[k]for p in peaks]))

