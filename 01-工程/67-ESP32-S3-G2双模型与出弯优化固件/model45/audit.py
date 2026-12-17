from pathlib import Path
import sys,zipfile,json,hashlib,numpy as np
P=Path(__file__).resolve().parent
sys.path.insert(0,str(P.parent/'cloud'))
from training_store import frames,metadata
def get(z,k):
 b=z.read(k+'.bin');r=json.loads(z.read(k+'.json'));m=r['meta']
 assert hashlib.sha256(b).hexdigest()==r['sha256'] and len(b)==64*m['frames']
 assert metadata(z.read(k+'.header'))['params']==m['params']
 a=list(frames(b))
 class Data:pass
 d=Data()
 for field in a[0]._fields[:-2]:setattr(d,field,np.array([getattr(x,field) for x in a]))
 d.raw=np.array([f.raw[max(f.n-1,0)] for f in a])
 d.width=np.array([max([x.bit_count() for x in f.raw[:f.n]] or [0]) for f in a])
 d.tag=np.array([f.delta10[0] for f in a])
 d.y=d.yaw10/10;d.t=d.us/1000;d.dt=np.diff(d.t,append=d.t[-1]);d.turn=d.steer1000/1000
 d.diff=d.left-d.right;d.servo=(d.pulse-1780)/np.where(d.pulse>=1780,820,480)
 d.req=m['request'];d.tail=bool(m['options']&64);d.m=m;d.r=r;d.k=k;d.id=m['serial']
 d.loss=((d.flags&32768)!=0)&(d.mm>0);d.ai=(d.tag&8)!=0
 return d
def batch(file):
 with zipfile.ZipFile(file) as z:
  return [get(z,k[:-4]) for k in sorted(z.namelist()) if k.endswith('.bin')]
D=batch(P/'runs44.zip')
def edges(v):return np.where(np.diff(v.astype(int),prepend=0)>0)[0]
def groups(v):
 return [(i,j) for i,j in zip(edges(v),np.where(np.diff(v.astype(int),append=0)<0)[0]+1)]
if __name__=='__main__':
 print(len(D),set(d.m['group'][5] for d in D));print(D[0].m['params'])
 for d in D:
  m=d.m;r=d.r;t=r['total']
  print(d.id,d.req,int(d.tail),'late',sum(d.dt>10),'max',max(d.dt).round(2),'drop',t['missed'],t['raw_samples'],'imu/enc',t['bad_imu'],t['bad_ticks'],'wide',sum(d.width>=6),'clean',sum(s['clean'] for l in r['laps'] for s in l['segments']),'AI',sum(d.ai),'loss',int(d.dt[d.loss].sum()),'no line',int(d.dt[(d.line==0)&(d.mm>0)].sum()),'events',[(int(d.mm[i]%9900),int(d.dt[i:j].sum())) for i,j in groups(d.loss) if j-i>=3])
 for d in D:
  print(d.id, ' '.join(f'{np.mean(d.y[(d.mm>=i)&(d.mm<i+300)]):3.0f}'for i in range(0,9900,300)))

