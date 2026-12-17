"""G2 1.6.42 offline preview. Run with Python and NumPy only."""
import os
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
from pathlib import Path
import hashlib,json,zipfile
import numpy as np
from training_store import frames,metadata
P=Path(__file__).resolve().parent
os.chdir(P)
LAGS=(0,2,5,10,20)
SCALE=np.array([1.,.42,120.,1100.])
RES=np.array([.36,.135,27.,65.])
# Keep the last two tail-off full-throttle starts blind, including the fastest one.
FIT=[2,3,4,6,7,12]
DEV=[9,10]
TEST=[5,11,13,14]
SKIP={1:'patch',8:'overflow',15:'unfinished'}
def write(name,obj):
 Path(name).write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
def read(name):return json.loads(Path(name).read_text(encoding='utf-8-sig'))
def digest(b):return hashlib.sha256(b).hexdigest()
def fields(a):
 return np.array([[x.us,x.mm,x.line,x.steer1000/1000,x.diff1000/1000,x.yaw10/10,x.speed,x.left_ticks,x.right_ticks,x.request,x.flags,x.n,x.miss,x.raw[max(0,x.n-1)]] for x in a],dtype=float)
def center(v):
 if not v:return 0.,0.
 lo=(v&-v).bit_length()-1;hi=v.bit_length()-1
 if hi-lo>=5 or (v>>lo)!=(2<<(hi-lo))-1:return 0.,0.
 return (lo+hi-7)/7,(hi-lo+1)/5
CT=np.array([center(i) for i in range(256)])
def make(f,serial,lap0,stream=False):
 us,mm,line,steer,diff,yaw,speed,lt,rt,req,flags,n,miss,raw=f.T
 flags=flags.astype(int);line=line.astype(int)
 dt=np.diff(us,prepend=-5000)
 if lap0:dt[0]=5000
 assert np.all(dt>0)
 # Inputs are available just after base controller, before preview correction.
 a=np.arange(len(f));start=a-20
 obs=np.c_[CT[line],f[:,3:7]/SCALE]
 x=[obs[np.maximum(0,a-k)] for k in LAGS]
 dleft=lt-lt[np.maximum(0,start)];dright=rt-rt[np.maximum(0,start)]
 x.append(np.c_[req/100,(dleft-dright)/300,(dleft+dright)/1600,CT[raw.astype(int)],((flags&8)>0)*1.])
 ph=(mm%9900)*(2*np.pi/9900)
 x.append(np.column_stack([fn(ph*h) for h in (1,2,3,4,6,8) for fn in (np.sin,np.cos)]))
 X=np.hstack(x)
 # Future targets average five valid consecutive observations around t+50ms.
 j=np.searchsorted(us,us+50000).clip(1,len(f)-1)
 j-=(us[j]-us-50000>us+50000-us[j-1]).astype(int)
 y=np.mean(f[(j[:,None]+np.arange(-2,3)).clip(0,len(f)-1),3:7],axis=1)
 # Last frame carries a stop. Skip it, plus all gaps, ambiguous lines, brake and recovery.
 bad=((flags&16387)!=16387)|((flags&(16|32|128|256|8192|32768))!=0)|(n<1)|(miss>0)|(dt>10000)|(CT[line,1]==0)|(speed<120)
 if not stream:bad[-1]=True
 bad|=np.array([int(v).bit_count()>=6 for v in raw])
 def clear(b,l,h):
  cum=np.r_[0,np.cumsum(b)]
  return (l>=0)&(h<len(b))&(cum[(h+1).clip(0,len(b))]==cum[l.clip(0,len(b))])
 ok=clear(bad,start,j+2)&(abs(us[j]-us-50000)<4500)&(abs(us-us[np.maximum(0,start)]-100000)<15000)
 if stream:
  ok=clear(bad,start,a)&(abs(us-us[np.maximum(0,start)]-100000)<15000)
 b=f[:,3:7]
 out=dict(x=X[ok],y=y[ok],b=b[ok],t=us[ok],idx=a[ok],mm=mm[ok],serial=np.full(ok.sum(),serial),tail=((flags[ok]&8)!=0),request=req[ok])
 return out
def prepare(stream=False):
 manifest=[];data={}
 z=zipfile.ZipFile('runs42.zip');receipt={r['id']:r for r in read('receipt-0816.json')}
 for i in range(1,17):
  k=f'00d141b4-{i:08x}';raw=z.read(k+'.bin');r=json.loads(z.read(k+'.json'))
  m=metadata(z.read(k+'.header'))
  assert m['version']=='1.6.42-g2' and m['frames']*64==len(raw) and digest(raw)==r['sha256']==receipt[k]['sha']
  assert m['group']==r['meta']['group'] and m['group'][-1]=='c4e5a659e8ac1e59'
  entry=dict(id=k,serial=i,throttle=m['request'],tail=bool(m['options']&64),frames=m['frames'],ms=m['lap_ms'],sha256=digest(raw))
  manifest.append(entry)
  if i in SKIP:entry['exclude']=SKIP[i];continue
  assert not r['faults'] and m['reason']=='competition_finished' and m['group'][2]==(67 if i==16 else 3)
  f=fields(frames(raw));parts=[(i,f)] if i!=16 else [(161,f[f[:,0]<m['lap_ms'][1]*1000]),(162,f[f[:,0]>=m['lap_ms'][1]*1000])]
  for key,p in parts:
   d=make(p,i,key==162,stream);data[key]=d
   group='train' if key in FIT else 'dev' if key in DEV else 'test' if key in TEST else 'tail_adapt' if key==161 else 'tail_test'
   entry[group]=len(d['x'])
   print(i,group,m['request'],len(p),len(d['x']),d['tail'].sum())
 assert set(FIT+DEV+TEST+[161,162])==set(data) and len(data)==len(FIT+DEV+TEST)+2
 assert data[161]['t'].max() < int(manifest[-1]["ms"][1])*1000 <= data[162]['t'].min()
 if not stream:assert data[161]['t'].max()+65000<data[162]['t'].min()-85000
 if not stream:write('manifest.json',manifest)
 return data
def cat(data,ids):
 return {k:np.concatenate([data[i][k] for i in ids]) for k in data[ids[0]]}
if __name__=='__main__':prepare()

