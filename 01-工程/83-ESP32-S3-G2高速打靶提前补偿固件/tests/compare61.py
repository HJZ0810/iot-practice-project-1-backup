from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1])
packet=(w/'official.txt').read_text().strip()
rows=(w/'history.txt').read_text().splitlines()
def sample(v):
 lines=[]
 for row in rows:
  a=row.split();a[0]=str(round(int(a[0])/v));a[3]=str(round(int(a[3])*v))
  for j in range(7,len(a),2):a[j]=str(round(int(a[j])/v))
  lines.append(' '.join(a))
 return '\n'.join(lines).encode()
data={v:sample(v) for v in (1.18,1.25,1.35,1.40)}
def drive(exe,v,lo,cm,l,r):
 env=dict(os.environ,LEFT=str(l),RIGHT=str(r),LO=str(lo),HI='95',CM=str(cm),SECOND=str(cm))
 raw=subprocess.check_output([exe,packet,'4','100'],input=data[v],env=env)
 b=np.loadtxt(raw.decode().splitlines(),usecols=range(39))
 tx=np.flatnonzero(np.diff(b[:,18],prepend=0)>0)
 ids=np.flatnonzero(b[:,32])
 assert list(b[tx,35])==[1,-1,1,-1] and len(ids)==4 and (tx>=ids).all() and not b[3:,6].any() and not b[:,8].any(),(exe,v,lo,cm,tx,ids)
 starts=[np.flatnonzero((b[:i,34]==1500))[-1]+1 for i in tx]
 times=np.cumsum([int(x.split()[0]) for x in data[v].splitlines()])/1000
 return b[tx,1], b[starts,1],times[tx]-times[starts], b[ids,1],b[:,3:7]
def compare(lo,cm,l,r):
 res=[]
 for v in data:
  old=drive(w.parent/'target59/tune.exe',v,lo,cm,l,r)
  new=drive(w/'early.exe',v,lo,cm,l,r)
  assert np.array_equal(old[4],new[4])
  res.append(dict(v=v,lo=lo,cm=cm,l=l,r=r,earlier=np.round((old[0]-new[0])/10,2).tolist(),pan=np.round((old[1]-new[1])/10,2).tolist(),ms=np.round(new[2],1).tolist(),oldms=np.round(old[2],1).tolist(),before=np.round((new[3]-new[1])/10,2).tolist()))
 a=np.array([x['earlier'] for x in res])
 f=lambda x: np.round(x,2)
 print(lo,cm,l,r,'delta cm',f(a.min()),f(a.mean()),f(a.max()),'within',np.sum((a>=3)&(a<=5)),'/16',flush=True)
 return res
results=[]
for lo,cm,l,r in [(85,0,30,20),(80,0,30,20),(80,6,30,20),(80,14,30,20),(85,20,45,45),(80,10,20,20),(85,5,30,30)]:
 results+=compare(lo,cm,l,r)
(w/'compare.json').write_text(json.dumps(results))
print('PASS',len(results)*4,'paired first sends, same wheel commands, single shot each, two laps')
