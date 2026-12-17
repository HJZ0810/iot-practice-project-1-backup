from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
center=np.array([(2772+2906)/2,(7895+7920)/2,(12706+12840)/2,(17835+17861)/2])
exe=w/'early.exe'
rows=(w/'history.txt').read_text().splitlines()
results=[]
def play(v):
 if v not in data:
  lines=[]
  for row in rows:
   a=row.split();a[0]=str(round(int(a[0])/v));a[3]=str(round(int(a[3])*v))
   for j in range(7,len(a),2):a[j]=str(round(int(a[j])/v))
   lines.append(' '.join(a))
  data[v]='\n'.join(lines).encode()

 env={k:v for k,v in os.environ.items() if k not in ['CM','SECOND','LEFT','RIGHT','LO','HI']}
 raw=subprocess.check_output([exe,packet,'4','100'],input=data[v],env=env)
 b=np.loadtxt(raw.decode().splitlines(),usecols=range(42))
 tx=np.flatnonzero(np.diff(b[:,18],prepend=0)>0);aim=np.flatnonzero(b[:,32])
 assert list(b[tx,35])==[1,-1,1,-1] and list(b[aim,41])==[60,140,60,140]
 assert not b[3:,6].any() and not b[:,8].any() and b[-1,26]>0 and b[-1,25]>b[-1,26]
 assert (aim<tx).all() and (b[aim,39]>=b[aim,41]).all() and (b[aim-1,39]<b[aim,41]).all()
 assert (b[aim,39]-b[aim,41]<7).all()
 where=np.round(22.5+(b[tx,1]-center)/10,2)
 dt=np.cumsum([int(x.split()[0]) for x in data[v].splitlines()])/1000
 return dict(v=v,at=where.tolist(),aim=np.round(22.5+(b[aim,1]-center)/10,2).tolist(),
             delay=np.round(dt[tx]-dt[aim],2).tolist(),speed=round(b[-1,1]/dt[-1],3))
data={}
results=[play(v) for v in (1.18,1.25,1.35,1.4)]
for r in results:print(r)
a=np.array([x['at'] for x in results]);d=np.abs(a-16)
print('PASS joint 6/14 cm at 80-95 degrees / right 20 then left 30 / two replayed laps per rate, no brakes')
print('Window estimate',int((d<=1).sum()),'of',d.size,'MAE cm',round(d.mean(),3))
(w/'joint.json').write_text(json.dumps(results))
