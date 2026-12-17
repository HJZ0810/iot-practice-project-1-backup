from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
center=np.array([(2772+2906)/2,(7895+7920)/2,(12706+12840)/2,(17835+17861)/2])
exe=w/'early.exe'
rows=(w/'history.txt').read_text().splitlines()
results=[]
def play(v,l,r,lo,cm):
 if v not in data:
  lines=[]
  for row in rows:
   a=row.split();a[0]=str(round(int(a[0])/v));a[3]=str(round(int(a[3])*v))
   for j in range(7,len(a),2):a[j]=str(round(int(a[j])/v))
   lines.append(' '.join(a))
  data[v]='\n'.join(lines).encode()
 raw=subprocess.check_output([exe,packet,'4','100'],input=data[v],env=dict(os.environ,CM=str(cm),SECOND=str(cm),LO=str(lo),LEFT=str(l),RIGHT=str(r)))
 b=np.loadtxt(raw.decode().splitlines(),usecols=(0,1,7,18,32,34,35,36,37))
 tx=np.flatnonzero(np.diff(b[:,3],prepend=0)>0)
 if list(b[tx,6])!=[1,-1,1,-1]:return
 aim=np.flatnonzero(b[:,4])
 where=np.round(22.5+(b[tx,1]-center)/10,2)
 return dict(v=v,l=l,r=r,lo=lo,cm=cm,at=where.tolist(),turn=np.round(22.5+(b[aim,1]-center)/10,2).tolist(),servo=np.round((b[tx,1]-b[aim,1])/10,2).tolist())
data={}



for lo in range(77,88):
 vals=[]
 for cm in range(0,21):
  a=[play(v,30,20,lo,cm) for v in (1.18,1.25,1.35,1.4)]
  if not all(a):continue
  vals.append((cm,np.array([x["at"] for x in a])))
 def best(k):
  scores=[]
  for cm,at in vals:
   x=at[:,k::2];d=np.abs(x-16)
   scores.append((int((d>1).sum()),round(float(d.mean()),2),cm,float(x.min()),float(x.max())))
  return min(scores,default=None)
 print(lo,best(0),best(1),flush=True)
