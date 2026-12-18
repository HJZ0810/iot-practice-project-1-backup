from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
center=np.array([(2772+2906)/2,(7895+7920)/2,(12706+12840)/2,(17835+17861)/2])
exe=w/'tune.exe'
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
 raw=subprocess.check_output([exe,packet,'4','100'],input=data[v],env=dict(os.environ,CM=str(cm),LO=str(lo),LEFT=str(l),RIGHT=str(r)))
 b=np.loadtxt(raw.decode().splitlines(),usecols=(0,1,7,18,32,34,35,36,37))
 tx=np.flatnonzero(np.diff(b[:,3],prepend=0)>0)
 if list(b[tx,6])!=[1,-1,1,-1]:return
 aim=np.flatnonzero(b[:,4])
 where=np.round(22.5+(b[tx,1]-center)/10,2)
 return dict(v=v,l=l,r=r,lo=lo,cm=cm,at=where.tolist(),turn=np.round(22.5+(b[aim,1]-center)/10,2).tolist(),servo=np.round((b[tx,1]-b[aim,1])/10,2).tolist())
data={}
for lo in [84,83,80,78,75,70,73,74,76,77,79,81,82,85]:
 for l,r in [(30,20),(20,20),(30,30),(20,30)]:
  x=next(row for row in json.loads((w/'tune.json').read_text()) if row['v']==1.4 and row['l']==l and row['r']==r and row['lo']==lo)
  raw=(np.array(x['lead'])-6.5)/.95
  choices=[max(0,round(v)) for v in [np.mean(raw[::2]),np.mean(raw[1::2]),(max(raw)+min(raw))*.5]]
  for cm in sorted(set(max(0,int(i+j)) for i in choices for j in [-1,0,1])):
   res=play(1.4,l,r,lo,cm)
   if res:results.append(res)
  (w/'window.json').write_text(json.dumps(results))
print(len(results),'replays completed')
