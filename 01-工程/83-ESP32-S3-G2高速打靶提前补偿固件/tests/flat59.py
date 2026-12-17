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

for v in (1.18,1.25,1.35,1.4):
 for l,r in [(30,0),(35,0),(40,0),(45,0),(30,5)]:
  for cm in range(10,18):
   res=play(v,l,r,80,cm)
   if res:results.append(res)
(w/'flat.json').write_text(json.dumps(results))
for l,r in [(30,0),(35,0),(40,0),(45,0),(30,5)]:
 scores=[]
 for cm in range(10,18):
  a=np.array([x['at'] for x in results if x['l']==l and x['r']==r and x['cm']==cm])
  if a.size!=16:continue
  scores.append((float(abs(a-16).max()),cm,a.min().item(),a.max().item(),int((abs(a-16)<=1).sum())))
 print(l,r,sorted(scores)[:2])
