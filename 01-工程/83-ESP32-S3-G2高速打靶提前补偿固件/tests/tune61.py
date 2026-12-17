from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
center=np.array([(2772+2906)/2,(7895+7920)/2,(12706+12840)/2,(17835+17861)/2])
exec(Path('tests/compare61.py').read_text().split("data={v:")[0])
def play(lo,cm,se,deg,v,duty=100):
 env=dict(os.environ,LEFT=str(deg),RIGHT=str(deg),LO=str(lo),HI='95',CM=str(cm),SECOND=str(se))
 raw=subprocess.check_output([w/'early.exe',packet,'4',str(duty)],input=sample(v),env=env)
 b=np.loadtxt(raw.decode().splitlines(),usecols=range(42))
 tx=np.flatnonzero(np.diff(b[:,18],prepend=0)>0)
 ids=np.flatnonzero(b[:,32])
 assert list(b[tx,35])==[1,-1,1,-1] and len(ids)==4 and (tx>=ids).all() and not b[3:,6].any() and not b[:,8].any(),(v,lo,cm,tx,ids)
 start=[np.flatnonzero((b[:i,34]==1500))[-1]+1 for i in tx]
 d=lambda ix: np.round(22.5+(b[ix,1]-center)/10,2)
 return dict(lo=lo,cm=cm,second=se,deg=deg,duty=duty,v=v,start=d(start).tolist(),at=d(tx).tolist(),direction=b[tx,35].tolist(),pwm=b[tx,34].tolist())
if __name__=='__main__':
 for deg in (30,45):
  for cm in (0,1,2,3,4,5,6):
   vals=[play(80,cm,cm+9,deg,v) for v in (1.18,1.25,1.35,1.40)]
   a=np.array([x['at'] for x in vals])
   print(deg,cm,cm+9,a[:,0::2].min(),a[:,0::2].max(),a[:,1::2].min(),a[:,1::2].max(),flush=True)
