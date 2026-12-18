from tune61 import *
def evaluate(old,factor,duty,cm,se):
 exe=((w.parent/'target62') if old else w)/'early.exe'
 raw=subprocess.check_output([exe,packet,'4',str(duty)],input=sample(factor),env=dict(os.environ,LEFT='30',RIGHT='30',CM=str(cm),SECOND=str(se),LO='80',HI='95'))
 b=np.loadtxt(raw.decode().splitlines(),usecols=range(42))
 tx=np.flatnonzero(np.diff(b[:,18],prepend=0)>0)
 ids=np.flatnonzero(b[:,32])
 assert list(b[tx,35])==[1,-1,1,-1] and len(ids)==4 and (tx>=ids).all() and not b[3:,6].any() and not b[:,8].any()
 assert list(b[ids,41])==[10*cm,10*se]*2
 return 225+b[tx,1]-center, b[:,[3,4,5,6,34]]
rows63=[]
for cm,se in ((2,13),(4,13),(2,15),(4,15)):
 diffs=[]
 for v in (1.18,1.25,1.35,1.40):
  ref,refctl=evaluate(True,v,100,cm,se)
  hi,ctl=evaluate(False,v,100,cm,se)
  assert np.array_equal(hi,ref) and np.array_equal(ctl,refctl)
  a,ac=evaluate(True,v*.7,70,cm,se)
  b,bc=evaluate(False,v*.7,70,cm,se)
  assert np.array_equal(ac[:,:4],bc[:,:4]) and (b>=0).all() and (b<=150).all()
  diffs.append([abs(a-ref),abs(b-ref)])
 a,b=np.array(diffs).transpose(1,0,2)
 for i in (0,1):
  stats=[cm,se,i*2+1,round(a[:,i::2].mean(),2),round(b[:,i::2].mean(),2),round(b[:,i::2].max(),2)]
  print(*stats)
  assert stats[4]<stats[3] and stats[5]<=15
  rows63.append(stats)
(w/'comparison.json').write_text(json.dumps(rows63))
print('PASS 64 paired 70/100 replay positions, untouched 100 controls, unchanged 70 steering and wheels')
