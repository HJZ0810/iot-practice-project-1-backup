from pathlib import Path
import numpy as np,sys,os,subprocess,textwrap
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
src=Path('tests/full57.py').read_text()
exec(textwrap.dedent(src[src.index(' def scenario'):src.index(' cases=0')]))
def trial(mode,sign=1,old=True,v=1.0):
 data=scenario('BCA',v,600,sign,140,False,0)
 rows=[]
 for j,row in enumerate(data.splitlines()):
  a=row.split();d=j*5*v
  z=int(a[6])
  if mode=='spot' and 4950<=d<4990:z=24
  if mode=='edge' and 5300<=d<5390:z=128 if sign>0 else 1
  if mode=='bias' and 4220<=d<4620:a[3]=str(sign*200)
  if mode=='pair' and 2570<=d<2640:z=192 if sign>0 else 3
  if mode in ('whitebend','singlebend','doublebend'):
   start={'whitebend':5800,'singlebend':7520,'doublebend':2640}[mode]
   seq=[48,48,96,96,192,192,128,128]
   if start<=d<start+145:
    i=int((d-start)/5);z=seq[i] if i<len(seq) else 0
    if sign==-1:z=int(f'{z:08b}'[::-1],2)
  if mode=='tiny' and 7460<=d<7480:z=0
  if mode=='repeat' and 5750<=d<5900:z=0
  if mode=='outer' and 5300<=d<5400:z=192 if sign>0 else 3
  if mode=='brief' and 7450<=d<7465:z=240 if sign>0 else 15
  for i in range(6,len(a),2):a[i]=str(z)
  rows.append(' '.join(a))
 exe=(w.parent/'target61' if old else w)/'early.exe'
 out=subprocess.check_output([exe,packet,'25','100'],input='\n'.join(rows).encode(),env=dict(os.environ,RIGHT='30',LEFT='30'))
 return np.loadtxt(out.decode().splitlines(),usecols=range(42))
if __name__=='__main__':
 for mode in ['spot','edge','outer','bias','pair','whitebend','singlebend','doublebend','tiny','repeat','brief']:
  for old in ([True] if 'old' in sys.argv else [True,False]):
   b=trial(mode,1,old)
   def at(x):return b[round(x/5)]
   print(mode,'old' if old else 'new','events',b[b[:,29]>0,29],'white',b[-1,27],'hold end',b[(b[:,30]>0)&(b[:,1]<6200),1][-1:] ,'shot',b[-1,18])
   start=dict(spot=4970,edge=5300,outer=5300,bias=4700,pair=2570,whitebend=5800,singlebend=7520,doublebend=2640,tiny=7460,repeat=5750,brief=7450)[mode]
   print('mask, steer, right split, bridge, hold',[(int(r[2]),int(r[3]),round(float(r[4]-r[5]),1),int(r[20]),int(r[30])) for r in [at(start+i) for i in (0,15,30,40,60,90,130)]])
