import sys
from pathlib import Path
src=Path(sys.argv[1])
sys.path.insert(0,str(src/'model45'))
from screen import *
new=batch(Path(__file__).parent/'runs45.zip')
results=[]
for d in D[9:11]+new:
 r=select(d)
 print(d.k,d.m['lap_ms'],d.r['control_hz'],r['loss_ms'],r['late'],d.dt.max(),r['miss'],d.r.get('exit45'),d.r.get('preview'))
 print('speed',d.speed.max(),np.round(np.percentile(d.speed,[25,50,95]),1))
 for p in r['exits']:print(p['lap'],p['start_yaw'],round(p['span'],2),p['severe'],p['loss_ms'],p['min_pulse'],p['max_pulse'])
 if d in new:
  print('gaps',[(round(float(d.t[i])/1000,3),int(d.mm[i]%9900),int(d.dt[i:j].sum()))for i,j in groups(d.loss) if j>=i+2])
  print('total',d.r['total'])
  print('segments',[(k,int(sum(d.dt[(d.mm>=k)&(d.mm<k+1000)])))for k in range(0,19800,1000)])
 results.append(r)
Path(__file__).with_name('audit46.json').write_text(json.dumps(results,indent=2),encoding='utf8')
