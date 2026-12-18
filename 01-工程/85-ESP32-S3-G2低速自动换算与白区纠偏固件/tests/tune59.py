from pathlib import Path
import sys,os,subprocess,numpy as np,json
w=Path(sys.argv[1]);packet=(w/'official.txt').read_text().strip()
# Historical runs42 s1 optical extents in mm. Use the middle of both bars for B.
center=np.array([(2772+2906)/2,(7895+7920)/2,(12706+12840)/2,(17835+17861)/2])
src=(w/'exit.c').read_text().replace('pan_left_deg=30','pan_left_deg=atoi(getenv("LEFT"))').replace('pan_right_deg=20','pan_right_deg=atoi(getenv("RIGHT"))')
(w/'tune.c').write_text(src)
exe=w/'tune.exe';p=Path('main')
subprocess.run(['gcc','-I'+str(w),'-I'+str(p),'-DCAR_HOST','-std=c11','-O2',w/'tune.c',*[p/(i+'.c') for i in ['course','line_follow','race_nav','settings','mission','ai_track','gray_model']],'-lm','-o',exe],check=True)
rows=(w/'history.txt').read_text().splitlines()
results=[]
for v in (1.4,1):
 lines=[]
 for row in rows:
  a=row.split()
  a[0]=str(round(int(a[0])/v));a[3]=str(round(int(a[3])*v))
  for j in range(7,len(a),2):a[j]=str(round(int(a[j])/v))
  lines.append(' '.join(a))
 for l,r in [(30,20),(20,20),(30,30),(20,30)]:
  for lo in range(55,89):
   raw=subprocess.check_output([exe,packet,'4','100' if v>1 else '80'],input='\n'.join(lines).encode(),env=dict(os.environ,CM='0',LO=str(lo),LEFT=str(l),RIGHT=str(r)))
   b=np.loadtxt(raw.decode().splitlines(),usecols=(1,18,32,35))
   tx=np.flatnonzero(np.diff(b[:,1],prepend=0)>0)
   if list(b[tx,3])!=[1,-1,1,-1]:continue
   aim=b[b[:,2]>0,0]
   lead=np.round((center-b[tx,0])/10,2)
   results.append(dict(v=v,l=l,r=r,lo=lo,lead=lead.tolist(),turn=np.round((center-aim)/10,2).tolist()))
   if lo in [75,80,85] and v>1:print(l,r,lo,lead,flush=True)
   (w/'tune.json').write_text(json.dumps(results))
