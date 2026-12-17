from tune61 import *
vals=[play(80,2,13,30,v,d) for v,d in ((1.,80),(1.1,90),(1.18,100),(1.25,100),(1.35,100),(1.40,100))]
for x in vals:
 assert all(0<=r<=15 for r in x['at'])
 print(x['duty'],x['v'],'pan',x['start'],'IR',x['at'],flush=True)
a=np.array([x['at'] for x in vals if x['duty']==100])
print('PASS 30/30, 80-95, 2/13, 100 duty min/mean/max',a.min(),round(a.mean(),2),a.max(),'cm')
(w/'preset.json').write_text(json.dumps(vals))
# Repeat with a direct firmware-default build from the same compiled loop,
# without any CM, LO or angle fixture overrides.
p=Path('main')
src=(w/'exit.c').read_text()
src=src[:src.index(' if(getenv("CM"))')]+src[src.index('public_status.track_encoders=3;',src.index(' if(getenv("CM"))')):]
(w/'preset.c').write_text(src)
exe=w/'preset.exe'
subprocess.run(['gcc','-I'+str(w),'-Imain','-DCAR_HOST','-std=c11','-O2',w/'preset.c',*[p/(i+'.c') for i in ['course','line_follow','race_nav','settings','mission','ai_track','gray_model']],'-lm','-o',exe],check=True)
for x in vals:
 raw=subprocess.check_output([exe,packet,'4',str(x['duty'])],input=sample(x['v']))
 b=np.loadtxt(raw.decode().splitlines(),usecols=range(42))
 tx=np.flatnonzero(np.diff(b[:,18],prepend=0)>0);idx=np.flatnonzero(b[:,32])
 assert list(b[tx,35])==[1,-1,1,-1] and list(b[idx,41])==[20,130,20,130]
 assert np.array_equal(np.round(22.5+(b[tx,1]-center)/10,2),x['at']) and np.array_equal(b[tx,34],x['pwm'])
print('PASS factory preset without test overrides, 24 submissions; no physical shots')
