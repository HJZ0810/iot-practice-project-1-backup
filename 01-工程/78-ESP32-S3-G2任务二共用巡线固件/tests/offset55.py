from pathlib import Path
import subprocess,sys,numpy as np
w=Path(sys.argv[1]);p=Path("main")
exe=w/"white55.exe"
subprocess.run(['gcc','-O2','-Wall','-Wextra','-Werror','-DCAR_HOST','-I'+str(w),'-I'+str(p),'tests/offset55.c',*[p/(i+'.c') for i in ['course','line_follow','race_nav','settings','mission']],'-lm','-o',exe],check=True)
a,b=np.fromstring(subprocess.check_output([exe,(w/'official.txt').read_text().strip()]),sep=' ').reshape((-1,2)).T
print('Synthetic 445 mm white + 100 mm sensor, +/-2..8 deg, 590..1140 mm/s, 50..100 ms lag, +/-6 mm, 60 ms gyro gaps')
for name,x in zip(['entry hold','launch +180'],[a,b]):print(name,x.size,'mean/p95/max mm',x.mean(),np.percentile(x,95),x.max())
print('improved',sum(b<a),'equal',sum(b==a),'worse',sum(b>a))
assert len(b)==1296 and b.mean()<a.mean() and b.max()<a.max()
