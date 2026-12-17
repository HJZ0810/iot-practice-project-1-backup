from pathlib import Path
import subprocess,sys,numpy as np
w=Path(sys.argv[1])
packet=(w/'official.txt').read_text().strip()
def run(old):
 p=Path('../1.6.52-g2/main' if old else 'main')
 exe=w/('old.exe' if old else 'new.exe')
 subprocess.run(['gcc','-O2','-Wall','-Wextra','-Werror','-DCAR_HOST','-I'+str(w),'-I'+str(p),*(['-DOLD'] if old else []),'tests/white53.c',*[p/(i+'.c') for i in ['course','line_follow','race_nav','settings','mission']],'-lm','-o',exe],check=True)
 x=np.fromstring(subprocess.check_output([exe,packet]),sep='\n')
 print('52' if old else '53',x.size,'cases, mean/p95/max mm',x.mean(),np.percentile(x,95),x.max())
 return x
a=run(True);b=run(False)
assert a.size==b.size==972 and b.mean()<a.mean() and b.max()<a.max()
print('PASS improved',sum(b<a),'equal',sum(b==a),'worse',sum(b>a))

