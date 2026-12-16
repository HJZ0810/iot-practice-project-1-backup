from pathlib import Path
import subprocess,sys,numpy as np
base=Path(sys.argv[1])
for tag in ['30','31','32']:
 v=base/f'1.6.{tag}-g2'
 exe=Path.cwd()/f'rep32final_{tag}.exe'
 subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST',*(['-DNEW32'] if tag=='32' else []),'-I','stub','-I',str(v/'tests'),'-I',str(v/'main'),'replay32.c',*[str(v/'main'/f) for f in ['line_follow.c','mission.c','settings.c','race_nav.c']],'-lm','-o',str(exe)],check=True)
 for name in ['video32','fast32','trace31']:
  path=Path(f'{name}_{tag}.out')
  with open(name+'.txt','rb') as inp, path.open('wb') as out:
   subprocess.run([exe],stdin=inp,stdout=out,check=True)
  a=np.loadtxt(path)
  assert len(a)==len(np.loadtxt(name+'.txt')) and np.isfinite(a).all()
  assert not a[:,8].any(), (tag,name,a[a[:,8]>0,0][:5])
exec(Path('metric32.py').read_text())
