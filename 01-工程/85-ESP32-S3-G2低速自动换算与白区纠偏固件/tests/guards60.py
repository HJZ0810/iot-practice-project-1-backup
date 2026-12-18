import numpy as np,subprocess,sys,os,textwrap
from pathlib import Path
w=Path(sys.argv[1])
src=Path('tests/full57.py').read_text()
exec(textwrap.dedent(src[src.index(' def scenario'):src.index(' cases=0')]))
packet=(w/'official.txt').read_text().strip()
# Use the compiled exit60 fixture. Never access hardware.
data=scenario('ABC',1,600,1,140,True,0)
def run(rows,cm):
 out=subprocess.check_output([w/'early.exe',packet,'11','100'],input=rows.encode(),env=dict(os.environ,CM=str(cm),SECOND=str(cm)))
 return np.loadtxt(out.decode().splitlines(),usecols=range(36))
def change(row,straights):
 x=row.split()
 if straights:x[3]='0'
 else:
  for i in range(6,len(x),2):x[i]='24'
 return ' '.join(x)
for straight in [True,False]:
 b=run('\n'.join(change(r,straight) for r in data.splitlines()),20)
 if straight:
  assert b[-1,18]==0 and not b[:,32].any() and len(np.flatnonzero(b[:,29]))==2
  print('PASS no confirmed turn, two optical markers, no shot')
 else:
  assert not b[:,29].any() and b[-1,18]==2 and b[-1,27]==0
  print('PASS two shots without optical markers; C straight ignored')
b=run(data,200)
assert not b[:,32].any() and b[-1,18]==0 and not b[3:-1,6].any()
print('PASS new turn cancels unfinished 2 m request; no patch fallback, no stop')
