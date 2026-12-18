from pathlib import Path
import numpy as np,subprocess,sys
w=Path(sys.argv[1]);src=Path('tests/full54.py').read_text()
exe=w/'testdrive.exe';packet=(w/'official.txt').read_text().strip()
tag='speed'
exec(src[src.index('def drive('):src.index('for ver in [44]')])
exec(src[src.index('def track('):src.index("for mode in ('plain'")])
for speed in [80,90,100]:
 for mode in ['plain','patch','blink','edge']:
  a,b=drive(track(mode),mode+str(speed),speed)
  assert not b[5:,6].any() and len(b)==1930
  assert (a[:500,3:7]==b[:500,3:7]).all()
  if mode!='plain':assert b[-1,18]==2 and b[1550,8]==2
  else:assert np.array_equal(a[:,3:7],b[:,3:7])
print('PASS fixed odometry 1000 mm/s, three throttle settings, full course, no brake after launch')
