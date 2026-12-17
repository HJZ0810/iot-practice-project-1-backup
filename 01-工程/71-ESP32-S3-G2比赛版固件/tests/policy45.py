"""Exercise wire flags on real 1.6.42 frames under both metadata decoders."""
import json,zipfile,sys,struct,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'cloud'))
from training_store import metadata,analyze
with zipfile.ZipFile(Path(sys.argv[1])/'runs42.zip') as z:
 for i,policy,tag in [(7,'base',0),(12,'preview',13),(16,'preview_tail',15)]:
  key=f'00d141b4-{i:08x}'
  raw=bytearray(z.read(key+'.bin'))
  header=bytearray(z.read(key+'.header'))
  old=metadata(header)
  assert not analyze(old,raw)['faults']
  header[-16:]=b'1.6.45-g2'.ljust(16,b'\x00')
  if i==7:
   header[24:28]=struct.pack('<I',90)
   raw[38::64]=bytes([90])*old['frames']
  raw[56::64]=bytes([tag|48 if tag else 0])*old['frames']
  new=metadata(header)
  report=analyze(new,raw)
  assert not report['faults'] and new['policy']==policy and len(old['group'])==6
  assert report['preview']['applied']==int(tag!=0)*old['frames']
  assert report['preview']['tail_applied']==int(tag==15)*old['frames']
  assert report['exit45']['warning']==report['exit45']['damped']==int(tag!=0)*old['frames']
  print('PASS synthetic tags on replay',new['request'],policy,report['preview'])

