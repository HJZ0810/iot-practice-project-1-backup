from pathlib import Path
import hashlib,numpy as np,json,sys
root=Path(__file__).resolve().parents[1]
stage=Path(sys.argv[1])
app=(root/'firmware/trail_car.bin').read_bytes()
elf=(stage/'build/trail_car.elf').read_bytes()
assert app[176:208]==hashlib.sha256(elf).digest()
assert b'1.6.48-g2' in app[:128] and b'?ota=1' in app and b'G2H5' in app
import re
for typename,part,size,values in re.findall(r'static const (\w+)_t (gray_\w+)\[(\d+)\] = \{([^}]+)\}',(root/'main/gray_weights.h').read_text()):
 data=np.array(list(map(int,re.findall(r"-?\d+",values))),dtype=typename).tobytes()
 assert data in app and data in elf,part
 print('PASS embedded',part,len(data))
for name in ['off','on']:
 z=np.load(root.parent/'1.6.45-g2'/'model45'/('first_'+name+'.npz'))
 b=b''.join(z[k].astype('<f4').tobytes()for k in 'wbucvd')+(z['blend']*np.array([.36,.135,27.,65.])).astype('<f4').tobytes()
 assert app.count(b)==1 and elf.count(b)>=1
 print('PASS embedded',name,len(b),'bytes',hashlib.sha256(b).hexdigest())
for f in ['main/parameters.def','main/g2_preview.h','main/cloud_control.c','partitions.csv']:
 assert (root/f).read_bytes()==(root.parent/'1.6.45-g2'/f).read_bytes()
for f in ['main/race_nav.c','main/race_nav.h','main/ai_track.c','main/gray_model.c','main/gray_weights.h','main/mission.c','main/settings.c','main/settings.h','main/setup_web.c','main/app_main.c','main/race_preview.c','main/g2_preview.h','main/line_follow.c','main/training.c']:
 assert (root/f).read_bytes()==(stage/f).read_bytes()
print('PASS version 1.6.48-g2 / previous parameters and partitions / ELF',app[176:208].hex())
print('SHA256',hashlib.sha256(app).hexdigest())

