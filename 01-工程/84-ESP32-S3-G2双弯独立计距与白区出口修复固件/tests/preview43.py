from pathlib import Path
import sys,struct,tempfile,subprocess,zipfile,json,hashlib
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'cloud'))
from training_store import frames
source=Path(sys.argv[1]).resolve()
assert (source/'g2_preview.h').read_bytes()==(root/'main/g2_preview.h').read_bytes()
with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(source/'runs42.zip') as z:
    t=Path(tmp)
    with (t/'testframes.bin').open('wb') as dst:
        for item in json.loads((source/'manifest.json').read_text()):
            if item.get('exclude'):continue
            payload=z.read(item['id']+'.bin')
            assert hashlib.sha256(payload).hexdigest()==item['sha256']
            last=-5000
            for f in frames(payload):
                dst.write(struct.pack('=18d',item['serial'],f.us,f.us-last,f.steer1000/1000,f.diff1000/1000,
                    f.yaw10/10,f.speed,f.left_ticks,f.right_ticks,f.request,f.line,f.raw[max(f.n-1,0)],
                    f.flags,f.left,f.right,f.n,f.miss,f.isolated))
                last=f.us
    subprocess.run(['gcc','-O2','-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST','-I',str(root/'main'),
        str(root/'tests/preview43.c'),'-o','replay.exe'],cwd=t,check=True)
    subprocess.run([str(t/'replay.exe')],cwd=t,check=True)

