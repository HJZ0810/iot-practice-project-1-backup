"""Make a flat first-install image from the ESP-IDF offsets and verify the embedded phone UI."""
from pathlib import Path
import hashlib, re, zlib
root=Path(__file__).resolve().parents[1]
fw=root/'firmware'
app=(fw/'g2_offline.bin').read_bytes()
def digest(data):
    return hashlib.sha256(data).hexdigest()
version=re.search(r'set\(PROJECT_VER "([^"]+)"', (root/'CMakeLists.txt').read_text(encoding='utf8'))[1]
assert app[0]==233 and app[12:14]==b'\x09\x00' and app[23]==1
assert app[48:80].split(b'\0')[0]==version.encode() and app[80:112].split(b'\0')[0]==b'g2_offline'
assert app[-32:]==hashlib.sha256(app[:-32]).digest()
assert len(app)<=0x1f0000
html=(root/'web/dashboard.html').read_bytes()
assert any(zlib.decompress(app[m.start():],31)==html for m in re.finditer(b'\x1f\x8b\x08\x00\x00\x00\x00\x00',app))
for old in [b'luo-jin-ai.com',b'cloud_control_start',b'/api/pair',b'/api/lan-key',b'?ota=1',b'/api/courses']:
    assert old not in html and old not in app
regions={0:('bootloader/bootloader.bin',0x8000),0x8000:('partition_table/partition-table.bin',0x1000),
         0x10000:('g2_offline.bin',0x1f0000),0x3f0000:('ota_data_initial.bin',0x2000)}
args=(fw/'flash_args').read_text().splitlines()
assert {int(i,16):name for i,name in (x.split() for x in args if x.startswith('0x'))}=={k:v[0] for k,v in regions.items()}
merged=bytearray(b'\xff'*0x3f2000)
for offset,(name,capacity) in regions.items():
    data=(fw/name).read_bytes()
    assert 0<len(data)<=capacity
    merged[offset:offset+len(data)]=data
(fw/'G2-S3-first-install-0x0.bin').write_bytes(merged)
files=[fw/'G2-S3-first-install-0x0.bin']+[fw/name for name,_ in regions.values()]
(fw/'SHA256SUMS.txt').write_text(''.join(f'{digest(f.read_bytes())}  {f.relative_to(fw).as_posix()}\n' for f in files),encoding='ascii')
print('PASS S3 app, embedded HTML, SHA256 and flash layout',version,len(app),digest(app))
