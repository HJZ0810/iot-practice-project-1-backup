from pathlib import Path
import hashlib,json,struct,time,os,secrets,sys,ipaddress,urllib.request,http.client
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
ROOT=Path(__file__).resolve().parents[1]
def image_info(data):
 if len(data)<4096 or len(data)>0x1f0000 or data[0]!=0xe9 or data[12:14]!=b'\x09\x00' or data[32:36]!=bytes.fromhex('3254cdab'):
  raise ValueError('Expected a G2 ESP32-S3 application image')
 version=data[48:80].split(b'\0')[0].decode('ascii')
 if not version.endswith('-g2') or data[80:112].split(b'\0')[0]!=b'trail_car' or b'/api/ota\0' not in data:
  raise ValueError('Wrong project or missing OTA support')
 if data[23]!=1 or hashlib.sha256(data[:-32]).digest()!=data[-32:]:
  raise ValueError('Invalid IDF image digest')
 return version
def packet(data,key,nonce):
 g=AESGCM(key)
 prefix=secrets.token_bytes(8)
 meta=struct.pack('<I',len(data))+hashlib.sha256(data).digest()
 body=bytearray(prefix+meta)
 for i in range(0,len(data),4096):
  iv=prefix+struct.pack('<I',i//4096)
  body.extend(g.encrypt(iv,data[i:i+4096],nonce+meta))
 return body
def push(ip):
 ip=ipaddress.IPv4Address(ip)
 if not ip.is_private or ip.is_loopback or ip.is_unspecified:raise ValueError('Expected the car LAN IP')
 op=urllib.request.build_opener(urllib.request.ProxyHandler({}))
 def read(path):
  with op.open('http://'+str(ip)+'/api/'+path,timeout=4) as r:return json.load(r)
 def config():return {p['key']:p['value'] for p in read('config')['params']}
 data=(ROOT/'firmware/trail_car.bin').read_bytes()
 version=image_info(data)
 key=(Path(os.environ['LOCALAPPDATA'])/'CodexIoT/g2-ota-local.key').read_bytes()
 initial=config()
 info=read('ota')
 if info['trial'] or info['slot'] not in ('ota_0','ota_1'):raise RuntimeError('Current slot unconfirmed')
 print('LAN',ip,info['slot'],info['version'],'->',version,'bytes',len(data),flush=True)
 body=packet(data,key,bytes.fromhex(info['nonce']))
 conn=http.client.HTTPConnection(str(ip),timeout=125)
 try:
  conn.request('POST','/api/ota',body,{'Content-Type':'application/octet-stream','Connection':'close'})
  res=conn.getresponse()
  if res.status!=200 or res.read()!=b'restarting':raise RuntimeError('Upload rejected '+str(res.status))
 finally:conn.close()
 print('Digest accepted, waiting for boot verification',flush=True)
 stop=time.monotonic()+50
 while time.monotonic()<stop:
  time.sleep(1)
  try:
   status=read('status'); new=read('ota')
   if new['trial'] or not status['ready'] or status['firmware']!=version or new['version']!=version or new['slot']==info['slot']:continue
   if new.get('elf')!=data[176:208].hex():raise RuntimeError('Unexpected running build')
   params=config()
  except (OSError,ValueError,http.client.HTTPException):continue
  if initial!=params:raise RuntimeError('Saved parameters changed')
  print('PASS',new['slot'],new['version'],'trial',new['trial'],'state',status['state'],'parameters',len(initial),'encoders',status['encoders'],'imu',status['imu'])
  return
 raise RuntimeError('Boot not confirmed. Check the current LAN IP and running version before retrying.')
if __name__=='__main__':
 if len(sys.argv)!=2:raise SystemExit('Usage: python tools/push_ota.py CAR_LAN_IP')
 push(sys.argv[1])
