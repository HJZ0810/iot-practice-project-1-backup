"""Encrypt a G2 app for the parked board's advertised challenge, on the build PC."""
from pathlib import Path
import hashlib
import json
import os
import sys
from push_ota import packet, image_info, ROOT

def generate(beacon,output):
    if beacon['board']!='d40592482b14' or beacon['slot'] not in ('ota_0','ota_1'):
        raise ValueError('Unexpected board')
    nonce=bytes.fromhex(beacon['nonce'])
    if len(nonce)!=16:raise ValueError('Invalid challenge')
    image=(ROOT/'firmware/trail_car.bin').read_bytes()
    version=image_info(image)
    elf=image[176:208].hex()
    if elf==beacon['elf']:raise ValueError('Already running this image')
    if b'?ota=1' not in image:raise ValueError('Server update receiver missing from candidate')
    key=(Path(os.environ['LOCALAPPDATA'])/'CodexIoT/g2-ota-local.key').read_bytes()
    data=nonce+packet(image,key,nonce)
    output.write_bytes(data)
    return dict(version=version,elf=elf,bytes=len(image),sha=hashlib.sha256(data).hexdigest())

if __name__=='__main__':
    print(json.dumps(generate(json.loads(Path(sys.argv[1]).read_text(encoding='utf-8-sig')),Path(sys.argv[2]))))
