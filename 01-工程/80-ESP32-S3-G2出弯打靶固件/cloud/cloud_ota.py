"""One-board encrypted OTA mailbox. Only the device route and server manager use it."""
import json
import os
import re
from pathlib import Path
from threading import Lock
from time import time
import hashlib

BOARD="d40592482b14"
MAX_BODY=0x200000


class Mailbox:
    def __init__(self,root):
        self.root=Path(root)
        self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
        self.lock=Lock()
        self.beacon=None
        self.offer=self.root/"pending.bin"

    def announce(self,raw):
        parts=raw.split()
        if len(parts)!=5:return False
        board,nonce,version,slot,elf=parts
        if (board!=BOARD or not re.fullmatch("[0-9a-f]{32}",nonce) or
            not re.fullmatch("[0-9A-Za-z.-]{1,28}-g2",version) or slot not in ("ota_0","ota_1")
            or not re.fullmatch("[0-9a-f]{64}",elf)):
            return False
        with self.lock:
            obj=dict(board=board,nonce=nonce,version=version,slot=slot,elf=elf,seen=int(time()))
            if self.beacon is None or self.beacon["nonce"]!=nonce or obj["seen"]-self.beacon["seen"]>=6:
                tmp=self.root/"beacon.tmp"
                tmp.write_text(json.dumps(obj),encoding="ascii")
                os.replace(tmp,self.root/"beacon.json")
                self.beacon=obj
            if not self.offer.exists():return False
            with self.offer.open("rb") as f:
                head=f.read(16)
            if time()-self.offer.stat().st_mtime>150 or head!=bytes.fromhex(nonce):
                self.offer.unlink(missing_ok=True)
                return False
            return True

    def fetch(self,raw):
        if not re.fullmatch(b"[0-9a-f]{32}",raw):return None
        with self.lock:
            if not self.beacon or self.beacon["nonce"].encode()!=raw or not self.offer.exists():
                return None
            st=self.offer.stat()
            if not (60<st.st_size<=MAX_BODY+16 and 0<=time()-st.st_mtime<=150):return None
            data=self.offer.read_bytes()
            if data[:16]!=bytes.fromhex(raw.decode()):return None
            # Leave the encrypted file until the next beacon rotates its nonce.
            # If interrupted before the board sees a body, it can retry.
            return data[16:]


def stage(root,src,sha):
    root=Path(root)
    info=json.loads((root/"beacon.json").read_text())
    if not 0<=time()-info["seen"]<=25 or info["board"]!=BOARD:
        raise ValueError("no recent idle car")
    data=Path(src).read_bytes()
    if (hashlib.sha256(data).hexdigest()!=sha or not 60<len(data)<=MAX_BODY+16
            or data[:16]!=bytes.fromhex(info["nonce"])):
        raise ValueError("invalid or expired package")
    import tempfile
    with tempfile.NamedTemporaryFile(dir=root,delete=False) as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
        tmp=Path(f.name)
    try:
        st=root.stat()
        os.chown(tmp,st.st_uid,st.st_gid)
        os.replace(tmp,root/"pending.bin")
    finally:
        tmp.unlink(missing_ok=True)


if __name__=="__main__":
    import sys
    stage("/var/lib/trail-car-diag/ota",*sys.argv[1:])
