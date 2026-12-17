import sqlite3,sys,json
from pathlib import Path
sys.path.insert(0,str(Path.cwd()/'cloud'))
from relay import Relay,LiveFit,Condition,deque
r=Relay.__new__(Relay)
r.condition=Condition()
r.live_fit=LiveFit()
r.boot=None
r.pending={}
r.queue=deque()
r.latest_keep=None
r.db=sqlite3.connect(':memory:')
for table in ['logs','ir_events']:
 r.db.execute(f'create table {table}(boot,seq,received,payload)')
def send(ver,seq):
 live=dict(firmware=ver,path=[1,seq*4,0],state='follow',ready=False,task=[2,0,seq])
 reply=r.accept(4,0,0,b'',json.dumps(live).encode(),[(seq,b'{"event":"ir_ack"}')],live=live)
 assert not reply and json.loads(r.snapshot)==live
send('1.6.48-g2',1)
assert r.live_fit.samples
for i in range(2,5002):send('1.6.49-g2' if i<=2500 else '1.6.50-g2' if i<=3000 else '1.6.51-g2' if i<3500 else '1.6.52-g2' if i<4200 else '1.6.53-g2' if i<=4600 else '1.6.60-g2',i)
assert not r.live_fit.samples and not r.live_fit.times
assert all(r.db.execute(f'select count(*) from {t}').fetchone()==(1,)for t in ['logs','ir_events'])
print("PASS 5000 current snapshots, 0 stored events, 0 stored replies, 0 trajectory points, older history retained")
send('1.6.48-g2',5002)
assert r.live_fit.samples and r.db.execute("select count(*) from logs").fetchone()==(2,)
print("PASS prior firmware control case still stores events")
