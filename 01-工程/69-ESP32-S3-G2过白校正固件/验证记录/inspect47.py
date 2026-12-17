import json
m=json.load(open("geo.json"));print(m.keys(),m["sections"],m["marks"]);print(m["points"][::10]);print(open('packet.txt').read()[:425])
d=json.load(open("samples.json"))
for i,r in enumerate(d):
 if r['state']=='target' and i<550:
  rows=list(reversed(d[:i]))[:next((j for j,y in enumerate(reversed(d[:i]))if y['state']in ('braking','idle','target')),80)]
  if rows:
   print(i,r['ms'],rows[0]['req'],rows[0]['map'],rows[-1]['mm'],len(rows),d[i-1-len(rows)]['reason'])
   print([(x['ms']-r['ms'],x['mm'],x['track'],x['gz'],x['steer_us'],x['phase'],x['flags']&16)for x in rows if x['track']==0 or x['mm'] and 7000<x['mm']<8700][-10:])
