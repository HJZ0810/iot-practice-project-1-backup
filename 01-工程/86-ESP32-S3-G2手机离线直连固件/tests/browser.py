"""Local browser integration checks. All HTTP routes, including OTA, are simulated."""
from pathlib import Path
import sys, os, re
from urllib.parse import urlsplit,parse_qs
from playwright.sync_api import sync_playwright

shots=Path(sys.argv[1])
shots.mkdir(exist_ok=True,parents=True)
src=Path('web/dashboard.html').read_text(encoding='utf8')
csp=re.search(r'"Content-Security-Policy","(.*?)"',Path('main/setup_web.c').read_text(encoding='utf8'))[1]
board='021122334455'
other='021122667788'
key='ab'*16
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from threading import Thread
class Receiver(BaseHTTPRequestHandler):
 def do_POST(self):
  global flashed
  blob=self.rfile.read(int(self.headers['Content-Length']))
  assert self.path=='/api/ota' and self.headers['Content-Type']=='application/octet-stream'
  assert self.headers['X-G2-Board']==current and self.headers['X-G2-Key']==key and blob==app
  flashed=True
  self.send_response(200)
  self.send_header('Content-Type','application/json')
  self.end_headers()
  self.wfile.write(b'{"reboot":true}')
server=ThreadingHTTPServer(('127.0.0.1',0),Receiver)
Thread(target=server.serve_forever,daemon=True).start()
base='http://127.0.0.1:'+str(server.server_port)+'/'
url=base+'?car='+board+'#key='+key
version="1.6.64-g2-offline"
app=Path('firmware/g2_offline.bin').read_bytes()
status=dict(epoch=70,api_version=2,drive_v2=[0,0,0],uturn=[0,0],tail_stop=[250,35,0,2],state='idle',task=[0,0,0,0,0,0,1],observed=[0,0,-1,-1,-1,1,300,53,0],encoders=3,ready=True,can_preview=True,requested_speed=70,track_ai=True,track_differential=True,course=[0,0,0,0],position=[0,0,0],nav=[0,0,0],timing=[0,0,0],laps=[],steer=1780,pan=1500,path=[0,0,0,-1,0,0],imu=[2,0,0,0],track=24,line_width=2,steer_pct=0,duty=[0,0],firmware=version,finish_extra_cm=80,exit_shot_cm=2,exit_second_cm=13,exit_angles=[80,95],exit_shot=0,prepan=[0,0],ir_burst=[0,0],ir_codes_v2=True,map_marks=True,pan_deg=[30,30],sta_ip='192.168.43.20',auto_laps=2,lan_control=True,splits=[])
fields={'pan_left_deg':30,'pan_right_deg':30,'exit_min_deg':80,'exit_max_deg':95,'exit_second_cm':13,'finish_extra_cm':80,'exit_shot_cm':2}
def route(r):
 global flashed
 req=r.request
 path=urlsplit(req.url).path
 assert req.url.startswith(base)
 if path=='/':
  return r.fulfill(body=src,headers={"Content-Security-Policy":csp},content_type="text/html; charset=utf-8")
 if path=='/api/identity':
  return r.fulfill(json=dict(id=current,version=version,elf=app[176:208].hex() if flashed else '0'*64,verified=flashed))
 if req.headers.get('x-g2-board')!=current or req.headers.get('x-g2-key')!=key:
  return r.fulfill(status=403,body='控制码不匹配')
 if path=='/api/status':return r.fulfill(json=status)
 if path=='/api/config':
  if req.method=='POST':
   data=parse_qs(req.post_data)
   assert int(data['revision'][0])==cfg['revision']
   for p in cfg['params']:
    if p['key'] in data:p['value']=int(data[p['key']][0])
   cfg['revision']+=1
   return r.fulfill(body="OK")
  return r.fulfill(json=cfg)
 if path=='/api/command':
  calls.append(req.post_data)
  return r.fulfill(body="OK")
 if path=='/api/ota':
  return r.continue_()
 errors.append(req.url)
 return r.abort()

with sync_playwright() as pw:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'),None) if 'LOCALAPPDATA' in os.environ else None
 browser=pw.chromium.launch(executable_path=str(exe) if exe else None)
 for width,height in [(390,844),(320,780),(1440,950)]:
  current=board
  errors=[];calls=[];flashed=False
  cfg=dict(revision=1,params=[dict(key=k,value=v,label=k,min=0,max=500,unit='cm',group='lap') for k,v in fields.items()])
  page=browser.new_page(viewport=dict(width=width,height=height),device_scale_factor=2,has_touch=True)
  page.set_default_timeout(4000)
  def wait_until(expr):
   for _ in range(80):
    if page.evaluate(expr):return
    page.wait_for_timeout(50)
   raise AssertionError(expr)
  page.on("pageerror",lambda e: (print(e.stack,flush=True),errors.append(str(e))))
  page.route("**/*",route)
  page.goto(url)
  wait_until('globalThis.document.getElementById("link").dataset.online==="true"')
  assert key not in page.url
  def snap(name):
   page.wait_for_timeout(180)
   assert page.evaluate("document.documentElement.scrollWidth<=innerWidth+1"),(width,name)
   page.screenshot(path=shots/f'{name}-{width}.png')
  def go(v):page.click('[data-page="'+v+'"]')
  snap('race')
  page.click('#startRace')
  page.wait_for_timeout(120)
  assert calls[-1].startswith('race,'),calls
  page.click('#stop')
  go('target')
  page.wait_for_selector('#targetMap.editing')
  page.click('#exitShot')
  page.locator('#targetPanel').screenshot(path=shots/f'marks-{width}.png')
  page.evaluate('scrollTo(0,0)')
  snap('target')
  page.click('#startTarget')
  page.wait_for_timeout(120)
  assert calls[-1].startswith('target,') and ',M1:9900:' in calls[-1], calls
  page.locator('#targetEditor').get_by_text('四边居中',exact=True).click()
  page.locator('#targetEditor').get_by_text('保存标记',exact=True).click()
  assert page.evaluate("JSON.parse(localStorage.getItem(prefixKey+planKey)).patches.length===3")
  go('manual')
  snap('manual')
  page.locator('#forward').press('Space')
  page.wait_for_timeout(200)
  assert any(x.startswith("move,") for x in calls) and calls[-1]=='stop',calls
  go('settings')
  wait_until('!document.getElementById("exitDistance").disabled')
  snap('settings')
  page.click('#exitDistance + button')
  page.click('#exitSave')
  wait_until('document.getElementById("exitResult").textContent.includes("已保存")')
  assert cfg['revision']==2
  go('update')
  page.set_input_files('#otaFile',dict(name='bad.bin',mimeType='application/octet-stream',buffer=b'x'*4096))
  wait_until('document.getElementById("otaState").textContent.includes("请选择")')
  assert page.is_disabled('#otaStart')
  page.set_input_files('#otaFile','firmware/g2_offline.bin')
  wait_until('!document.getElementById("otaStart").disabled')
  snap('upgrade')
  status.update(ready=False,state='follow')
  wait_until('document.getElementById("otaStart").disabled')
  status.update(ready=True,state='idle')
  page.click("#otaStart")
  wait_until('document.getElementById("otaState").textContent.includes("升级完成")')
  assert flashed
  page.goto(base+'?car='+board+'&update=1#key='+key)
  page.wait_for_selector('#update')
  page.goto(base+'?car='+board+'#key='+'cd'*16)
  page.wait_for_selector('#accessNote')
  assert page.is_disabled('#stop')
  current=other
  page.goto(base+'?car='+other+'#key='+key)
  wait_until('document.getElementById("link").dataset.online==="true"')
  assert page.evaluate("storage.getItem(planKey)===null")
  page.goto(base)
  page.wait_for_selector('#accessNote')
  page.goto(url)
  page.wait_for_selector('#accessNote')
  assert page.is_disabled('#stop') and page.is_disabled('#startTarget')
  snap('mismatch')
  assert not errors, errors
  print("PASS",width,"offline only, race, target, manual, settings, invalid/active/valid OTA, wrong board",flush=True)
  page.close()
 browser.close()
server.shutdown()
