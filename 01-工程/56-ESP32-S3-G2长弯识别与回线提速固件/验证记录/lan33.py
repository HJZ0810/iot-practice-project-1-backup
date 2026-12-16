from pathlib import Path
import sys,os,json,urllib.request as u
from playwright.sync_api import sync_playwright
base=Path(__file__).resolve().parent
shots=Path.home()/'Pictures/Agent截图/物联网实训-Codex/1.6.33-G2'
shots.mkdir(parents=True,exist_ok=True)
ip=(base/'board_ip.txt').read_text().strip()
origin='https://iot.luo-jin-ai.com'
url=origin+'/trail-car/'
body=Path(sys.argv[1]).read_text(encoding='utf8')
h=u.build_opener(u.ProxyHandler({}))
with h.open(u.Request('http://'+ip+'/api/lan-status',headers={'Origin':origin}),timeout=3) as r:
 s=json.load(r)
print('physical LAN',s['firmware'],s['state'],s['sta_ip'],s['lan_control'])
assert s['sta_ip']==ip and s['state']=='idle'
err=[]; writes=[];measure=[];docs=[]
def route(r):
 q=r.request;path=q.url
 if q.method!='GET':
  writes.append(q.method);return r.abort()
 if path==url:
  docs.append(1)
  html=body.replace('name="trail-lan-address" content=""',f'name="trail-lan-address" content="{allowed}"')
  if paired:html=html.replace('name="trail-access" content="guest"','name="trail-access" content="paired"')
  return r.fulfill(body=html,content_type='text/html; charset=utf-8',headers={'Content-Security-Policy':f"default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self' http://{allowed}; base-uri 'none'"})
 if path==url+'api/status':return r.fulfill(json=s)
 if path==url+'api/courses':return r.fulfill(json=[])
 if path==url+'api/lan-key':return r.fulfill(status=503)
 if path==url+'api/log':return r.fulfill(body='')
 return r.fulfill(status=503)
with sync_playwright() as p:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))
 b=p.chromium.launch(executable_path=str(exe));print(b.version)
 for mode in ['allow','deny','guest','changed']:
  paired=mode!='guest'
  allowed='192.168.137.150' if mode=='changed' else ip
  ctx=b.new_context(viewport={'width':1440,'height':900},device_scale_factor=2)
  if mode!='deny':ctx.grant_permissions(['local-network-access'],origin=origin)
  page=ctx.new_page(); page.set_default_timeout(5200)
  page.on('pageerror',lambda e:err.append(str(e)))
  page.on('response',lambda r:measure.append(r.status) if r.url.startswith('http://'+ip+'/api/lan-status') else None)
  page.route(origin+'/**',route)
  def until(expr):
   for i in range(55):
    if page.evaluate(expr):return
    page.wait_for_timeout(100)
   raise AssertionError([expr,err,page.locator('#lanInfo').text_content()])
  n=len(measure);ndoc=len(docs)
  page.goto(url)
  if mode=='allow':
   until('usingLan && !!directState && !document.getElementById("ai").checked')
   assert len(measure)>n
   print('initial',page.locator('#lanInfo').inner_text(),page.locator('#link').inner_text())
   page.evaluate('$("lan").click()');page.wait_for_timeout(900)
   assert page.evaluate('!usingLan && !lanEnabled && !autoLan')
   page.reload();until('usingLan && !!directState')
   print('refresh',page.locator('#lanInfo').inner_text())
   page.evaluate('window.dispatchEvent(new Event("online"))')
   page.wait_for_timeout(460)
   assert page.evaluate('usingLan')
   page.evaluate('document.getElementById("lan").closest("section").id').strip()
   page.evaluate('go($("lan").closest("section").id)')
   page.wait_for_timeout(260);page.locator('#lan').scroll_into_view_if_needed()
   page.screenshot(path=shots/'01-测试页面实车直读.png')
  elif mode=='deny':
   until('lanFailures>=2 && !usingLan && !!latest')
   print('denied',page.locator('#lanInfo').inner_text())
   ctx.grant_permissions(['local-network-access'],origin=origin)
   page.evaluate('window.dispatchEvent(new Event("online"))')
   until('usingLan')
   print('reconnected after permission and online event')
  elif mode=='guest':
   page.wait_for_timeout(800);assert len(measure)==n and page.evaluate('!lanEnabled && !paired')
   print('guest no probe')
  else:
   page.wait_for_timeout(1600)
   assert len(docs)==ndoc+2 and len(measure)==n,(len(docs)-ndoc,len(measure)-n)
   print('changed address refreshed once')
  print('errors',err)
  assert not err and not writes
  ctx.close()
 b.close()
print('PASS',len(measure),'real LAN status responses with paired relay fixture, no actuator writes')
