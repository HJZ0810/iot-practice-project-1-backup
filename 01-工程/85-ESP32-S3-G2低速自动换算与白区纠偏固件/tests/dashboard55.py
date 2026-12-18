import json,copy
exec(open("tests/dashboard46.py",encoding="utf8").read().split('def route')[0])
geo=json.load(open(sys.argv[2],encoding='utf8'))
base=geo['marks']=dict(start=250,revision=8,patches=[dict(mm=x,kind=k)for x,k in zip([2750,7700,5250],'ABC')])
src=src.replace("  return view;\n}","  if(isTarget)window.testMarks=()=>({marks,coords:handles().map(h=>at(h.mm)),at:[at(7050),at(7770),at(5570),at(9840),at(2750),at(5250)]});return view;\n}")
def route(r):
 url=r.request.url
 if url.endswith('/trail-car/'):return r.fulfill(body=src,content_type='text/html; charset=utf-8')
 if url.endswith('/api/courses'):return r.fulfill(json=[dict(id=13,name='真实赛道2',verified=True,length_mm=9900)])
 if url.endswith('/api/course-map/13'):return r.fulfill(json=geo)
 if url.endswith('/api/course-marks/13'):
  val=json.loads(r.request.post_data);posted.append(val)
  if conflict:return r.fulfill(status=409,body='标记已变更')
  assert val['revision']==geo['marks']['revision']
  val['revision']+=1;geo['marks']=val;return r.fulfill(json=val)
 if url.endswith('/api/config'):
  if r.request.method=='POST':
   data=parse_qs(r.request.post_data)
   for p in cfg['params']:p['value']=int(data[p['key']][0])
   cfg['revision']+=1
   return r.fulfill(body='OK')
  return r.fulfill(json=cfg)
 return r.fulfill(status=503)
src46=open('tests/dashboard46.py',encoding='utf8').read()
init=src46.split("page.evaluate('''")[1].split("'''")[0].replace('latest={epoch','latest={firmware:"1.6.55-g2",prepan:[0,0],ir_burst:[0,0],ir_codes_v2:true,map_marks:true,pan_deg:[45,45],epoch')
with sync_playwright() as p:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))
 browser=p.chromium.launch(executable_path=str(exe));errs=[]
 for w,h,dpr in [(390,844,2),(1536,1024,1.5),(320,780,2)]:
    geo['marks']=copy.deepcopy(base);posted=[];conflict=False
    cfg=dict(revision=1,params=[dict(key='pan_'+s+'_deg',value=45)for s in ('left','right')])
    page=browser.new_page(viewport={'width':w,'height':h},device_scale_factor=dpr,has_touch=True)
    page.on('pageerror',lambda e:errs.append(str(e)));page.route('**/*',route);page.goto('http://localhost/trail-car/')
    page.set_default_timeout(2600)
    run=page.evaluate
    run(init)
    page.click('button[data-page=target]')
    assert run('targetCourse.value')=='13' 
    page.wait_for_selector('#targetMap.editing')
    page.wait_for_timeout(300)
    assert run('testMarks().marks')==base and not posted
    assert run('targetMap.selection(13)')=='13:8'
    assert run('targetSpeed.value')=='70'
    assert run('!localReady() && latest.ready && latest.firmware==="1.6.55-g2"')
    run('window.noLan=[];window.keepCommand=command;command=async (...args)=>noLan.push(args);void 0')
    run('start("target",1401,256)')
    assert run('noLan.length===0 && transient.includes("局域网")')
    run('command=keepCommand;void 0')
    run('window.holdLocal=localRequest;window.lanCalls=[];localRequest=async(path,o)=>lanCalls.push([path,o.body]);lanEnabled=true;laneIp="127.0.0.1";localKey="mock";directState={lan_control:true};directAt=Date.now()')
    run('start("target",1401,264,13)')
    assert run('lanCalls')==[['/api/command','target,70,1401,264,M1:9900:2500:7450:5000']],run('lanCalls')
    run('latest.latency=[2,5000,770,1050,1024,0,0,1000];updateView()')
    assert run('targetLatency.textContent.includes("0.77 ms") && timing.textContent.includes("1.05 ms")')
    run('delete latest.latency;updateView()')
    page.locator('.target-setup').screenshot(path=shots/('02-setup-'+str(w)+'.png'))
    run('start("target",1201,256)')
    assert run('lanCalls[1][1]')=='target,70,1201,256'
    run('localRequest=holdLocal;directState=undefined;laneIp="";localKey="";updateView()')
    page.locator('#targetPanel').screenshot(path=shots/('02-LAN-'+str(w)+'.png'))
    print('PASS',w,'no cloud launch without LAN',flush=True)

    def button(s):page.locator('#targetEditor').get_by_role('button',name=s,exact=True).click()
    def cap(sel,name):
     page.wait_for_timeout(260)
     page.locator(sel).screenshot(path=shots/(name+'.png'))
     assert run('document.documentElement.scrollWidth<=innerWidth')
    run('targetWait.checked=true;irBurst.checked=true;irBurst.onchange()')
    assert run('targetWait.checked && targetWait.disabled && burstHint.textContent.includes("−3°")')
    for speed in [50,80,90,100]:
     run('window.starts=[];start=async(...args)=>starts.push(args);targetSpeed.value='+str(speed)+';startTarget.onclick()')
     call=run('starts[0]')
     assert (call[1]-1000)//4==speed and call[2]&576==576 and call[3]==13,call
    run('irBurst.checked=false;irBurst.onchange();prepan.checked=true;prepan.onchange()')
    assert run('!targetWait.checked && targetWait.disabled && targetWait.closest("label").hidden && prepanHint.textContent.includes("入弯")')
    run('startTarget.onclick()')
    assert run('starts[1][2]===264'),run('starts')
    page.select_option('#targetCourse','0')
    run('startTarget.onclick()')
    assert run('starts[2][2]===256 && starts[2][3]===undefined')
    page.select_option('#targetCourse','13')
    page.wait_for_selector('#targetMap.editing')
    page.wait_for_timeout(200)
    button('四边居中')
    state=run('testMarks()');print(w,state,flush=True)
    center=dict(revision=8,start=250,patches=[dict(kind=k,mm=m)for k,m in zip('ABC',[7700,2750,5250])])
    assert state['marks']==center
    cap('#targetPanel','02-map-'+str(w))
    def drag(i,to):
     page.locator('#targetMap').scroll_into_view_if_needed();page.wait_for_timeout(100)
     box=page.locator('#targetMap').bounding_box()
     s=run('testMarks()')
     x,y,_=s['coords'][i];u,v,_=s['at'][to]
     if w==390:
      cd=page.context.new_cdp_session(page)
      for kind,points in [('touchStart',[dict(x=box['x']+x,y=box['y']+y)]),('touchMove',[dict(x=box['x']+u,y=box['y']+v)]),('touchEnd',[])]:
       cd.send('Input.dispatchTouchEvent',dict(type=kind,touchPoints=points))
      cd.detach()
     else:
      page.mouse.move(box['x']+x,box['y']+y);page.mouse.down()
      page.mouse.move(box['x']+u,box['y']+v,steps=12);page.mouse.up()
     page.wait_for_timeout(160)
    drag(3,4)
    assert run("testMarks().marks.patches.map(p=>p.mm)")==[7700,5250,2750],run("testMarks()")
    button('四边居中');page.wait_for_timeout(200)
    drag(3,0)
    assert abs(run('testMarks().marks.patches[2].mm')-7050)<40,run('testMarks()')
    drag(3,2);drag(3,5);assert run('testMarks().marks')==center,run('testMarks()')
    drag(0,3);assert abs(run('testMarks().marks.start')-9840)<45
    drag(1,0);drag(2,2)
    assert abs(run('testMarks().marks.patches[0].mm')-7050)<45
    assert abs(run('testMarks().marks.patches[1].mm')-5570)<45
    assert not posted
    page.click('#targetPanel .rotate-map');page.wait_for_timeout(250)
    before=run('testMarks().marks')
    conflict=True;button('保存标记');page.wait_for_timeout(300)
    assert geo['marks']==base and len(posted)==1
    conflict=False;button('保存标记');page.wait_for_timeout(300)
    before['revision']=9
    assert geo['marks']==before and run('targetMap.selection(13)')=='13:9'
    run('targetMap.load(13,true)');page.wait_for_timeout(200)
    assert run('testMarks().marks')==before
    run('localStorage.removeItem("map-landscape-13")')
    geo['marks']=dict(start=None,revision=0,patches=[])
    run('targetMap.load(13,true)');page.wait_for_timeout(200)
    center['revision']=0
    assert run('testMarks().marks')==center and len(posted)==2
    geo['marks']=dict(start=9474,revision=2,patches=[dict(kind='B',mm=5427)])
    button('重新载入');page.wait_for_timeout(240)
    assert run('testMarks().marks.start===9474 && testMarks().marks.patches.length===3 && testMarks().marks.patches[0].mm===5427')
    run('targetMap.setRunning(true)');assert run('$("targetEditor").hidden && !$("targetMap").classList.contains("editing")')
    run('targetMap.setRunning(false);$("fixedIr").checked=false;updateView()')
    page.fill('#panLeftDeg','30');page.fill('#panRightDeg','36')
    def pan():return run('Array.from(document.querySelectorAll("[data-servo^=pan]"),x=>x.textContent)')
    assert pan()==['左 45°','中','右 45°'],pan()
    page.click('#savePan');page.wait_for_timeout(260);page.click('button[data-page=manual]')
    assert pan()==['左 30°','中','右 36°'],pan()
    for i in [-1,0,1]:page.click(f'[data-servo="pan,{i}"]')
    assert run('calls')==[['pan',str(i),0] for i in [-1,0,1]],run('calls')
    if w==390:cap('#manual .direction:has([data-servo="pan,1"])','03-pan')
    assert not errs,errs
    print('PASS',w,'saved/default/partial/drag/snap/wrap/rotate/conflict/running/pan',flush=True)
    page.close()
 browser.close()
