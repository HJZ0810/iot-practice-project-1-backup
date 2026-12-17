import json,copy
exec(open("tests/dashboard46.py",encoding="utf8").read().split('def route')[0])
geo=json.load(open(sys.argv[2],encoding='utf8'))
base=geo['marks']=dict(start=250,revision=8,patches=[dict(mm=x,kind=k)for x,k in zip([2750,7700,5250],'ABC')])
src=src.replace("  return view;\n}","  if(isTarget)window.testMarks=()=>({marks,coords:handles().map(h=>at(h.mm)),at:[at(7050),at(7770),at(5570),at(9840),at(2750),at(5250)]});return view;\n}")
def route(r):
 url=r.request.url
 if url.endswith('/trail-car/'):return r.fulfill(body=src,content_type='text/html; charset=utf-8')
 if any(t in url for t in ['/api/course-map','/api/course-marks','/api/course-select','/api/course-packet']):errs.append(url);return r.fulfill(status=400)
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
   assert int(data['revision'][0])==cfg['revision']
   for p in cfg['params']:
    if p['key'] in data:p['value']=int(data[p['key']][0])
   cfg['revision']+=1
   return r.fulfill(body='OK')
  return r.fulfill(json=cfg)
 return r.fulfill(status=503)
src46=open('tests/dashboard46.py',encoding='utf8').read()
init=src46.split("page.evaluate('''")[1].split("'''")[0].replace('latest={epoch','latest={firmware:"1.6.61-g2",finish_extra_cm:80,exit_shot_cm:20,exit_second_cm:12,exit_angles:[85,95],exit_shot:0,prepan:[0,0],ir_burst:[0,0],ir_codes_v2:true,map_marks:true,pan_deg:[30,30],epoch')
with sync_playwright() as p:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))
 browser=p.chromium.launch(executable_path=str(exe));errs=[]
 for w,h,dpr in [(390,844,2),(1536,1024,1.5),(320,780,2)]:
    geo['marks']=copy.deepcopy(base);posted=[];conflict=False
    cfg=dict(revision=1,params=[dict(key='pan_'+s+'_deg',value=30)for s in ('left','right')])
    cfg['params']+=[dict(key=k,value=v,group='lap',min=0,max=500,label=k,unit='cm') for k,v in [('exit_min_deg',85),('exit_max_deg',95),('exit_second_cm',12),('finish_extra_cm',80),('exit_shot_cm',20)]]
    for field in cfg['params'][:2]:field.update(group='servo',min=0,max=135,label=field['key'],unit='°')
    page=browser.new_page(viewport={'width':w,'height':h},device_scale_factor=dpr,has_touch=True)
    page.on('pageerror',lambda e:errs.append(str(e)));page.route('**/*',route);page.goto('http://localhost/trail-car/')
    page.set_default_timeout(2600)
    run=page.evaluate
    run(init)
    page.click('button[data-page=target]')
    assert run('targetCourse.value')=='-1' and not page.locator('#targetCourse').is_visible() 
    page.wait_for_selector('#targetMap.editing')
    run('window.savedState=structuredClone(latest);latest.splits=[0,2135,0];latest.task=[2,1,2200,0,1,2,1];updateView()')
    def values():return run('Array.from(document.querySelectorAll("#clockNow b"),x=>x.textContent)')
    assert values()==['2.135','—','—','—']
    run('window.firstCell=clockNow.firstChild;latest.task[2]+=30;updateView()')
    assert run('firstCell===clockNow.firstChild')
    run('latest.splits=[6560,2135,4650];latest.task=[2,6,8685,1,2,1,1];latest.laps=[8685];updateView()')
    assert values()==['2.135','6.560','4.650','8.685'] and run('clockNow.innerText.includes("第一靶 · 右 B") && clockNow.innerText.includes("第二靶 · 左 A")')
    page.wait_for_timeout(250)
    page.locator('#targetClock').screenshot(path=shots/f'04-sim-clock-{w}.png')
    page.screenshot(path=shots/f'04-sim-view-{w}.png')
    run('latest.task[6]=2;latest.splits.push(11000,15000,13000);updateView()')
    assert values()==['11.000','15.000','13.000','—'] and run('!clockHistory.hidden && clockPast.innerText!==undefined && clockPast.textContent.includes("8.685") && clockNow.innerText.includes("第一靶 · 左 A")')
    assert run('document.documentElement.scrollWidth<=innerWidth')
    run('latest=savedState;latest.splits=[];updateView()')
    assert values()==['—']*4
    print('PASS',w,'timing in arrival order, partial, completed, cache, multi, reset',flush=True)

    page.wait_for_timeout(300)
    assert run('targetMap.hints(-1)')=='M1:9900:7450:2500:5000'
    assert run('targetSpeed.value')=='70'
    assert run('!localReady() && latest.ready && latest.firmware==="1.6.61-g2"')
    run('window.noLan=[];window.keepCommand=command;command=async (...args)=>noLan.push(args);void 0')
    run('start("target",1401,256)')
    assert run('noLan.length===0 && transient.includes("局域网")')
    run('command=keepCommand;void 0')
    page.click('button[data-page=settings]')
    page.wait_for_function('!exitDistance.disabled && !loadConfig.disabled')
    assert run('exitDistance.value==="20" && finishDistance.value==="80" && exitSave.disabled && document.querySelectorAll("[name=exit_shot_cm]").length===1')
    assert run('exitCard.getBoundingClientRect().top>=finishCard.getBoundingClientRect().bottom')
    for value in ['201','-1','1.5','']:
        page.fill('#exitDistance',value);assert run('!exitDistance.checkValidity()')
    assert run('exitLow.value==="85" && exitHigh.value==="95" && exitHelp.textContent.includes("入弯前")')
    page.fill('#exitLow','97')
    assert run('exitSave.disabled && !exitHigh.checkValidity()')
    page.fill('#exitLow','80')
    page.fill('#exitHigh','151')
    assert run('!exitHigh.checkValidity()')
    page.fill('#exitHigh','96')
    assert run('exitSecond.value==="12" && !exitSecond.disabled && exitHelp.textContent.includes("跳过白区") && exitHelp.textContent.includes("提前快转") && document.querySelectorAll("[name=exit_second_cm]").length===1')
    for value in ['201','-1','1.5','']:
        page.fill('#exitSecond',value);assert run('!exitSecond.checkValidity()')
    page.fill('#exitSecond','13')
    page.fill('#exitDistance','0')
    page.click('#exitSave')
    page.wait_for_function('exitResult.textContent.includes("已保存")')
    assert cfg['params'][-1]['value']==0 and [p['value'] for p in cfg['params'][2:4]]==[80,96] and cfg['params'][-2]['value']==80
    assert cfg['params'][-3]['value']==13
    run('latest.exit_shot_cm=0;latest.exit_second_cm=13;latest.exit_angles=[80,96];updateView()')
    page.fill('#exitHigh','95')
    page.fill('#exitDistance','2')
    page.click('#exitSave')
    page.wait_for_function('exitResult.textContent.includes("已保存")')
    assert cfg['params'][-3]['value']==13 and cfg['params'][-1]['value']==2
    run('latest.exit_shot_cm=2;latest.exit_angles=[80,95];updateView();window.scrollTo(0,0)')
    page.wait_for_timeout(200)
    assert run('document.documentElement.scrollWidth<=innerWidth')
    page.screenshot(path=shots/f'02-settings-{w}.png')
    page.locator('#exitCard').screenshot(path=shots/f'02-distance-{w}.png')
    assert run('Array.from(document.querySelectorAll("#exitCard,#exitControls,#finishCard")).every(el=>el.scrollWidth<=el.clientWidth+1)')

    page.click('button[data-page=target]')
    run('window.holdLocal=localRequest;window.lanCalls=[];localRequest=async(path,o)=>lanCalls.push([path,o.body]);lanEnabled=true;laneIp="127.0.0.1";localKey="mock";directState={lan_control:true};directAt=Date.now()')
    run('prepan.checked=true;prepan.onchange();exitShot.checked=true;exitShot.onchange()')
    assert run('!prepan.checked && !irBurst.checked && !targetWait.checked && exitHint.textContent.includes("80–95° · 2 / 13 厘米")')
    run('latest.imu[0]=1;updateView()')
    assert run('startTarget.disabled')
    run('latest.imu[0]=2;updateView();targetSpeed.value="100";startTarget.onclick()')
    assert len(run('lanCalls'))==1 and run('lanCalls[0][1]').endswith(',272,M1:9900:7450:2500:5000'),run('lanCalls')
    run('latest.ready=false;latest.state="follow";latest.task=[2,0,200,0,0,0,1];latest.exit_shot=1;updateView()')
    assert run('exitShot.checked && exitShot.disabled && exitDistance.disabled && exitSecond.disabled')
    run('latest.ready=true;latest.task=[0,0,0,0,0,0,1];latest.state="idle";latest.exit_shot=0;updateView()')
    assert run('exitRow.scrollWidth<=exitRow.clientWidth+1')
    page.locator('.target-setup').screenshot(path=shots/f'03-early-{w}.png')
    run('irBurst.checked=true;irBurst.onchange()')
    assert run('!exitShot.checked')
    run('exitShot.checked=true;exitShot.onchange();prepan.checked=true;prepan.onchange()')
    assert run('!exitShot.checked && !irBurst.checked')
    run('directAt=Date.now();lanCalls.length=0;prepan.checked=false;prepan.onchange()')
    print('PASS',w,'range, two distance save/readback including zero, independent finish, gyro, launch and exclusive mode')
    run('start("target",1401,264,-1)')
    assert run('lanCalls')==[['/api/command','target,70,1401,264,M1:9900:7450:2500:5000']],run('lanCalls')
    run('latest.latency=[2,5000,770,1050,1024,0,0,1000];updateView()')
    assert run('targetLatency.textContent.includes("0.77 ms") && timing.textContent.includes("1.05 ms")')
    run('delete latest.latency;updateView()')
    page.locator('.target-setup').screenshot(path=shots/('04-setup-'+str(w)+'.png'))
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
     assert (call[1]-1000)//4==speed and call[2]&576==576 and call[3]==-1,call
    run('prepan.checked=true;prepan.onchange()')
    assert run('!targetWait.checked && targetWait.disabled && targetWait.closest("label").hidden && prepanHint.textContent.includes("入弯")')
    run('startTarget.onclick()')
    assert run('starts[1][2]===264'),run('starts')
    assert run('!irBurst.checked')
    run('irBurst.checked=true;irBurst.onchange()')
    assert run('!prepan.checked && targetWait.checked')
    run('prepan.checked=true;prepan.onchange()')
    assert run('!irBurst.checked && !targetWait.checked')
    print('PASS',w,'prepan and stationary burst mutually exclusive')
    cap('#targetPanel','02-map-'+str(w))
    page.screenshot(path=shots/('03-page-'+str(w)+'.png'),full_page=True)
    center=run('testMarks().marks')
    assert run('!document.body.innerText.includes("真实赛道2")')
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
    assert run('testMarks().marks.patches.map(p=>p.mm)')==[7700,5250,2750],run('testMarks()')
    button('重新载入');page.wait_for_timeout(150)
    assert run('testMarks().marks')==center
    drag(3,0)
    assert abs(run('testMarks().marks.patches[2].mm')-7050)<45,run('testMarks()')
    before=run('testMarks().marks')
    button('保存标记');page.wait_for_timeout(180)
    run('targetMap.load(-1,true)');page.wait_for_timeout(150)
    assert before==run('testMarks().marks') and not posted
    page.click('#targetPanel .rotate-map');page.wait_for_timeout(150)
    assert run('targetMap.hints(-1)').endswith(':'+str(before['patches'][2]['mm']-250))
    run('targetMap.setRunning(true)');assert run('$("targetEditor").hidden && !$("targetMap").classList.contains("editing")')
    run('targetMap.setRunning(false);$("fixedIr").checked=false;updateView()')
    page.fill('#panLeftDeg','30');page.fill('#panRightDeg','36')
    def pan():return run('Array.from(document.querySelectorAll("[data-servo^=pan]"),x=>x.textContent)')
    assert pan()==['左 30°','中','右 30°'],pan()
    page.click('#savePan');page.wait_for_timeout(260);page.click('button[data-page=manual]')
    assert pan()==['左 30°','中','右 36°'],pan()
    for i in [-1,0,1]:page.click(f'[data-servo="pan,{i}"]')
    assert run('calls')==[['pan',str(i),0] for i in [-1,0,1]],run('calls')
    if w==390:cap('#manual .direction:has([data-servo="pan,1"])','03-pan')
    assert not errs,errs
    print('PASS',w,'blank plan/local save/reload/drag/swap/rotate/running/pan/no course requests',flush=True)
    page.close()
 browser.close()
