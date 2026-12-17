import os,sys
from pathlib import Path
from playwright.sync_api import sync_playwright
root=Path.cwd()/'cloud';shots=Path(sys.argv[1]);src=(root/'dashboard.html').read_text(encoding='utf-8').replace('name="trail-access" content="guest"','name="trail-access" content="paired"').replace('void connectController();\n</script>','\n</script>')
from urllib.parse import parse_qs
cfg=dict(revision=1,params=[dict(key='finish_extra_cm',group='lap',min=0,max=500,unit='cm',label='距离',value=0),dict(key='race_laps',group='lap',min=1,max=8,unit='圈',label='圈数',value=2)])
def route(r):
 if r.request.url.endswith('/trail-car/'):return r.fulfill(body=src,content_type='text/html; charset=utf-8')
 if r.request.url.endswith('/api/courses'):return r.fulfill(json=[dict(id=12,name='模拟赛道',verified=True,length_mm=9900)])
 if r.request.url.endswith('/api/config'):
  if r.request.method=='POST':
   data=parse_qs(r.request.post_data)
   assert sorted(data)==['finish_extra_cm','revision'] and int(data['revision'][0])==cfg['revision']
   cfg['params'][0]['value']=int(data['finish_extra_cm'][0]);cfg['revision']+=1
   return r.fulfill(body='OK')
  return r.fulfill(json=cfg)
 return r.fulfill(status=503)
with sync_playwright() as p:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))
 browser=p.chromium.launch(executable_path=str(exe));errs=[]
 for w,h,dpr in [(390,844,2),(1536,1024,1.5),(320,780,1)]:
    page=browser.new_page(viewport={'width':w,'height':h},device_scale_factor=dpr)
    page.on('pageerror',lambda e:errs.append(str(e)));page.route('**/*',route);page.goto('http://localhost/trail-car/')
    page.evaluate('''async()=>{await listCourses();window.calls=[];command=async(...args)=>calls.push(args);
     latest={firmware:"1.6.54-g2",epoch:70,api_version:2,drive_v2:[0,0,0],uturn:[0,0],tail_stop:[250,35,0,2],state:'idle',task:[0,0,0,0,0,0,1],observed:[0,0,-1,-1,-1,1,300,53,0],encoders:3,ready:true,can_preview:true,requested_speed:80,track_ai:true,track_differential:true,course:[0,0,0,0],position:[0,0,0],nav:[0,0,0],timing:[0,0,0],laps:[],steer:1780,pan:1500,path:[0,0,0,-1,0,0],imu:[2,0,0,0],track:24,line_width:2,steer_pct:0,duty:[0,0]};updateView();}''')
    page.set_default_timeout(2000)
    def run(js):return page.evaluate(js)

    assert run('$("recordOptions").hidden && !$("liveOnly").hidden && $("irHistory").hidden && $("trace").disabled')
    run('localStorage.setItem(timingKey,"preserve")')
    cfg['params'][0]['value']=0
    run('latest.finish_extra_cm=0;updateView()')
    page.click('button[data-page=settings]')
    page.wait_for_selector('#fields input',state='attached');run('document.querySelector("#fields details").open=true')
    assert run('!$("finishDistance").disabled && $("finishDistance").value==="0" && $("finishSave").disabled')
    assert run('document.querySelectorAll("[name=finish_extra_cm]").length===1')
    page.fill('#fields input','4')
    for x in ['501','-1','0.5','']:
        page.fill('#finishDistance',x);assert run('!$("finishDistance").checkValidity()')
    page.fill('#finishDistance','80');page.click('#finishSave')
    page.wait_for_function('document.getElementById("finishResult").textContent.includes("已保存")')
    assert cfg['params'][0]['value']==80 and run('document.querySelector("#fields input").value==="4" && revision===%d'%cfg['revision'])
    run('latest.finish_extra_cm=80;updateView();window.scrollTo(0,0)')
    assert run('document.documentElement.scrollWidth<=innerWidth && $("finishCard").getBoundingClientRect().top<$("settings").querySelector(".grid").getBoundingClientRect().top')
    page.screenshot(path=shots/f'02-settings-demo-{w}.png')
    if w==390:page.screenshot(path=shots/'check.png',scale='css')
    run('go("race");latest.task=[1,0,21080,2,0,0,2];latest.path=[23,20200,0,-1,995,0];latest.state="track";latest.ready=false;latest.laps=[10935,21080];latest.tail_stop[2]=398;updateView()')
    assert run('$("finishSave").disabled && $("raceState").textContent.includes("剩 40 cm") && lapBook.elapsed===21080 && lapBook.splits.length===2')
    run('latest.task[2]=21500;latest.path[1]=20500;updateView()')
    assert run('lapBook.elapsed===21080')
    page.screenshot(path=shots/f'03-race-demo-{w}.png')
    assert run('$("finishHelp").textContent.includes("任务一、任务二共用")')
    run('latest.task=[2,0,14700,1,2,3,1];latest.state="follow";latest.drive_v2=[0,70,0];latest.laps=[14700];latest.tail_stop[2]=398;go("target");updateView()')
    assert run('$("targetTime").textContent===stamp(14700) && $("targetPhase").textContent.includes("剩 40 cm")'),run('$("targetPhase").textContent')
    run('latest.tail_stop[2]=1;updateView()')
    assert run('$("targetTime").textContent===stamp(14700) && $("targetPhase").textContent.includes("剩 1 cm")')
    run('latest.ready=true;latest.state="idle";latest.tail_stop[2]=0;updateView()')
    assert run('$("targetPhase").textContent.includes("+80 cm")')
    run('latest.ready=true;latest.state="idle";go("settings")')
    page.fill('#finishDistance','0');page.click('#finishSave')
    page.wait_for_function('document.getElementById("finishResult").textContent.includes("满圈即停")')
    assert cfg['params'][0]['value']==0
    run('delete latest.finish_extra_cm;updateView()')
    assert run('$("finishDistance").disabled && $("finishSave").disabled')
    assert run('localStorage.getItem(timingKey)==="preserve" && !lapBook')
    assert not errs,errs
    print('PASS',w,'first field, bounds, revision, 80 cm, lap clock, 0 cm, legacy fallback, task2 80cm/40cm/1cm/frozen clock')
    page.close()
 browser.close()

