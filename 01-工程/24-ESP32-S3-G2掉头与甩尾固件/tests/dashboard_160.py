import os,sys
from pathlib import Path
from playwright.sync_api import sync_playwright
root=Path.cwd()/'cloud';shots=Path(sys.argv[1]);src=(root/'dashboard.html').read_text(encoding='utf-8').replace('name="trail-access" content="guest"','name="trail-access" content="paired"').replace('void connectController();\n</script>','\n</script>')
def route(r):
 if r.request.url.endswith('/trail-car/'):return r.fulfill(body=src,content_type='text/html; charset=utf-8')
 if r.request.url.endswith('/api/courses'):return r.fulfill(json=[dict(id=12,name='模拟赛道',verified=True,length_mm=9900)])
 return r.fulfill(status=503)
with sync_playwright() as p:
 exe=next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))
 browser=p.chromium.launch(executable_path=str(exe));errs=[]
 for w,h,dpr in [(390,844,2),(1536,1024,1.5),(320,780,1)]:
    page=browser.new_page(viewport={'width':w,'height':h},device_scale_factor=dpr)
    page.on('pageerror',lambda e:errs.append(str(e)));page.route('**/*',route);page.goto('http://localhost/trail-car/')
    page.evaluate('''async()=>{await listCourses();window.calls=[];command=async(...args)=>calls.push(args);
     latest={epoch:70,api_version:2,drive_v2:[0,0,0],uturn:[0,0],tail_stop:[250,35,0,2],state:'idle',task:[0,0,0,0,0,0,1],observed:[0,0,-1,-1,-1,1,300,53,0],encoders:3,ready:true,can_preview:true,requested_speed:80,track_ai:true,track_differential:true,course:[0,0,0,0],position:[0,0,0],nav:[0,0,0],timing:[0,0,0],laps:[],steer:1780,pan:1500,path:[0,0,0,-1,0,0],imu:[2,0,0,0],track:24,duty:[0,0]};updateView();}''')
    page.set_default_timeout(2000)
    def run(js):return page.evaluate(js)
    def shot(tab, name):
        page.click('button[data-page='+tab+']')
        page.wait_for_timeout(280)
        run('window.scrollTo(0,0)')
        assert run('document.documentElement.scrollWidth<=innerWidth')
        assert not errs,errs
        if w>320:
            page.screenshot(path=shots/f'{name}-模拟状态-{w}.png',full_page=True)
        if w==390:page.screenshot(path=shots/f'preview-{tab}.png',scale="css",full_page=True)
    assert run('$("raceFinish").value==="2" && $("tailHint").textContent.includes("所有圈")')
    run('$("differential").checked=false;$("tail").click()')
    assert run('$("differential").checked && !$("bendHint").hidden')
    shot('race','02-竞速')
    run('$("raceCourse").value=0;$("startTrack").click()')
    assert run('calls.at(-1)[0]==="track" && !(calls.at(-1)[2]&64)')
    run('$("startRace").click()')
    assert run('calls.at(-1)[0]==="race" && (calls.at(-1)[2]&65)===65')
    for mode,bits in [(2,516),(3,512),(4,640),(0,0),(1,128)]:
        page.select_option('#raceFinish',str(mode))
        run('$("raceCourse").value=0;$("raceSpeed").value=100;$("raceGoal").value=8;$("startRace").click()')
        assert run('calls.at(-1)[1]===900 && (calls.at(-1)[2]&900)==='+str(256+bits)),run('calls')
    if w>320:
        page.screenshot(path=shots/f'02-末圈过白-模拟状态-{w}.png',full_page=True)
    run('$("raceCourse").value=0;$("raceSpeed").value=80;$("raceGoal").value=8;$("raceFinish").value=1;$("startRace").click()')
    assert run('calls.at(-1)[0]==="race" && calls.at(-1)[1]===880 && (calls.at(-1)[2]&384)===384'),run('calls')
    run('latest.state="tail_stop";latest.ready=false;latest.task=[1,0,87000,8,0,0,8];latest.tail_stop=[250,35,172,1];updateView()')
    assert run('$("raceState").textContent.includes("18 cm")')
    run('latest.state="idle";latest.ready=true;latest.task[0]=0;updateView()')
    shot('target','03-任务二')
    page.click('[data-cruise="80"]')
    run('$("targetCourse").value=0;$("targetWait").checked=true;$("startTarget").click()')
    assert run('calls.at(-1)[1]===161 && calls.at(-1)[2]===320'),run('calls')
    run('$("fixedIr").click();$("startTarget").click()')
    assert run('calls.at(-1)[2]===384 && $("targetWait").disabled'),run('calls')
    run('latest.task=[2,0,400,0,0,0,1];latest.drive_v2=[0,80,0]; latest.state="follow";latest.ready=false;updateView()')
    page.click('[data-cruise="70"]')
    page.wait_for_timeout(160)
    assert run('calls.at(-1).join()==="speed,70,3,70"'),run('calls')
    run('latest.ready=true;latest.state="idle";latest.task[0]=0;updateView()')
    run('latest.uturn=[1,124];latest.ready=false;latest.state="manual";updateView()')
    assert run('$("turnInfo").textContent.includes("124°") && $("turnInfo").textContent.includes("56°")')
    shot('manual','04-掉头角度')
    run('latest.uturn=[0,0];latest.ready=true;latest.state="idle";updateView()')
    run('$("manualSpeed").value=100;$("manualSpeed").oninput()')
    for k,v,d in [('reverseL',-100,-1),('turnR',100,2),('turnL',100,-2),('reverseR',-100,1),('forward',100,0),('reverse',-100,0),('left',100,-1),('right',100,1)]:
        run("updateView()")
        page.locator('#'+k).hover()
        page.mouse.down()
        assert run('calls.at(-1).slice(0,3)')==['move',v,d],run('calls')
        page.mouse.up()
        assert run('calls.at(-1)[0]==="stop"')
    run('latest.imu[0]=0;updateView()')
    assert run('$("turnR").disabled && $("turnL").disabled')
    run('delete latest.tail_stop;updateView()')
    assert run('$("raceFinish").options.length===2 && Number($("raceFinish").value)<2')
    run('delete latest.drive_v2;updateView()')
    assert run('$("raceOptions").hidden && $("manualSpeed").max==="38" && $("targetSpeed").max==="53"')
    assert not errs,errs
    print('PASS',w,'race/target/live/manual/stop/IMU/legacy')
    page.close()
 browser.close()
