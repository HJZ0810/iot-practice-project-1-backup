from screen import *
from playwright.sync_api import sync_playwright
import os,shutil
rows=json.loads((P/'screen.json').read_text())
assert sum(len(r['laps'])for r in rows)==24
shots=Path.home()/'Pictures/Agent截图/物联网实训-Codex/1.6.44-G2'
shots.mkdir(exist_ok=True,parents=True)
def page(n,heading,sub,content):
 html="""<!DOCTYPE html><html lang="zh"><meta charset=utf-8><title>G2 · 无补丁实跑</title><style>body{font:21px/1.5 'Microsoft YaHei',sans-serif;color:#173747;background:#f4f7f7;margin:0}main{max-width:1344px;margin:auto;padding:36px 48px}header{color:#087262;font:700 17px Consolas;letter-spacing:2px}h1{font-size:38px;line-height:1.3;margin:12px 0}p{margin:10px 0 18px}svg{display:block;width:100%}small{font-size:17px;color:#415561}table{border-collapse:collapse;width:100%;font-size:19px;text-align:right;background:white}td,th{padding:7px 14px;border-bottom:1px solid #dce4e6}th{color:#fff;background:#204457}td:first-child,th:first-child{text-align:left}b{color:#ae461a}i{font-style:normal;color:#007e79}a{color:#057569}tr.warn{background:#fff0e5}</style><main><header>G2 &nbsp; / &nbsp; TASK 01 &nbsp; / &nbsp; 1.6.44 &nbsp; / &nbsp; 2026.12.17</header>"""
 html+='<h1>'+heading+'</h1><p>'+sub+'</p>'+content+'</main></html>'
 path=P/(n+'.html');path.write_text(html,encoding='utf8')
 tab.goto(path.as_uri());tab.screenshot(path=str(P/(n+'.png')),full_page=True)
 shutil.copyfile(P/(n+'.png'),shots/(n+'.png'))
def overview():
 table='<table><tr>'+''.join('<th>'+h+'</th>' for h in ['趟次','油门','甩尾','双圈 / 秒','控制 Hz','漏采数','行驶丢线标记 / ms','通过初筛段 / 40','候选窗口'])+'</tr>'
 for x in rows:
  table+='<tr'+(' class="warn"'if x['req']==100 else '')+'>'+''.join('<td>'+str(s)+'</td>' for s in [x['serial'],str(x['req'])+'%','开'if x['tail']else'关',f"{x['laps'][-1]/1000:.3f}",f"{x['hz']:.2f}",x['miss'],x['loss_ms'],x['clean_segments'],x['label_candidates']])+'</tr>'
 return table+'</table><p>70% 和 90% 合计保留 27,590 个候选窗口。100% 的 2,790 个候选窗口单独留存，优先用于高速对照。</p><small>行驶丢线标记按里程大于零统计，含寻线或制动。每个窗口含历史输入与未来标签，相邻窗口重叠。初筛按每圈 20 段计算。<br><a href="05-exit.html">查看第 6、10 趟的出弯对比</a></small>'
def curves():
 s='<svg viewBox="0 0 1320 540" xmlns="http://www.w3.org/2000/svg">'
 for idx,(field,label,scale,mid) in enumerate([('y','横摆角速度 °/s',110,0),('pulse','舵机指令 μs',850,1780),('diff','左右 PWM 差',32,0)]):
  cy=82+idx*166
  s+=f'<rect x="175" y="{cy-75}" width="1120" height="150" fill="white"/><text x="0" y="{cy-10}" fill="#274558" font-size="17">{label}</text>'
  for b in [-1,0,1]:
   y=cy+64*b;s+=f'<text x="161" y="{y+5}" fill="#57717e" text-anchor="end" font-size="15">{mid-b*scale}</text><path stroke="#cad7dc" d="M175 {y} h1120"/>'
  for j in range(7):
   x=175+1120*j/6
   s+=f'<path stroke="#e1e8e9" d="M{x} {cy-75}v150"/>'
   if idx==2:s+=f'<text x="{x}" y="527" text-anchor="middle" fill="#385364" font-size="16">{200*j}</text>'
  for k,color in [(10,'#ca5422'),(6,'#007e79')]:
   d=D[k-1];t=d.t-rows[k-1]['exits'][0]['time_ms'];q=(t>=-.01)&(t<1200)
   for a,b in groups(q&(d.line==0)):
    s+=f'<rect x="{175+t[a]*1120/1200}" y="{cy-75}" width="{(t[b]-t[a])*1120/1200}" height="150" fill="#c9581f" opacity=".10"/>'
   pts=' '.join(f'{175+x*1120/1200:.1f},{cy-(y-mid)*64/scale:.1f}'for x,y in zip(t[q],getattr(d,field)[q]))
   s+=f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="3"/>'
 return s+'</svg><small>横轴为累计转角首次达到 180° 后的时间（毫秒）。淡橙色表示 100% 的有效线掩码为零。舵机曲线是输出指令，未测车轮实际舵角。</small>'
with sync_playwright() as pw:
 b=pw.chromium.launch(executable_path=str(next(Path(os.environ['LOCALAPPDATA'],'ms-playwright').rglob('chrome-headless-shell.exe'))))
 tab=b.new_page(viewport={'width':1440,'height':880},device_scale_factor=2)
 page('04-runs','无补丁实跑 · 12 趟全部入库','同一组 24 项参数，24 圈共 58,998 个控制帧。分档保留原始数据，训练另做筛选。',overview())
 page('05-exit','同一段出弯，100% 出现连续反打','<i>━ 90% 第 6 趟首圈</i>　　 <b>━ 100% 第 10 趟首圈</b>　　 两趟均关闭甩尾。这 1.2 秒内均无新模型修正。',curves()+'<p>100% 从 +83°/s 摆至 −95°/s，左右轮差速也换向。两个窗口均无光电漏采。<a href="04-runs.html">查看全部趟次</a></p>')
 b.close()

