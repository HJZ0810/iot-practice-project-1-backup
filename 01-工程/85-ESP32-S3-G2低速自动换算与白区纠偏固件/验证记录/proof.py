from pathlib import Path
import sys,json
root=Path(sys.argv[1]);w=root/'target63'
exec((root/'shots.py').read_text(encoding='utf8').split('if __name__')[0].replace("from stats import *","").replace('1.6.23-G2','1.6.63-G2').replace('2026.12.16','2026.12.17').replace('TASK 01','TASK 02'))
def log(n):return (w/(n+'.log')).read_text(encoding='utf-8-sig',errors='replace')
def row(values):
 return '<tr>'+''.join('<td>'+str(x)+'</td>'for x in values)+'</tr>'



rows=json.loads((w/'comparison.json').read_text())
body='<table><tr><th>第一弯 / 第三弯 (cm)</th><th>弯位</th><th>旧版平均差</th><th>补偿后平均差</th><th>补偿后最大差</th></tr>'
for a,b,i,old,new,peak in rows:
 body+=row([f'{a} / {b}',f'第 {i} 弯',f'{old:.2f}',f'{new:.2f}',f'{peak:.1f}'])
shot('05-compare','70 速与 100 速发射位置对比','同一份双圈记录变速回放，4 组距离、4 档倍率。下表为首帧位置绝对差，单位为毫米。',body+'</table><p>共 64 对模拟发射点。最大差 <b>4.3 mm</b>。沿用 100 速设置，另用六段历史 70 速数据配合模拟靶位检查顺序。未实测命中。</p>')
if (w/'ota.log').exists() and 'PASS verified boot' in log('ota'):
 shot('06-release','1.6.63-g2 已启动','车板空闲心跳核对固件，公网和本机核对页面。','<pre>'+escape(log('ota'))+'</pre><p>固件 SHA-256</p><pre>'+escape(next(l for l in log('bundle').splitlines() if l.startswith('SHA256'))+'\n'+log('exit').strip()+'\n'+log('check62').splitlines()[0])+'</pre>')
