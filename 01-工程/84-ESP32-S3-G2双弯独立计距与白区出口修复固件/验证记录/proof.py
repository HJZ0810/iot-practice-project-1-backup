from pathlib import Path
import sys,json
root=Path(sys.argv[1]);w=root/'target62'
exec((root/'shots.py').read_text(encoding='utf8').split('if __name__')[0].replace("from stats import *","").replace('1.6.23-G2','1.6.62-G2').replace('2026.12.16','2026.12.17').replace('TASK 01','TASK 02'))
def log(n):return (w/(n+'.log')).read_text(encoding='utf-8-sig',errors='replace')
def row(values):
 return '<tr>'+''.join('<td>'+str(x)+'</td>'for x in values)+'</tr>'


shot('01-control','出白区与过靶后的接线','相同控制循环，注入相同探头序列。表内读数来自主机回放，未在车上实测。','<table><tr><th>工况</th><th>1.6.61</th><th>1.6.62</th></tr>'+
row(['白区中段连续 4 cm 黑色干扰','提前结束直行，漏记白区','保持航向，真出口计时'])+
row(['白区出口单侧最外探头持续有线','延后 9 cm 记接线','确认后回填首次见线时刻'])+
row(['白区出口外侧两探头连续有线','延后 10 cm 记接线','首次见线后约 1.5 cm 恢复转向'])+
row(['双线第二横杠后右侧接线 3 cm','1780 μs，仍在直行','2107 μs，向右修正'])+
row(['白区入口累计偏航约 8°，近期直行','1698 μs','1780 μs'])+'</table><p>仅限任务二固定布局。视野连续移到同侧且车身转动不足时，短时按比例限制两轮输出，沿用找线方向。未增加停车条件。</p><pre>'+escape(log('check62').splitlines()[0])+'</pre>')
shot('05-calibration','第一弯与第三弯分别计距','历史双圈数据按四档倍率回放，速度设置 100，起算角 80°–95°，云台左右各 30°。前探头上补丁记 0，单位为厘米。','<table><tr><th>第一弯 / 第三弯</th><th>第一弯估算位置</th><th>第三弯估算位置</th><th>所调弯平均推迟</th></tr>'+''.join(row([a[0]+' / '+a[1],a[4]+'–'+a[5],a[7]+'–'+a[8],a[11]]) for a in [line.split() for line in log('bends').splitlines()[:5]])+'</table><p>双线在第一弯且怀疑发早，可先试 4 / 13。保留实际车端设置，未远程发车或打靶。转动靶面也会改变接收角度，无法仅凭灯光反推发射位置。</p><pre>'+escape(log('bends').splitlines()[-1])+'</pre>')
if (w/'ota.log').exists() and 'PASS verified boot' in log('ota'):
 shot('06-release','1.6.62-g2 已启动','车板空闲心跳核对固件，公网和本机核对页面。','<pre>'+escape(log('ota'))+'</pre><p>固件 SHA-256</p><pre>'+escape(next(l for l in log('bundle').splitlines() if l.startswith('SHA256'))+'\n'+log('exit').strip()+'\n'+log('check62').splitlines()[0])+'</pre>')
