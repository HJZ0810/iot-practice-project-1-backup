from pathlib import Path
import os,sys,subprocess,tempfile,json,struct,threading,http.client
from functools import partial
from http.server import ThreadingHTTPServer
sys.path.insert(0,str(Path.cwd()/'cloud'))
import relay
src=Path('main/setup_web.c').read_text()
wire=src[src.index('size_t car_status_wire('):src.index('static esp_err_t status_get')]
fixture=r"""
#include <inttypes.h>
#include <stdio.h>
#include "runtime_api.h"
#include "test_log.h"
#include "cloud_wire.h"
static car_status_t sample;
void car_status_snapshot(car_status_t *s){*s=sample;}
static void station_address(char *s){strcpy(s,"192.168.0.5");}
struct desc {const char *version;};
static struct desc *esp_app_get_description(void){static struct desc d={"1.6.27-g2"};return &d;}
""" + wire + r"""
static void dump(char *b,size_t n){printf("%u ",(unsigned)n);for(size_t i=0;i<n;i++)printf("%02x",(unsigned char)b[i]);puts("");}
int main(void){
    char b[2048];uint32_t seq=0,logseq=0;
    sample=(car_status_t){.epoch=4000000001U,.state="track",.notice="",.track_ai=true,
        .ready=false,.track_differential=true,.imu_state=2,.ticks={-12345,2109876},.steer_pct=-34.9f,
        .ir_ack_side=-1,.pivot_left_deg=-45,.pivot_yaw=-164,.prepan_side=-1,.yaw_mrad=-332,
        .patch_mm={-1,-100,23},.finish_mm=-1,.duty_pct={87.37f,66.99f},.line_offset=-1.35f,
        .uturn_side=-1,.uturn_deg=-127,.yaw_rate=-122,.turn_error=-98,.lap_length_mm=9900,
        .servo_pwm_ok=true,.track_encoders=3,.map_control=true,.course_id=13,.path_epoch=7,
        .competition=1,.lap_count=1,.lap_ms={10854,21314},.nav_direction=-1,.nav_weight=51};
    test_log_state(&sample);
    test_log_command(TEST_RACE,900,775,true);
    for(int i=0;i<2;i++){
        if(i){sample.competition=2;sample.fixed_ir=true;}
        dump(b,car_status_json(b,sizeof b));dump(b,car_status_wire(b,sizeof b));
    }
    for(int i=0;i<420;i++)test_log_network("mock",i);
    sample.competition=1;sample.lap_count=2;sample.state="race_gate";test_log_state(&sample);
    test_log_command(TEST_RACE,900,775,true);
    while(1){
        size_t n=test_log_next(seq,&seq,b,sizeof b);
        if(!n)break;
        dump(b,n);dump(b,test_log_wire(logseq,&logseq,b,sizeof b));
    }
}
"""
with tempfile.TemporaryDirectory() as d:
 t=Path(d);(t/'freertos').mkdir()
 (t/'freertos/FreeRTOS.h').write_text('typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(x) ((void)0)\n#define portEXIT_CRITICAL(x) ((void)0)\n')
 (t/'esp_timer.h').write_text('static inline long long esp_timer_get_time(void){return 98765000;}')
 (t/'esp_http_server.h').write_text('typedef int esp_err_t;typedef int httpd_req_t;\n#define ESP_OK 0\n#define ESP_FAIL -1\n#define httpd_resp_set_type(r,t) ((void)(r))\n#define httpd_resp_set_hdr(r,h,v) ((void)0)\n#define httpd_resp_send_chunk(r,row,n) 0\n')
 (t/'wire.c').write_text(fixture)
 exe=t/'test.exe'
 subprocess.run(['gcc','-DCAR_HOST','-std=c11','-I'+d,'-Imain',str(t/'wire.c'),'main/test_log.c','-o',str(exe)],check=True)
 rows=[bytes.fromhex(s.split()[1]) for s in subprocess.check_output([str(exe)],text=True).splitlines()]
for i in (0,2):
 a=json.loads(rows[i]);b=relay.expand_state(rows[i+1])
 assert a==b,[(k,a.get(k),b.get(k)) for k in set(a)|set(b) if a.get(k)!=b.get(k)]
 print('PASS status',len(a),'keys',len(rows[i]),'->',len(rows[i+1]),'bytes')
old=[json.loads(x) for x in rows[4::2]]
new=[json.loads(x) for x in relay.expand_logs(b''.join(rows[5::2]))]
assert old==new and [x['value'] for x in new if x['event']=='lap']==[10854,10460]
print('PASS log overflow, schema, order, lap retention',len(old),'events',sum(map(len,rows[4::2])),'->',sum(map(len,rows[5::2])),'bytes')
class Mock:
 token='fixture'
 def accept(self,boot,ack,code,answer,state,events,key,live):
  assert live==json.loads(rows[0]) and [json.loads(r) for k,r in events]==old[-8:]
  self.calls+=1
  return b''
mock=Mock();mock.calls=0
with ThreadingHTTPServer(('127.0.0.1',0),partial(relay.Handler,relay=mock)) as srv:
 worker=threading.Thread(target=srv.serve_forever,daemon=True);worker.start()
 try:
  for i,valid in [(0,True),(1,True),(1,False)]:
   body=('1 0 0 0 %d\n'%len(rows[i])).encode()+rows[i]+b''.join(rows[-16+i::2])
   client=http.client.HTTPConnection(*srv.server_address,timeout=3)
   client.request('POST','/device',body if valid else body[:-3],{'Authorization':'Bearer fixture'})
   result=client.getresponse();assert result.status==(204 if valid else 400),result.status
   client.close()
  assert mock.calls==2
  print('PASS loopback legacy + binary HTTP 204, truncated HTTP 400')
 finally:srv.shutdown()
