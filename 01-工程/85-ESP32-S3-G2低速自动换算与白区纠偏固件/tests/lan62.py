from pathlib import Path
import json,subprocess,sys
w=Path(sys.argv[1])
a=Path("main/app_main.c").read_text('utf8')
b=Path("main/setup_web.c").read_text('utf8')
c=Path("main/cloud_control.c").read_text('utf8')
assert 'return car_race_active();' in c and 'if(cloud_paused())return 0;' in c
prog=r"""
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <ctype.h>
#include <errno.h>
#include "runtime_api.h"
#include "cloud_wire.h"
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
static struct {test_action_t action;} remote;
static car_status_t public_status;
static marker_hints_t plan;
static int flags;
bool car_test_command(test_action_t t,uint32_t e,int v,int d,bool relayed,marker_hints_t h){
 (void)e;(void)v;(void)relayed; remote.action=t;plan=h;flags=d;return true;
}
struct app {const char *version;} desc={"1.6.62-g2"};
#define esp_app_get_description() (&desc)
void car_status_snapshot(car_status_t *s){*s=public_status;}
void station_address(char *p){strcpy(p,"127.0.0.1");}
"""+a[a.index('bool car_race_active(void)'):a.index('bool car_course_select')]+b[b.index('static bool parse_number'):b.index('static esp_err_t config_post')]+b[b.index('int car_command_apply'):b.index('static esp_err_t command_post')]+b[b.index('size_t car_status_wire'):b.index('static esp_err_t preview_get')]+r"""
static int send(const char *p,bool relayed){
 const char *s;char body[72];assert(strlen(p)<sizeof body);strcpy(body,p);
 return car_command_apply(body,relayed,&s);
}
int main(int argc,char** argv){
 assert(send("target,70,1401,264,M1:9900:2500:7450:5000",false)==200);
 assert(car_race_active() && plan.a==2500 && plan.b==7450 && plan.c==5000 && plan.length==9900 && flags==264);
 assert(send("target,70,1401,264,M1:9900:2500:7450:5000",true)==409);
 assert(send("stop",false)==200 && remote.action==TEST_STOP);
 assert(send("target,70,1201,256",false)==200 && !plan.length);
 assert(send("target,70,1401,296",false)==400);
 assert(send("target,70,1401,264",false)==400);
 assert(send("target,70,1401,264,M1:9900:2500:7450:9900",false)==400);
 assert(send("target,70,1401,264,M1:9900:2500:7450:5000,",false)==400);
 assert(send("target,70,1401,264,M1:9900:2500:7450:5000:2",false)==400);
 assert(send("race,70,200,775,M1:9900:2500:7450:5000",false)==400);
 assert(send("race,70,200,775",false)==200 && car_race_active());
 assert(send("race,70,200,775",true)==409);
 assert(send("stop",false)==200);
 marker_hints_t h={9900,2500,7450,5000};
 float e;
 assert(opposite_error(h,-186,0,&e) && e==-6);
 assert(opposite_error(h,546,0,&e) && e==6);
 assert(!opposite_error(h,93,0,&e) && !opposite_error(h,NAN,0,&e) && !opposite_error(h,180,120,&e));
 h.c=2300;assert(!opposite_error(h,180,0,&e));
 assert(hint_gap(100,9700,9900)==300 && hint_gap(9700,100,9900)==-300);
 assert(send("target,70,1401,272,M1:9900:2500:7450:5000",false)==200 && flags==272);
 assert(send("stop",false)==200);
 assert(send("target,70,1401,272",false)==400);
 assert(send("target,70,1401,280,M1:9900:2500:7450:5000",false)==400);
 assert(send("target,70,1401,400,M1:9900:2500:7450:5000",false)==400);
 assert(send("target,70,1401,848,M1:9900:2500:7450:5000",false)==400);
 public_status.exit_second_cm=17;public_status.exit_min_deg=78;public_status.exit_max_deg=97;public_status.exit_shot=true;public_status.exit_shot_cm=37;
 public_status.state="idle";public_status.notice="";
 public_status.latency.task=2;public_status.latency.ticks=201;public_status.latency.empty=1;
 public_status.latency.elapsed=1005000;public_status.latency.samples=1005;
 public_status.latency.total_delay=140000; public_status.latency.max_delay=1240;
 public_status.competition=2;public_status.lap_count=1;public_status.lap_ms[0]=9510;
 public_status.splits[0]=7180;public_status.splits[1]=2350;public_status.splits[2]=5430;
 public_status.splits[3]=12003;
 char buf[2304];size_t n=car_status_wire(buf,sizeof buf);
 assert(n>540 && argc==2);FILE *file=fopen(argv[1],"wb");assert(fwrite(buf,1,n,file)==n);fclose(file);
 assert(car_status_json(buf,sizeof buf)>0);
 puts(buf);
}
"""
(w/'lan60.c').write_text(prog)
subprocess.run(['gcc','-DCAR_HOST','-Imain',w/'lan60.c','-o',w/'lan60.exe'],check=True)
data=subprocess.check_output([w/'lan60.exe',w/'status.bin'])
assert json.loads(data)['latency']==[2,5000,700,1240,0,0,1,1000]
print('PASS LAN parser, unmarked launch reset, reject legacy and malformed plans, local stop, cloud pause, yaw wrap and LAN JSON',len(data))

sys.path.insert(0,'cloud')
from relay import expand_state
wire=(w/'status.bin').read_bytes()
lan=json.loads(data);cloud=expand_state(wire)
assert lan['splits']==cloud['splits']==[7180,2350,5430,12003,0,0]
assert lan['laps']==cloud['laps'] and lan['laps'][0]==9510
assert lan['task']==cloud['task']
assert lan['exit_angles']==cloud['exit_angles']==[78,97]
assert expand_state(b'G30'+wire[3:-28]+wire[-16:])['exit_shot_cm']==37
assert lan['exit_second_cm']==cloud['exit_second_cm']==17
assert expand_state(b'G31'+wire[3:-20]+wire[-16:])['exit_angles']==[78,97]
assert wire[:3]==b'G32' and lan['exit_shot']==cloud['exit_shot']==1 and lan['exit_shot_cm']==cloud['exit_shot_cm']==37
assert expand_state(b'G29'+wire[3:-36]+wire[-16:])['splits']==cloud['splits']
for name,count in [(b'G28',116),(b'G27',120)]:
 old=expand_state(name+wire[3:-16-count]+wire[-16:])
 assert old['laps']==cloud['laps'] and 'splits' not in old
print('PASS G32 LAN/cloud exit and splits and laps match, backward compatible G27/G28/G29/G30/G31',len(wire))
