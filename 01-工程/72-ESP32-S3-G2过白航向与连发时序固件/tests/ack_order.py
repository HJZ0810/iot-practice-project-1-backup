"""Replay the firmware UART read and decision order without hardware."""
from pathlib import Path
import subprocess,sys,tempfile
root=Path.cwd()
src=(root/'main/app_main.c').read_text()
listener=src[src.index('static void listen_ir('):src.index('static float mission_wheel_duty(')]
loop=src[src.index('        } else if (!stop && command.action == TEST_TARGET) {'):src.index('        publish(&status, command.epoch);')]
early=loop.index('listen_ir(&status')<loop.index('mission_output_t output = mission_update')
fixture=r"""
#include "runtime_api.h"
#include "mission.h"
#include "ir_reply.h"
#include "pan_servo.h"
#include <assert.h>
#include <stdio.h>
static unsigned pos,total;
static unsigned char wire[]={0x51,1,1};
static unsigned board_ir_read(unsigned char *p,unsigned n){
 unsigned len=total-pos; if(len>n)len=n;memcpy(p,wire+pos,len);pos+=len;return len;
}
static long long esp_timer_get_time(void){return 1100000;}
#define test_log_ir(...) ((void)0)
""" + listener + r"""
int main(void){
 car_config_t c;settings_defaults(&c);c.mode=1;c.ir_repeat_ms=100;
 for(int cut=0;cut<3;cut++)for(int stale=0;stale<2;stale++){
    mission_t m;mission_reset(&m);m.phase=CAR_AIM;m.phase_ms=10;m.seen_line=true;
    m.target_side=1;m.seen_targets=2;m.ir_repeat=true;
    mission_input_t in={.ms=100,.track=24,.wheels_still=true,.pan_command_us=pan_attempt_us(&c,1,1)};
    m.ir_started=m.ir_active=true;m.pan_frames=m.frame_count=m.shot_count=1;
    m.last_shot_ms=720; m.phase_ms=900; m.pan_in_place_ms=940;
    mission_output_t o;
    car_status_t s={.competition=2,.ir_attempt=stale?2:1,.ir_tx_ms=1000,.ir_side=1};
    ir_reply_t rx={0};pos=0;total=cut;listen_ir(&s,&rx,&m);
    total=3;in.ms=1000;
    if(EARLY)listen_ir(&s,&rx,&m);
    o=mission_update(&m,&c,in);
    if(!EARLY)listen_ir(&s,&rx,&m);
    printf("split=%d unrelated=%d ack=%d repeat_on_same_tick=%d\n",cut,stale,m.ir_acked,!!o.fire_addr);
    if(m.ir_acked==stale || !!o.fire_addr!=stale)return 1;
    if(!stale)for(int j=0;j<80;j++){in.ms+=5;o=mission_update(&m,&c,in);assert(!o.fire_addr);}
 }
 puts("PASS current acknowledgement suppresses due repeat, unrelated reply remains unbound");
}
"""
with tempfile.TemporaryDirectory() as tmp:
 f=Path(tmp)/'ack.c'; f.write_text(fixture)
 exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-Imain','-DCAR_HOST','-DEARLY='+str(int(early)),str(f),'main/mission.c','main/settings.c','-lm','-o',str(exe)],check=True)
 sys.exit(subprocess.run([str(exe)]).returncode)
