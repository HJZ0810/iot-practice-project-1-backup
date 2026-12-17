from pathlib import Path
import subprocess,sys
w=Path(sys.argv[1])
a=Path("main/app_main.c").read_text('utf8')
b=Path("main/setup_web.c").read_text('utf8')
c=Path("main/cloud_control.c").read_text('utf8')
piece=a[a.index("bool car_race_active(void)"):a.index("bool car_course_select")]
guard=b[b.index("    if((action==TEST_RACE || action==TEST_TARGET) && relayed)"):b.index("    if (!car_test_command(action,")]
assert 'return car_race_active();' in c and 'if(cloud_paused())return 0;' in c
assert 'car_test_command(TEST_STOP, 0, 0, 0, false);' in b
prog=r'''
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#include "runtime_api.h"
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
static struct {test_action_t action;} remote;
static car_status_t public_status;
'''+piece+'''
static int gate(test_action_t action,bool relayed,const char **message){
'''+guard+''' return 200;
}
int main(void){
 const char *s=NULL;
 for(int i=1;i<=2;i++){
    remote.action=i==1?TEST_RACE:TEST_TARGET;
    public_status.ready=true;
    assert(car_race_active());
    assert(gate(remote.action,true,&s)==409);
    assert(gate(remote.action,false,&s)==200);
    assert(gate(TEST_STOP,false,&s)==200);
    remote.action=TEST_IDLE; public_status.competition=i;public_status.ready=false;
    assert(car_race_active());
    public_status.ready=true;assert(!car_race_active());
 }
 remote.action=TEST_MOVE;public_status.competition=0;
 assert(!car_race_active() && gate(TEST_MOVE,true,&s)==200);
 puts("PASS LAN starts and stops, cloud race start rejected, pause until ready, remote manual unchanged");
}'''
(w/'lan.c').write_text(prog)
subprocess.run(['gcc','-DCAR_HOST','-Imain',w/'lan.c','-o',w/'lan.exe'],check=True)
subprocess.run([w/'lan.exe'],check=True)

