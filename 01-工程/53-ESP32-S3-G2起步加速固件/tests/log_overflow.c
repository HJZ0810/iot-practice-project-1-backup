#include "test_log.h"
#include <stdio.h>
int main(void){
 car_status_t s={.competition=1,.path_epoch=7,.state="track",.notice="",.lap_count=1,.lap_ms={11500,21829},.course_id=13};
 test_log_state(&s);test_log_state(&s);s.lap_count++;test_log_state(&s);
 s.path_epoch=8;s.lap_count=1;s.lap_ms[0]=11011;test_log_state(&s);
 for(int i=0;i<420;i++)test_log_network("mock",i); char buf[448];uint32_t seq=0;
 while(test_log_next(seq,&seq,buf,sizeof(buf)))fputs(buf,stdout);
}

