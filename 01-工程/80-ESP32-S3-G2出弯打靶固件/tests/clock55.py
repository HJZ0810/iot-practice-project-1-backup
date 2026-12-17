from pathlib import Path
import sys,subprocess
w=Path(sys.argv[1])
s=Path('main/app_main.c').read_text()
assert '.callback = capture_track_sample,\n        .dispatch_method = ESP_TIMER_ISR,' in s
def extract(begin,end):
 i=s.index(begin)
 return s[i:s.index(end,i)]
src=r"""
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "runtime_api.h"
#define IRAM_ATTR
#define portENTER_CRITICAL_ISR(x)
#define portEXIT_CRITICAL_ISR(x)
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
static uint32_t clock_us;
static uint32_t esp_timer_get_time(void){return clock_us;}
static int seq;
static uint8_t board_track_raw(void){return ++seq;}
"""+extract('enum {\n    LOCAL_LEASE_US','typedef struct {')+extract('static uint8_t track_samples[','static car_status_t public_status')+extract('static void IRAM_ATTR capture_track_sample','static void IRAM_ATTR control_task')+r"""
int main(void){
 uint32_t cursor=0,sample_time_us[TRACK_SAMPLE_CAPACITY];
 uint8_t raw[TRACK_SAMPLE_CAPACITY];
 unsigned missed;
 car_status_t status={0};
 bool competing=true,motor_ok=true,servo_ok=true;
 for(int task=1;task<=2;task++){
    memset(&status,0,sizeof status);status.latency.task=task;
    track_sample_sequence=cursor=UINT32_MAX-33;
    clock_us=UINT32_MAX-29700;
    for(int k=0;k<202;k++){
        int n=k==200?10:k==201?0:5;
        int dt=k==200?10000:5000;
        for(int i=0;i<n;i++){
            clock_us+=TRACK_SAMPLE_US;
            capture_track_sample(NULL);
        }
        size_t captured_count=read_track_samples(&cursor,raw,sample_time_us,&missed);
        assert(captured_count==n && !missed);
        if(n)assert(raw[n-1]==(uint8_t)seq);
        clock_us+=730;
"""+extract('        // Account after both','        if (!motor_ok) {\n            status.state = "fault"')+r"""
        clock_us-=730;
    }
    assert(status.latency.ticks==202 && status.latency.samples==1010);
    assert(status.latency.late==1 && status.latency.empty==1);
    assert(status.latency.max_delay==730 && status.latency.total_delay==201*730);
    assert(status.latency.max_gap==1000 && status.latency.elapsed==1015000);
    for(int i=0;i<19;i++)capture_track_sample(NULL);
    assert(read_track_samples(&cursor,raw,sample_time_us,&missed)==16 && missed==3);
    assert(raw[0]==(uint8_t)(seq-15) && raw[15]==(uint8_t)seq);
 }
 puts("PASS synthetic clock both tasks: 1ms samples, 5ms control, delayed/empty ticks, overflow and 32-bit wrap. No hardware measurements.");
}
"""
(w/'clock.c').write_text(src)
subprocess.run(['gcc','-DCAR_HOST','-Imain',w/'clock.c','-o',w/'clock.exe'],check=True)
subprocess.run([w/'clock.exe'],check=True)
