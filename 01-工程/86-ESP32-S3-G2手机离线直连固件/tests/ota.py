"""Run the actual HTTP authorization and OTA handler on a fake flash device."""
from pathlib import Path
import tempfile,subprocess,shutil
src=Path('main/lan_ota.c').read_text()
web=Path('main/setup_web.c').read_text()
mock=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
typedef int esp_err_t;
typedef int esp_ota_handle_t;
typedef struct { size_t size; } esp_partition_t;
typedef struct { uint32_t magic_word,pad[3];char version[32],project_name[32]; } esp_app_desc_t;
typedef struct {size_t content_len;const char *id,*key;} httpd_req_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define OTA_WITH_SEQUENTIAL_WRITES 1
#define ESP_APP_DESC_MAGIC_WORD 0xabcd5432
#define CONFIG_IDF_FIRMWARE_CHIP_ID 9
#define pdMS_TO_TICKS(x) (x)
static const char board_id[]="021122334455",access_code[]="00000000000000000000000000000001";
static unsigned char data[0x200000],dest[0x200000];
static size_t bytes,limit,pos,written;
static int idle=1,locked,restarted,verified,activated,aborted,refuse;
static esp_partition_t partition={.size=0x1f0000};
static esp_app_desc_t running={.project_name="g2_offline"};
int httpd_req_get_hdr_value_str(httpd_req_t*r,const char *k,char *d,size_t n){
 const char *v=!strcmp(k,"X-G2-Key")?r->key:!strcmp(k,"X-G2-Board")?r->id:"application/octet-stream";
 if(!v||strlen(v)>=n)return -1;
 strcpy(d,v);return 0;
}
int httpd_req_recv(httpd_req_t*r,char *p,size_t n){
 if(pos>=limit)return -1;
 if(n>limit-pos)n=limit-pos;
 if(n>349)n=349;
 memcpy(p,data+pos,n);pos+=n;return (int)n;
}
int64_t esp_timer_get_time(void){return 0;}
int trial(void){return 0;}
void vTaskDelay(int n){}
void httpd_resp_set_status(httpd_req_t*r,const char*s){}
void httpd_resp_set_hdr(httpd_req_t*r,const char*n,const char*v){}
void httpd_resp_sendstr(httpd_req_t*r,const char*s){}
void httpd_resp_set_type(httpd_req_t*r,const char*s){}
int response(httpd_req_t*r,const char*s,const char*m){return 403;}
const esp_partition_t *esp_ota_get_next_update_partition(void *a){return &partition;}
const esp_app_desc_t *esp_app_get_description(void){return &running;}
bool car_flash_lock(void){return locked=idle;}
void car_flash_unlock(void){locked=0;}
int esp_ota_begin(const esp_partition_t *p,int t,int *h){assert(locked);*h=1;written=0;return 0;}
int esp_ota_write(int h,uint8_t *p,size_t n){assert(locked);memcpy(dest+written,p,n);written+=n;return 0;}
int esp_ota_end(int h){return (verified=!refuse)?0:-1;}
int esp_ota_abort(int h){aborted++;return 0;}
int esp_ota_set_boot_partition(const esp_partition_t*p){assert(verified);activated++;return 0;}
void esp_restart(void){assert(activated);restarted++;}
'''
test=r'''
int main(int argc,char**argv){
 FILE *f=fopen(argv[1],"rb");assert(f);limit=bytes=fread(data,1,sizeof(data),f);fclose(f);
 httpd_req_t r={bytes,board_id,NULL};
 assert(update_post(&r)==403);
 r.key="00000000000000000000000000000000";
 assert(update_post(&r)==403);
 r.key=access_code;r.id="021122334456";assert(update_post(&r)==403);
 r.id=board_id;idle=0;assert(update_post(&r)==ESP_FAIL&&!locked);
 idle=1;r.content_len=0x200000;assert(update_post(&r)==ESP_FAIL&&!locked);
 r.content_len=bytes;data[12]=0;assert(update_post(&r)==ESP_FAIL&&!locked);data[12]=9;
 pos=0;data[80]='x';assert(update_post(&r)==ESP_FAIL&&!locked);data[80]='g';
 pos=0;limit=9021;assert(update_post(&r)==ESP_FAIL&&!locked&&aborted==1);
 pos=0;limit=bytes;refuse=1;assert(update_post(&r)==ESP_FAIL&&!locked&&!restarted&&!activated);
 pos=0;refuse=0;assert(update_post(&r)==ESP_OK&&restarted==1&&activated==1&&written==bytes&&!memcmp(dest,data,bytes));
 puts("PASS auth, board binding, busy, oversize, wrong chip, wrong project, interrupted, invalid and successful OTA with mocked flash");
}
'''
code=mock+web[web.index("static bool access_allowed"):web.index("static httpd_handle_t")]+src[src.index("static bool read_exact"):]+web[web.index("static esp_err_t update_post"):web.index("static bool test_parameter")]+test
with tempfile.TemporaryDirectory() as tmp:
 f=Path(tmp)/'ota.c';f.write_text(code,encoding='utf8')
 exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c11','-O2',f,'-o',exe],check=True)
 subprocess.run([exe,'firmware/g2_offline.bin'],check=True)
