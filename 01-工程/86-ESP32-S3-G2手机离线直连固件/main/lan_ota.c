#include "lan_ota.h"
#include "runtime_api.h"

#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static bool trial(void)
{
    esp_ota_img_states_t state;
    return esp_ota_get_state_partition(esp_ota_get_running_partition(),&state)==ESP_OK &&
           state==ESP_OTA_IMG_PENDING_VERIFY;
}

bool ota_confirmed(void)
{
    esp_ota_img_states_t state;
    return esp_ota_get_state_partition(esp_ota_get_running_partition(),&state)==ESP_OK &&
           state==ESP_OTA_IMG_VALID;
}

void ota_boot_check(void)
{
    if (!trial()) return;
    car_status_t s;
    for (int i=0;i<60;i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        car_status_snapshot(&s);
        if (i>=9 && s.ready && s.servo_pwm_ok && s.track_encoders==3 &&
            esp_ota_mark_app_valid_cancel_rollback()==ESP_OK) {
            return;
        }
    }
    esp_ota_mark_app_invalid_rollback_and_reboot();
    esp_restart();
}


static bool read_exact(httpd_req_t *r,uint8_t *dst,size_t size,int64_t deadline)
{
    while(size){
        if(esp_timer_get_time()>deadline) return false;
        int n=httpd_req_recv(r,(char *)dst,size);
        if(n<=0) return false;
        dst+=n;
        size-=(size_t)n;
    }
    return true;
}

static esp_err_t failed(httpd_req_t *r,const char *status,const char *why)
{
    httpd_resp_set_status(r,status);
    httpd_resp_set_hdr(r,"Connection","close");
    httpd_resp_sendstr(r,why);
    return ESP_FAIL;
}

esp_err_t ota_upload(httpd_req_t *r)
{
    const esp_partition_t *next=esp_ota_get_next_update_partition(NULL);
    char type[48];
    if(!next || r->content_len<4096 || r->content_len>next->size ||
       httpd_req_get_hdr_value_str(r,"Content-Type",type,sizeof(type))!=ESP_OK ||
       strcmp(type,"application/octet-stream"))
        return failed(r,"400 Bad Request","请选择离线版应用固件");
    if(trial() || !car_flash_lock()) return failed(r,"409 Conflict","请等车辆空闲再升级");
    int64_t deadline=esp_timer_get_time()+120000000LL;
    uint8_t *data=malloc(4096);
    esp_ota_handle_t ota=0;
    bool open=false;
    esp_app_desc_t desc;
    if(!data || !read_exact(r,data,4096,deadline)) goto fail;
    memcpy(&desc,data+32,sizeof(desc));
    // Only accept a complete S3 application with an appended image digest.
    if(data[0]!=0xe9 || data[12]!=CONFIG_IDF_FIRMWARE_CHIP_ID || data[13]!=0 ||
       data[23]!=1 || desc.magic_word!=ESP_APP_DESC_MAGIC_WORD ||
       strncmp(desc.project_name,esp_app_get_description()->project_name,sizeof(desc.project_name)) ||
       !memchr(desc.version,0,sizeof(desc.version)) || strlen(desc.version)<11 || strcmp(desc.version+strlen(desc.version)-11,"-g2-offline")) goto fail;
    if(esp_ota_begin(next,OTA_WITH_SEQUENTIAL_WRITES,&ota)!=ESP_OK) goto fail;
    open=true;
    size_t remaining=r->content_len;
    for(size_t n=4096;;){
        if(esp_ota_write(ota,data,n)!=ESP_OK) goto fail;
        remaining-=n;
        if(!remaining)break;
        n=remaining>4096?4096:remaining;
        if(!read_exact(r,data,n,deadline))goto fail;
    }
    open=false;
    if(esp_ota_end(ota)!=ESP_OK || esp_ota_set_boot_partition(next)!=ESP_OK)goto fail;
    free(data);
    httpd_resp_set_type(r,"application/json");
    httpd_resp_sendstr(r,"{\"reboot\":true}");
    vTaskDelay(pdMS_TO_TICKS(400));
    esp_restart();
    return ESP_OK;
fail:
    if(open)esp_ota_abort(ota);
    free(data);
    car_flash_unlock();
    return failed(r,"400 Bad Request","固件不匹配、传输中断或镜像校验失败");
}
