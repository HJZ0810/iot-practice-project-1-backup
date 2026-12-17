#include "lan_ota.h"
#include "runtime_api.h"
#include "ota_private.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_mac.h"
#ifdef G2_TRAINING
#include "training.h"
#endif
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "psa/crypto.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

// Single HTTP server task, one challenge per attempt. All buffers and
// cryptographic operations live only for the duration of an update.
enum { BLOCK=4096, TAG_BYTES=16 };
static uint8_t challenge[16];
static int64_t expires;

static bool trial(void)
{
    esp_ota_img_states_t state;
    return esp_ota_get_state_partition(esp_ota_get_running_partition(),&state)==ESP_OK &&
           state==ESP_OTA_IMG_PENDING_VERIFY;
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
#ifdef G2_TRAINING
            bench_enable();
#endif
            return;
        }
    }
    esp_ota_mark_app_invalid_rollback_and_reboot();
    esp_restart();
}

esp_err_t ota_info(httpd_req_t *r)
{
    char nonce[33],body[320],elf[65];
    esp_fill_random(challenge,sizeof(challenge));
    for (int i=0;i<16;i++) snprintf(nonce+2*i,3,"%02x",challenge[i]);
    expires=esp_timer_get_time()+30000000;
    const esp_partition_t *part=esp_ota_get_running_partition();
    const esp_app_desc_t *app=esp_app_get_description();
    for (int i=0;i<32;i++) snprintf(elf+2*i,3,"%02x",app->app_elf_sha256[i]);
    snprintf(body,sizeof(body),"{\"nonce\":\"%s\",\"slot\":\"%s\",\"trial\":%s,\"version\":\"%.31s\",\"elf\":\"%s\",\"heap\":%lu}",
        nonce,part->label,trial()?"true":"false",app->version,elf,(unsigned long)esp_get_free_heap_size());
    httpd_resp_set_type(r,"application/json");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    return httpd_resp_sendstr(r,body);
}

typedef int (*reader_fn)(void *,uint8_t *,size_t);
static int lan_recv(void *ctx,uint8_t *p,size_t n)
{
    return httpd_req_recv((httpd_req_t *)ctx,(char *)p,n);
}
static bool receive(reader_fn read_fn,void *ctx,uint8_t *p,size_t n,int64_t end)
{
    while (n) {
        if (esp_timer_get_time()>end) return false;
        int got=read_fn(ctx,p,n);
        if (got<=0) return false;
        p+=got;
        n-=got;
    }
    return true;
}

static esp_err_t reject(httpd_req_t *r)
{
    httpd_resp_set_status(r,"400 Bad Request");
    httpd_resp_sendstr(r,"OTA rejected");
    return ESP_FAIL; // discard any unread bytes with the connection
}

static bool install_image(reader_fn read_fn,void *ctx,size_t length,const uint8_t nonce[16],int64_t end)
{
    // Wire header = nonce prefix (8), little-endian size (4), SHA-256 (32).
    // Authenticate challenge, size and digest on every indexed GCM block.
    uint8_t iv[12]={0},aad[52],digest[32];
    memcpy(aad,nonce,16);
    if (length<44 || !receive(read_fn,ctx,iv,8,end) || !receive(read_fn,ctx,aad+16,36,end)) return false;
    uint32_t bytes;
    memcpy(&bytes,aad+16,4);
    const esp_partition_t *slot=esp_ota_get_next_update_partition(NULL);
    if (!slot || bytes<BLOCK || bytes>slot->size ||
        length!=44+bytes+TAG_BYTES*((bytes+BLOCK-1)/BLOCK)) return false;
    uint8_t *buf=malloc(2*BLOCK+TAG_BYTES);
    if (!buf) return false;
    psa_key_attributes_t attrs=PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key=0;
    psa_hash_operation_t hash=PSA_HASH_OPERATION_INIT;
    esp_ota_handle_t handle=0;
    bool locked=false,opened=false,success=false;
    size_t written=0;
    if (psa_crypto_init()!=PSA_SUCCESS) goto finish;
    psa_set_key_type(&attrs,PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attrs,256);
    psa_set_key_usage_flags(&attrs,PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attrs,PSA_ALG_GCM);
    if (psa_import_key(&attrs,ota_key,sizeof(ota_key),&key)!=PSA_SUCCESS ||
        psa_hash_setup(&hash,PSA_ALG_SHA_256)!=PSA_SUCCESS) goto finish;
    for (uint32_t index=0,remaining=bytes;remaining;index++) {
        uint32_t count=remaining>BLOCK ? BLOCK : remaining;
        uint8_t *plain=buf+BLOCK+TAG_BYTES;
        memcpy(iv+8,&index,4);
        if (!receive(read_fn,ctx,buf,count+TAG_BYTES,end) ||
            psa_aead_decrypt(key,PSA_ALG_GCM,iv,sizeof(iv),aad,sizeof(aad),buf,count+TAG_BYTES,
                             plain,BLOCK,&written)!=PSA_SUCCESS || written!=count) goto finish;
        if (!index) {
            esp_app_desc_t desc;
            memcpy(&desc,plain+32,sizeof(desc));
            if (plain[0]!=0xe9 || desc.magic_word!=ESP_APP_DESC_MAGIC_WORD ||
                strncmp(desc.project_name,esp_app_get_description()->project_name,sizeof(desc.project_name)) ||
                !memchr(desc.version,0,sizeof(desc.version)) || !strstr(desc.version,"-g2")) goto finish;
            locked=car_flash_lock();
            if (!locked || !ota_available() || esp_ota_begin(slot,OTA_WITH_SEQUENTIAL_WRITES,&handle)!=ESP_OK) goto finish;
            opened=true;
        }
        if (psa_hash_update(&hash,plain,count)!=PSA_SUCCESS ||
            esp_ota_write(handle,plain,count)!=ESP_OK) goto finish;
        remaining-=count;
    }
    if (psa_hash_finish(&hash,digest,sizeof(digest),&written)!=PSA_SUCCESS ||
        written!=sizeof(digest) || memcmp(digest,aad+20,sizeof(digest))) goto finish;
    opened=false;
    success=esp_ota_end(handle)==ESP_OK && esp_ota_set_boot_partition(slot)==ESP_OK;
finish:
    if (opened) esp_ota_abort(handle);
    psa_hash_abort(&hash);
    if (key) psa_destroy_key(key);
    free(buf);
    if (!success && locked) car_flash_unlock();
    return success;
}

esp_err_t ota_upload(httpd_req_t *r)
{
    int64_t now=esp_timer_get_time(),end=now+120000000;
    if (now>=expires || trial()) return reject(r);
    expires=0;
    if(!install_image(lan_recv,r,r->content_len,challenge,end))return reject(r);
    httpd_resp_sendstr(r,"restarting");
    vTaskDelay(pdMS_TO_TICKS(250));
    esp_restart();
    return ESP_OK;
}

// The existing HTTPS device poll advertises a challenge only when parked.
// LAN and cloud challenges are independent. No update key leaves the board
// or the build computer.
static uint8_t cloud_nonce[16];
static char cloud_id[33];
static int64_t cloud_expires;

bool ota_available(void)
{
#ifdef G2_TRAINING
    if (!training_drained()) return false;
#endif
    return !trial();
}

static void hex_string(char *out,const uint8_t *src,unsigned n)
{
    static const char hex[]="0123456789abcdef";
    for(unsigned i=0;i<n;i++){
        out[i*2]=hex[src[i]>>4];
        out[i*2+1]=hex[src[i]&15];
    }
    out[n*2]=0;
}

bool ota_advertise(char *out,size_t cap)
{
    if(!ota_available())return false;
    int64_t now=esp_timer_get_time();
    if(!cloud_expires || now>=cloud_expires) {
        esp_fill_random(cloud_nonce,sizeof(cloud_nonce));
        hex_string(cloud_id,cloud_nonce,16);
        cloud_expires=now+1800000000LL;
    }
    const esp_app_desc_t *app=esp_app_get_description();
    char elf[65],mac[13];
    uint8_t address[6];
    if(esp_read_mac(address,ESP_MAC_WIFI_STA)!=ESP_OK)return false;
    hex_string(mac,address,6);
    hex_string(elf,app->app_elf_sha256,32);
    int n=snprintf(out,cap,"%s %s %s %s %s",mac,cloud_id,app->version,
                   esp_ota_get_running_partition()->label,elf);
    return n>0 && (size_t)n<cap;
}

static int cloud_recv(void *ctx,uint8_t *p,size_t n)
{
    return esp_http_client_read((esp_http_client_handle_t)ctx,(char *)p,(int)n);
}

void ota_fetch(esp_http_client_handle_t client,const char *url)
{
    if(!ota_available() || esp_timer_get_time()>=cloud_expires)return;
    esp_http_client_set_url(client,url);
    esp_http_client_set_timeout_ms(client,9000);
    esp_http_client_set_method(client,HTTP_METHOD_POST);
    esp_http_client_set_post_field(client,NULL,0);
    bool ok=false;
    if(esp_http_client_open(client,32)!=ESP_OK)goto done;
    if(esp_http_client_write(client,cloud_id,32)!=32)goto done;
    int64_t size=esp_http_client_fetch_headers(client);
    if(esp_http_client_get_status_code(client)!=200 || size<44 || size>0x200000)goto done;
    cloud_expires=0;
    ok=install_image(cloud_recv,client,(size_t)size,cloud_nonce,esp_timer_get_time()+180000000);
done:
    esp_http_client_close(client);
    if(ok){
        vTaskDelay(pdMS_TO_TICKS(250));
        esp_restart();
    }
}
