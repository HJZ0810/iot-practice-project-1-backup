#include "lan_ota.h"
#include "runtime_api.h"
#include "ota_private.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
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
            esp_ota_mark_app_valid_cancel_rollback()==ESP_OK) return;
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

static bool receive(httpd_req_t *r,uint8_t *p,size_t n,int64_t end)
{
    while (n) {
        if (esp_timer_get_time()>end) return false;
        int got=httpd_req_recv(r,(char *)p,n);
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

esp_err_t ota_upload(httpd_req_t *r)
{
    int64_t now=esp_timer_get_time(),end=now+120000000;
    if (now>=expires || trial()) return reject(r);
    expires=0;
    // Wire header = nonce prefix (8), little-endian size (4), SHA-256 (32).
    // Authenticate challenge, size and digest on every indexed GCM block.
    uint8_t iv[12]={0},aad[52],digest[32];
    memcpy(aad,challenge,16);
    if (r->content_len<44 || !receive(r,iv,8,end) || !receive(r,aad+16,36,end)) return reject(r);
    uint32_t bytes;
    memcpy(&bytes,aad+16,4);
    const esp_partition_t *slot=esp_ota_get_next_update_partition(NULL);
    if (!slot || bytes<BLOCK || bytes>slot->size ||
        r->content_len!=44+bytes+TAG_BYTES*((bytes+BLOCK-1)/BLOCK)) return reject(r);
    uint8_t *buf=malloc(2*BLOCK+TAG_BYTES);
    if (!buf) return reject(r);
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
        if (!receive(r,buf,count+TAG_BYTES,end) ||
            psa_aead_decrypt(key,PSA_ALG_GCM,iv,sizeof(iv),aad,sizeof(aad),buf,count+TAG_BYTES,
                             plain,BLOCK,&written)!=PSA_SUCCESS || written!=count) goto finish;
        if (!index) {
            esp_app_desc_t desc;
            memcpy(&desc,plain+32,sizeof(desc));
            if (plain[0]!=0xe9 || desc.magic_word!=ESP_APP_DESC_MAGIC_WORD ||
                strncmp(desc.project_name,esp_app_get_description()->project_name,sizeof(desc.project_name)) ||
                !memchr(desc.version,0,sizeof(desc.version)) || !strstr(desc.version,"-g2")) goto finish;
            locked=car_flash_lock();
            if (!locked || esp_ota_begin(slot,OTA_WITH_SEQUENTIAL_WRITES,&handle)!=ESP_OK) goto finish;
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
    if (!success) {
        if (locked) car_flash_unlock();
        return reject(r);
    }
    httpd_resp_sendstr(r,"restarting");
    vTaskDelay(pdMS_TO_TICKS(250));
    esp_restart();
    return ESP_OK;
}
