#include "runtime_api.h"
#include "cloud_control.h"
#include "lan_ota.h"
#include <strings.h>
#ifdef G2_TRAINING
#include "training.h"
#endif
#include "course.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "setup_web.h"
#include "test_log.h"

#if __has_include("trail_cloud_private.h")
#include "trail_cloud_private.h"
#endif

#ifndef TRAIL_CLOUD_URL
#define TRAIL_CLOUD_URL ""
#define TRAIL_CLOUD_TOKEN ""
#endif

typedef struct {
    char *text;
    size_t used, cap;
    bool overflow,offered,stream;
} response_buffer_t;

typedef struct {
    uint32_t id;
    int code;
    char body[16000];
    size_t length;
} command_result_t;

static const char *TAG = "cloud_control";
static bool online;
static inline bool cloud_paused(void)
{
    return car_race_active();
}

void cloud_network_ready(bool ready)
{
    __atomic_store_n(&online, ready, __ATOMIC_RELEASE);
}

static esp_err_t receive_response(esp_http_client_event_t *event)
{
    response_buffer_t *buffer = event->user_data;
    if(buffer->stream)return ESP_OK;
    if(event->event_id==HTTP_EVENT_ON_HEADER && event->header_key && event->header_value &&
       !strcasecmp(event->header_key,"X-G2-Update") && !strcmp(event->header_value,"1"))
        buffer->offered=true;
    if (event->event_id == HTTP_EVENT_ON_DATA && event->data_len > 0) {
        size_t length = event->data_len;
        if (length >= buffer->cap - buffer->used) {
            buffer->overflow = true;
            return ESP_OK;
        }
        memcpy(buffer->text + buffer->used, event->data, length);
        buffer->used += length;
        buffer->text[buffer->used] = 0;
    }
    return ESP_OK;
}

static int exchange(esp_http_client_handle_t client, response_buffer_t *response,
                    esp_http_client_method_t method, const char *body, size_t length,
                    const char *diagnostic)
{
    response->offered=false;
    response->used = 0;
    response->overflow = false;
    response->text[0] = 0;
    esp_http_client_set_method(client, method);
    esp_http_client_set_post_field(client, body, length);
    if(cloud_paused())return 0;
    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK || response->overflow) {
        if (diagnostic) {
            int tls = 0, tls_flags = 0;
            esp_err_t transport = esp_http_client_get_and_clear_last_tls_error(client, &tls, &tls_flags);
            ESP_LOGW(TAG, "%s: %s, errno=%d, tls=%s/%d flags=%d, overflow=%d",
                     diagnostic, esp_err_to_name(err), esp_http_client_get_errno(client),
                     esp_err_to_name(transport), tls, tls_flags, response->overflow);
        }
        esp_http_client_close(client);
        return 0;
    }
    return esp_http_client_get_status_code(client);
}

static void run_command(esp_http_client_handle_t local, char *reply, command_result_t *result)
{
    char *end;
    unsigned long id = strtoul(reply, &end, 10);
    if (!id || end == reply || *end != '\n' || id > UINT32_MAX) {
        return;
    }
    char *kind = end + 1;
    char *body = strchr(kind, '\n');
    if (!body) {
        return;
    }
    *body++ = '\0';
    const char *path;
    esp_http_client_method_t method = HTTP_METHOD_POST;
    if (!strcmp(kind, "cmd")) {
        const char *message;
        result->id = (uint32_t)id;
        result->code = car_command_apply(body, true, &message);
        result->length = (size_t)snprintf(result->body, sizeof(result->body), "%s", message);
        return;
    }
    if (!strcmp(kind, "config-get")) {
        path = "http://127.0.0.1/api/config";
        method = HTTP_METHOD_GET;
    } else if (!strcmp(kind, "config-set")) {
        path = "http://127.0.0.1/api/config";
    } else if (!strcmp(kind, "course-select")) {
        path = "http://127.0.0.1/api/course-select";
    } else {
        return;
    }

    result->id = (uint32_t)id;
    response_buffer_t received = {.text = result->body, .cap = sizeof(result->body)};
    esp_http_client_set_url(local, path);
    esp_http_client_set_user_data(local, &received);
    if (method == HTTP_METHOD_POST) {
        /* A prior GET clears Content-Type in esp_http_client_set_post_field. */
        esp_http_client_set_header(local, "X-Car-Config", "1");
        esp_http_client_set_header(local, "Content-Type", "application/x-www-form-urlencoded");
    }
    result->code = exchange(local, &received, method, method == HTTP_METHOD_POST ? body : NULL,
                            method == HTTP_METHOD_POST ? strlen(body) : 0, "local command");
    result->length = received.used;
    if (!result->code) {
        static const char error[] = "本地控制接口超时";
        memcpy(result->body, error, sizeof(error));
        result->length = sizeof(error) - 1;
        result->code = 503;
    }
}

static void cloud_worker(void *unused)
{
    (void)unused;
    static char sent[19200], reply[2500], live[2048], upload[COURSE_UPLOAD_CAP];
    static command_result_t result;
    response_buffer_t remote_response = {.text = reply, .cap = sizeof(reply)};
    esp_http_client_config_t external = {
        .url = TRAIL_CLOUD_URL, .crt_bundle_attach = esp_crt_bundle_attach,
        .event_handler = receive_response, .user_data = &remote_response,
        .timeout_ms = 14000, .disable_auto_redirect = true,
        .keep_alive_enable = true,
#if CONFIG_ESP_TLS_CLIENT_SESSION_TICKETS
        .save_client_session = true,
#endif
    };
    esp_http_client_config_t internal = {
        .url = "http://127.0.0.1/api/config",
        .event_handler = receive_response, .timeout_ms = 750,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t server = esp_http_client_init(&external);
    esp_http_client_handle_t car = esp_http_client_init(&internal);
    if (!server || !car) {
        if (server) esp_http_client_cleanup(server);
        if (car) esp_http_client_cleanup(car);
        ESP_LOGE(TAG, "Could not initialize diagnostic transport");
        vTaskDelete(NULL);
        return;
    }
    esp_http_client_set_header(server, "Authorization", "Bearer " TRAIL_CLOUD_TOKEN);
    esp_http_client_set_header(server, "X-Trail-Key", car_lan_key());
    esp_http_client_set_header(server, "Content-Type", "application/octet-stream");
    esp_http_client_set_header(car, "X-Car-Config", "1");
    esp_http_client_set_header(car, "Content-Type", "application/x-www-form-urlencoded");

    uint32_t boot = esp_random(), sequence = 0;
    bool reported = false;
    bool compact=true;
#ifdef G2_TRAINING
    int64_t retry_training = 0;
#endif
    int64_t next_offer=0;
    int64_t retry_notice = 0, retry_upload = 0;
    for (;;) {
        if(cloud_paused()){
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (!__atomic_load_n(&online, __ATOMIC_ACQUIRE)) {
            if (reported) {
                esp_http_client_close(server);
                reported = false;
            }
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }
        size_t status_len = compact ? car_status_wire(live,sizeof(live)) :
            car_status_json(live, sizeof(live) - 1);
        if (!status_len) {
            vTaskDelay(pdMS_TO_TICKS(70));
            continue;
        }
        int64_t now = esp_timer_get_time();
        bool log_error = now >= retry_notice;

        int count = snprintf(sent, sizeof(sent), "%" PRIu32 " %" PRIu32 " %d %u %u\n",
                             boot, result.id, result.code, (unsigned)result.length, (unsigned)status_len);
        if (count < 0 || (size_t)count + result.length + status_len >= sizeof(sent)) {
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }
        size_t used = count;
        memcpy(sent + used, result.body, result.length);
        used += result.length;
        memcpy(sent + used, live, status_len);
        used += status_len;

        uint32_t last = sequence;
        // Leave bandwidth for command renewal. Buffer the remaining samples
        // locally until the manual command finishes.
        car_status_t status;
        car_status_snapshot(&status);
        bool manual=!strcmp(status.state,"manual");
        unsigned budget=manual ? 1 : status.competition==1 ? 8 : 4;
        for (unsigned logs = 0; logs < budget && sizeof(sent) - used >= TEST_LOG_LINE_CAPACITY; ++logs) {
            size_t n = compact ? test_log_wire(last,&last,sent+used,sizeof(sent)-used) :
                test_log_next(last, &last, sent + used, sizeof(sent) - used);
            if (!n) break;
            used += n;
        }
        esp_http_client_set_timeout_ms(server, manual && reported ? 1100 : reported ? 2400 : 9000);
        bool advertised=false;
        if(status.ready && now>=next_offer){
            char beacon[180];
            next_offer=now+3000000;
            if(ota_advertise(beacon,sizeof(beacon)))
                advertised=esp_http_client_set_header(server,"X-G2-Boot",beacon)==ESP_OK;
        }
        int code = exchange(server, &remote_response, HTTP_METHOD_POST, sent, used,
                            log_error ? "HTTPS relay" : NULL);
        if(advertised)esp_http_client_delete_header(server,"X-G2-Boot");
        if (code==400 && compact) {
            // Older relay: retry the same unacknowledged batch as JSON.
            compact=false;
            continue;
        }
        if (code == 200 || code == 204) {
            sequence = last;
            result.id = 0;
            result.length = 0;
            result.code = 0;
            if (!reported) {
                reported = true;
                ESP_LOGI(TAG, "HTTPS relay connected");
                test_log_network("cloud_connected", code);
            }
            if(cloud_paused())continue;
            if (code == 200) {
                run_command(car, reply, &result);
                continue;
            }
            car_status_snapshot(&status);
            if(advertised && remote_response.offered && status.ready && !cloud_paused()){
                remote_response.stream=true;
                ota_fetch(server,TRAIL_CLOUD_URL "?ota=1");
                remote_response.stream=false;
                esp_http_client_set_url(server,TRAIL_CLOUD_URL);
                continue;
            }
            if (status.ready && now >= retry_upload) {
                uint32_t epoch;
                size_t length = course_upload_read(upload, sizeof(upload), &epoch);
                if (length) {
                    esp_http_client_set_url(server, TRAIL_CLOUD_URL "?course=1");
                    esp_http_client_set_timeout_ms(server, 4000);
                    int uploaded = exchange(server, &remote_response, HTTP_METHOD_POST, upload, length, NULL);
                    esp_http_client_set_url(server, TRAIL_CLOUD_URL);
                    if (uploaded == 200 || uploaded == 422) course_upload_ack(epoch, uploaded == 200);
                    retry_upload = now + 3000000;
                }
            }
#ifdef G2_TRAINING
            // Acknowledge each block independently, without a full status
            // exchange between every pair. Yield to control traffic after
            // four requests or 850 ms, whichever comes first.
            int64_t burst_start=esp_timer_get_time();
            for(unsigned batch=0; batch<4 && burst_start>=retry_training; ++batch){
                car_status_snapshot(&status);
                if(!status.ready || cloud_paused() ||
                   esp_timer_get_time()-burst_start>=850000)break;
                size_t bytes = training_packet(sent,sizeof(sent));
                if (!bytes)break;
                car_status_snapshot(&status);
                if(!status.ready || cloud_paused())break;
                esp_http_client_set_url(server, TRAIL_CLOUD_URL "?training=1");
                esp_http_client_set_timeout_ms(server, 4000);
                int result_code = exchange(server,&remote_response,HTTP_METHOD_POST,sent,bytes,NULL);
                esp_http_client_set_url(server, TRAIL_CLOUD_URL);
                training_ack(result_code,reply);
                if(result_code!=200){
                    retry_training=esp_timer_get_time()+3000000;
                    break;
                }
                if(!training_backlog())break;
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            if(status.ready && training_backlog() && esp_timer_get_time()>=retry_training){
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }
#endif
            /* The round trip already paces command polling. Don't add
               70 ms to every manual heartbeat or to a waiting stop. */
            vTaskDelay(pdMS_TO_TICKS(!strcmp(status.state,"manual") ? 10 : 55));
        } else {
            if (reported || log_error) {
                reported = false;
                ESP_LOGW(TAG, "HTTPS relay status %d", code);
                test_log_network("cloud_disconnected", code);
                retry_notice = now + 7000000;
            }
            vTaskDelay(pdMS_TO_TICKS(code == 401 || code == 403 ? 3000 : manual ? 50 : 260));
        }
    }
}

esp_err_t cloud_control_start(void)
{
    if (!TRAIL_CLOUD_URL[0]) {
        return ESP_OK;
    }
    /* Software certificate verification can occupy a core for multiple seconds.
       Share time slices with IDLE0 so its watchdog continues running. */
    return xTaskCreatePinnedToCore(cloud_worker, "trail_cloud", 7168, NULL, tskIDLE_PRIORITY,
                                  NULL, 0) == pdPASS ?
           ESP_OK : ESP_ERR_NO_MEM;
}
