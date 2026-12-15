#include "setup_web.h"
#include "runtime_api.h"
#include "run_trace.h"

#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "nvs.h"

static const char *TAG = "setup";
static const char auth_namespace[] = "trail_wifi";
static httpd_handle_t server;
static bool wifi_initialized;
static bool radio_started;
static char password[17];
extern const char setup_html_start[] asm("_binary_setup_html_start");

static esp_err_t load_password(void)
{
    nvs_handle_t handle;
    ESP_RETURN_ON_ERROR(nvs_open(auth_namespace, NVS_READWRITE, &handle), TAG, "Wi-Fi NVS");
    size_t size = sizeof(password);
    esp_err_t err = nvs_get_str(handle, "password", password, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND || err == ESP_ERR_NVS_INVALID_LENGTH ||
        (err == ESP_OK && size != sizeof(password))) {
        snprintf(password, sizeof(password), "%08" PRIx32 "%08" PRIx32, esp_random(), esp_random());
        err = nvs_set_str(handle, "password", password);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
    }
    nvs_close(handle);
    return err;
}

static esp_err_t response(httpd_req_t *req, const char *status, const char *text)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, text);
}

static void json_headers(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t page_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    httpd_resp_set_hdr(req, "Content-Security-Policy",
        "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
        "connect-src 'self'; form-action 'self'; frame-ancestors 'none'; base-uri 'none'");
    return httpd_resp_sendstr(req, setup_html_start);
}

static esp_err_t config_get(httpd_req_t *req)
{
    car_config_t config;
    uint32_t revision;
    car_config_snapshot(&config, &revision);
    size_t count;
    const parameter_t *params = settings_parameters(&count);

    json_headers(req);
    char line[300];
    snprintf(line, sizeof(line), "{\"revision\":%" PRIu32 ",\"params\":[", revision);
    if (httpd_resp_sendstr_chunk(req, line) != ESP_OK) {
        return ESP_FAIL;
    }
    for (size_t i = 0; i < count; ++i) {
        const parameter_t *p = &params[i];
        snprintf(line, sizeof(line),
                 "%s{\"key\":\"%s\",\"value\":%" PRId32 ",\"min\":%" PRId32 ",\"max\":%" PRId32
                 ",\"group\":\"%s\",\"label\":\"%s\",\"unit\":\"%s\"}",
                 i ? "," : "", p->key, settings_read(&config, p), p->min, p->max,
                 p->group, p->label, p->unit);
        if (httpd_resp_sendstr_chunk(req, line) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    if (httpd_resp_sendstr_chunk(req, "]}") != ESP_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t status_get(httpd_req_t *req)
{
    car_status_t s;
    car_status_snapshot(&s);
    char split[128] = {0};
    size_t offset = 0;
    for (unsigned i = 0; i < s.laps && i < CAR_MAX_LAPS; ++i) {
        offset += snprintf(split + offset, sizeof(split) - offset,
                           "%s%" PRIu32, i ? "," : "", s.lap_ms[i]);
    }
    trace_info_t trace;
    bool trace_available = trace_info(&trace);
    char body[1050];
    int bytes = snprintf(body, sizeof(body),
        "{\"state\":\"%s\",\"notice\":\"%s\",\"active\":%s,\"preview\":%s,"
        "\"ms\":%" PRIu32 ",\"lap_ms\":[%s],\"lap_source\":%u,\"shots\":%u,\"replies\":%u,\"last_addr\":%u,"
        "\"last_patch\":%d,\"raw_track\":%u,\"track\":%u,"
        "\"raw_ticks\":[%" PRId32 ",%" PRId32 "],\"ticks\":[%" PRId32 ",%" PRId32 "],"
        "\"wheel_mm_s\":[%.0f,%.0f],\"mm\":%.0f,\"duty\":[%.1f,%.1f],\"steer\":%d,\"pan\":%d,"
        "\"trace_count\":%u,\"trace_dropped\":%u}",
        s.state, s.notice, s.active ? "true" : "false", s.calibrating ? "true" : "false",
        s.ms, split, s.lap_source, s.shots, s.replies, s.last_addr, s.last_patch, s.raw_track, s.track,
        s.raw_ticks[0], s.raw_ticks[1], s.forward_ticks[0], s.forward_ticks[1],
        s.speed_mm_s[0], s.speed_mm_s[1], s.distance_mm, s.duty_pct[0], s.duty_pct[1],
        s.steer_us, s.pan_us, trace_available ? (unsigned)trace.count : 0, trace.discarded);
    if (bytes < 0 || (size_t)bytes >= sizeof(body)) {
        return response(req, "500 Internal Server Error", "状态数据超长");
    }
    json_headers(req);
    return httpd_resp_send(req, body, bytes);
}

static esp_err_t trace_get(httpd_req_t *req)
{
    trace_info_t info;
    if (!trace_info(&info)) {
        return response(req, "404 Not Found", "停车后才可读取最近一次运行的车载记录");
    }
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=trail-last-run.csv");
    const char header[] = "ms,mm,raw_gray,line_mask,phase,left_mm_s,right_mm_s,bars,gate,discarded\r\n";
    if (httpd_resp_sendstr_chunk(req, header) != ESP_OK) {
        return ESP_FAIL;
    }
    trace_sample_t batch[16];
    char rows[1400];
    for (size_t offset = 0; offset < info.count;) {
        size_t count = info.count - offset;
        if (count > sizeof(batch) / sizeof(batch[0])) {
            count = sizeof(batch) / sizeof(batch[0]);
        }
        if (!trace_read(info.run, offset, batch, count)) {
            return ESP_FAIL; /* A local BOOT press can begin another run during a download. */
        }
        size_t length = 0;
        for (size_t i = 0; i < count; ++i) {
            trace_sample_t sample = batch[i];
            int n = snprintf(rows + length, sizeof(rows) - length,
                "%" PRIu32 ",%" PRIu32 ",0x%02X,0x%02X,%s,%d,%d,%u,%u,%u\r\n",
                sample.ms, sample.mm, sample.raw_gray, sample.line_mask,
                mission_phase_name(sample.phase), sample.wheel_mm_s[0], sample.wheel_mm_s[1],
                sample.markers & 3U, (sample.markers >> 2) & 3U, info.discarded);
            if (n < 0 || (size_t)n >= sizeof(rows) - length) {
                return ESP_FAIL;
            }
            length += n;
        }
        if (httpd_resp_send_chunk(req, rows, length) != ESP_OK) {
            return ESP_FAIL;
        }
        offset += count;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static const char *receive_form(httpd_req_t *req, char *body, size_t capacity)
{
    char nonce[8];
    char type[80];
    static const char form_type[] = "application/x-www-form-urlencoded";
    if (httpd_req_get_hdr_value_str(req, "X-Car-Config", nonce, sizeof(nonce)) != ESP_OK ||
        strcmp(nonce, "1") ||
        httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type)) != ESP_OK ||
        strncmp(type, form_type, sizeof(form_type) - 1) ||
        (type[sizeof(form_type) - 1] && type[sizeof(form_type) - 1] != ';')) {
        return "请从车载调参页提交参数";
    }
    if (!req->content_len || req->content_len >= capacity) {
        return "参数表单长度不正确";
    }
    size_t received = 0;
    while (received < req->content_len) {
        int part = httpd_req_recv(req, body + received, req->content_len - received);
        if (part <= 0) {
            return "读取参数表单超时";
        }
        received += part;
    }
    if (memchr(body, 0, received)) {
        return "参数表单包含无效字符";
    }
    body[received] = 0;
    return NULL;
}

static bool parse_number(const char *text, int32_t *number)
{
    if (!isdigit((unsigned char)(*text == '-' ? text[1] : text[0]))) {
        return false;
    }
    char *end;
    errno = 0;
    intmax_t n = strtoimax(text, &end, 10);
    if (*end || errno || n < INT32_MIN || n > INT32_MAX) {
        return false;
    }
    *number = (int32_t)n;
    return true;
}

static bool parse_revision(const char *text, uint32_t *value)
{
    if (!isdigit((unsigned char)text[0])) {
        return false;
    }
    char *end;
    errno = 0;
    uintmax_t n = strtoumax(text, &end, 10);
    if (*end || errno || n > UINT32_MAX) {
        return false;
    }
    *value = (uint32_t)n;
    return true;
}

static esp_err_t config_post(httpd_req_t *req)
{
    _Static_assert(sizeof(car_config_t) / sizeof(int32_t) <= 64, "form fields exceed bitmap");
    char body[2400];
    const char *problem = receive_form(req, body, sizeof(body));
    if (problem) {
        return response(req, "400 Bad Request", problem);
    }

    size_t count;
    const parameter_t *params = settings_parameters(&count);
    uint32_t current, desired = 0;
    car_config_t config;
    car_config_snapshot(&config, &current);
    bool have_revision = false;
    uint64_t fields = 0;

    char *context = NULL;
    for (char *pair = strtok_r(body, "&", &context); pair; pair = strtok_r(NULL, "&", &context)) {
        char *separator = strchr(pair, '=');
        if (!separator) {
            return response(req, "400 Bad Request", "参数格式应为键名和整数");
        }
        *separator++ = '\0';
        if (!strcmp(pair, "revision")) {
            if (have_revision || !parse_revision(separator, &desired)) {
                return response(req, "400 Bad Request", "参数版本号无效");
            }
            have_revision = true;
            continue;
        }
        size_t i = 0;
        while (i < count && strcmp(params[i].key, pair)) {
            ++i;
        }
        int32_t number;
        if (i == count || (fields & (UINT64_C(1) << i)) || !parse_number(separator, &number)) {
            return response(req, "400 Bad Request", "存在未知、重复或无效参数");
        }
        *settings_value(&config, &params[i]) = number;
        fields |= UINT64_C(1) << i;
    }
    if (!have_revision || !fields) {
        return response(req, "400 Bad Request", "参数表单缺少字段");
    }
    if (desired != current) {
        return response(req, "409 Conflict", "参数已被更新，请重新读取后再编辑");
    }
    problem = settings_validate(&config);
    if (problem) {
        return response(req, "422 Unprocessable Content", problem);
    }
    problem = car_config_commit(&config, desired);
    return problem ? response(req, "409 Conflict", problem) :
                     response(req, "200 OK", "参数已保存");
}

static esp_err_t preview_post(httpd_req_t *req)
{
    char body[32];
    const char *problem = receive_form(req, body, sizeof(body));
    if (problem) {
        return response(req, "400 Bad Request", problem);
    }
    char *pan_field = strstr(body, "&pan=");
    if (strncmp(body, "steer=", 6) || !pan_field || pan_field < body + 6) {
        return response(req, "400 Bad Request", "舵机位置无效");
    }
    *pan_field = 0;
    int32_t steer, pan;
    if (!parse_number(body + 6, &steer) || !parse_number(pan_field + 5, &pan) ||
        steer < -1 || steer > 1 || pan < -1 || pan > 1) {
        return response(req, "400 Bad Request", "舵机位置无效");
    }
    return car_set_preview(steer, pan) ? response(req, "200 OK", "静态对位生效，3 秒后回中") :
           response(req, "409 Conflict", "发车和运行期间无法对位");
}

esp_err_t setup_radio_set(bool on)
{
    if (!wifi_initialized) {
        return on ? ESP_ERR_INVALID_STATE : ESP_OK;
    }
    if (on == radio_started) {
        return ESP_OK;
    }
    esp_err_t err = on ? esp_wifi_start() : esp_wifi_stop();
    if (err == ESP_OK) {
        radio_started = on;
        ESP_LOGI(TAG, "Setup radio %s", on ? "on" : "off");
    }
    return err;
}

esp_err_t setup_web_init(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "network interface");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    if (!esp_netif_create_default_wifi_ap()) {
        return ESP_ERR_NO_MEM;
    }
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "Wi-Fi driver");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "Wi-Fi mode");

    uint8_t mac[6];
    ESP_RETURN_ON_ERROR(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP), TAG, "AP MAC");
    ESP_RETURN_ON_ERROR(load_password(), TAG, "AP password");
    wifi_config_t config = {.ap = {
        .channel = 6, .max_connection = 3, .authmode = WIFI_AUTH_WPA2_PSK,
        .pmf_cfg = {.required = false},
    }};
    config.ap.ssid_len = snprintf((char *)config.ap.ssid, sizeof(config.ap.ssid),
                                  "TRAIL-%02X%02X%02X", mac[3], mac[4], mac[5]);
    memcpy(config.ap.password, password, sizeof(password));
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &config), TAG, "AP configuration");

    httpd_config_t http = HTTPD_DEFAULT_CONFIG();
    http.stack_size = 7168;
    http.max_uri_handlers = 6;
    http.recv_wait_timeout = 2;
    http.send_wait_timeout = 2;
    http.lru_purge_enable = true;
    ESP_RETURN_ON_ERROR(httpd_start(&server, &http), TAG, "local HTTP");
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = page_get},
        {.uri = "/api/config", .method = HTTP_GET, .handler = config_get},
        {.uri = "/api/config", .method = HTTP_POST, .handler = config_post},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/trace.csv", .method = HTTP_GET, .handler = trace_get},
        {.uri = "/api/preview", .method = HTTP_POST, .handler = preview_post},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        esp_err_t registered = httpd_register_uri_handler(server, &routes[i]);
        if (registered != ESP_OK) {
            httpd_stop(server);
            server = NULL;
            return registered;
        }
    }
    wifi_initialized = true;
    ESP_RETURN_ON_ERROR(setup_radio_set(true), TAG, "AP start");
    /* Only the local USB console exposes the device-specific setup credential. */
    ESP_LOGI(TAG, "Setup SSID: %s | password: %s | http://192.168.4.1/",
             (char *)config.ap.ssid, password);
    return ESP_OK;
}
