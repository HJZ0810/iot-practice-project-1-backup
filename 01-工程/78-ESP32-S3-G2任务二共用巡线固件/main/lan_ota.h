#pragma once
#include "esp_http_server.h"
#include <stdbool.h>
bool car_flash_lock(void);
void car_flash_unlock(void);
esp_err_t ota_info(httpd_req_t *req);
esp_err_t ota_upload(httpd_req_t *req);
void ota_boot_check(void);

#include "esp_http_client.h"
bool ota_available(void);
bool ota_advertise(char *out,size_t cap);
void ota_fetch(esp_http_client_handle_t client,const char *url);
