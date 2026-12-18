#pragma once
#include "esp_http_server.h"
#include <stdbool.h>
bool car_flash_lock(void);
void car_flash_unlock(void);

esp_err_t ota_upload(httpd_req_t *req);
bool ota_confirmed(void);
void ota_boot_check(void);

