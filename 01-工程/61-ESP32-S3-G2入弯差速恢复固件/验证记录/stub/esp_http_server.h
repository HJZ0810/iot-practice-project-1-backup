#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int esp_err_t;
typedef int httpd_req_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define httpd_resp_set_type(r,t) ((void)(r))
#define httpd_resp_set_hdr(r,h,v) ((void)0)
#define httpd_resp_send_chunk(r,row,n) 0
