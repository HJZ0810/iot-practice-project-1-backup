#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

esp_err_t setup_web_init(void);
const char *car_lan_key(void);
size_t car_status_wire(char *body,size_t capacity);
size_t car_status_json(char *body, size_t capacity);
int car_command_apply(char *body, bool relayed, const char **message);
