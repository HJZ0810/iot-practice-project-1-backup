#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t setup_web_init(void);
esp_err_t setup_radio_set(bool on);
