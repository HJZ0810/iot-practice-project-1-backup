#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
typedef struct {
    uint32_t us, generation;
    float yaw_deg, dps;
    uint8_t fault; // current IMU rejection (clears on recovery), see imu_health.h
    uint8_t state; // 0 offline, 1 stationary calibration, 2 fresh
} imu_sample_t;
esp_err_t imu_start(void);
imu_sample_t imu_snapshot(void);
void imu_stationary_allowed(bool idle);
