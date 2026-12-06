#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct {
    i2c_master_dev_handle_t dev;
    bool initialized;
    uint32_t timeout_ms;
} vl53l4cd_t;

esp_err_t vl53l4cd_set_timing(vl53l4cd_t *s, uint8_t timing_budget_ms);
esp_err_t vl53l4cd_init(vl53l4cd_t *s, i2c_master_bus_handle_t bus,
                        uint8_t address, uint32_t timeout_ms);
esp_err_t vl53l4cd_start(vl53l4cd_t *s);
esp_err_t vl53l4cd_stop(vl53l4cd_t *s);
esp_err_t vl53l4cd_read_mm(vl53l4cd_t *s, uint16_t *distance, uint8_t *status);
