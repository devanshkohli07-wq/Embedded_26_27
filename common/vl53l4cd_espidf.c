
#include "vl53l4cd_espidf.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>
#include <stdint.h>

#define TAG "VL53L4CD"

#define I2C_SPEED_HZ       100000
#define I2C_TIMEOUT_MS     100

#define REG_START          0x0087
#define REG_READY          0x0031
#define REG_CLEAR          0x0086
#define REG_STATUS         0x0089
#define REG_DISTANCE       0x0096
#define REG_OSC            0x0006
#define REG_RANGE_A        0x005E
#define REG_RANGE_B        0x0061
#define REG_INTER          0x006C
#define REG_FW             0x00E5
#define REG_MODEL          0x010F

static const uint8_t default_cfg[0x58] = {
    0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10,
    0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00,
    0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b,
    0x00, 0x00, 0x02, 0x14, 0x21, 0x00, 0x00, 0x05,
    0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38,
    0xff, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01, 0xcc,
    0x07, 0x01, 0xf1, 0x05, 0x00, 0xa0, 0x00, 0x80,
    0x08, 0x38, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x89,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
    0x07, 0x05, 0x06, 0x06, 0x00, 0x00, 0x02, 0xc7,
    0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00
};

/* ---------------- REGISTER WRITE ---------------- */

static esp_err_t wr(
    vl53l4cd_t *s,
    uint16_t reg,
    const uint8_t *data,
    size_t n)
{
    uint8_t buf[2 + 32];

    if (n > 32) {
        return ESP_ERR_INVALID_SIZE;
    }

    buf[0] = (uint8_t)(reg >> 8);
    buf[1] = (uint8_t)(reg & 0xFF);

    memcpy(buf + 2, data, n);

    return i2c_master_transmit(
        s->dev,
        buf,
        n + 2,
        I2C_TIMEOUT_MS
    );
}

/* ---------------- REGISTER READ ---------------- */

static esp_err_t rd(
    vl53l4cd_t *s,
    uint16_t reg,
    uint8_t *data,
    size_t n)
{
    uint8_t address[2] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF)
    };

    return i2c_master_transmit_receive(
        s->dev,
        address,
        2,
        data,
        n,
        I2C_TIMEOUT_MS
    );
}

/* ---------------- REGISTER HELPERS ---------------- */

static esp_err_t w8(vl53l4cd_t *s, uint16_t reg, uint8_t value)
{
    return wr(s, reg, &value, 1);
}

static esp_err_t w16(vl53l4cd_t *s, uint16_t reg, uint16_t value)
{
    uint8_t b[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)value
    };

    return wr(s, reg, b, 2);
}

static esp_err_t w32(vl53l4cd_t *s, uint16_t reg, uint32_t value)
{
    uint8_t b[4] = {
        (uint8_t)(value >> 24),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 8),
        (uint8_t)value
    };

    return wr(s, reg, b, 4);
}

static esp_err_t r8(vl53l4cd_t *s, uint16_t reg, uint8_t *value)
{
    return rd(s, reg, value, 1);
}

static esp_err_t r16(vl53l4cd_t *s, uint16_t reg, uint16_t *value)
{
    uint8_t b[2];

    esp_err_t err = rd(s, reg, b, 2);

    if (err == ESP_OK) {
        *value = ((uint16_t)b[0] << 8) | b[1];
    }

    return err;
}

static esp_err_t r32(vl53l4cd_t *s, uint16_t reg, uint32_t *value)
{
    uint8_t b[4];

    esp_err_t err = rd(s, reg, b, 4);

    if (err == ESP_OK) {
        *value =
            ((uint32_t)b[0] << 24) |
            ((uint32_t)b[1] << 16) |
            ((uint32_t)b[2] << 8) |
            b[3];
    }

    return err;
}

/* ---------------- WAIT FOR DATA READY ---------------- */

static esp_err_t wait_ready(vl53l4cd_t *s)
{
    TickType_t start = xTaskGetTickCount();

    uint8_t value = 0;

    while (
        (xTaskGetTickCount() - start) <
        pdMS_TO_TICKS(s->timeout_ms)
    ) {
        esp_err_t err = r8(s, REG_READY, &value);

        if (err != ESP_OK) {
            return err;
        }

        if ((value & 0x01) == 0) {
            return ESP_OK;
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    return ESP_ERR_TIMEOUT;
}

/* ---------------- TIMING CONFIGURATION ---------------- */

esp_err_t vl53l4cd_set_timing(
    vl53l4cd_t *s,
    uint8_t budget)
{
    if (!s || !s->initialized || budget < 10 || budget > 200) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t osc = 0;

    esp_err_t err = r16(s, REG_OSC, &osc);

    if (err != ESP_OK) {
        return err;
    }

    if (osc == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint32_t budget_us = (uint32_t)budget * 1000;

    uint32_t macro =
        ((uint32_t)2304 * (0x40000000u / osc)) >> 6;

    err = w32(s, REG_INTER, 0);

    if (err != ESP_OK) {
        return err;
    }

    budget_us -= 2500;
    budget_us <<= 12;

    uint32_t tmp = (macro * 16) >> 6;

    uint32_t ls =
        (budget_us + (tmp >> 1)) / tmp - 1;

    uint8_t ms = 0;

    while (ls > 0xFF) {
        ls >>= 1;
        ms++;
    }

    err = w16(
        s,
        REG_RANGE_A,
        ((uint16_t)ms << 8) | (uint16_t)ls
    );

    if (err != ESP_OK) {
        return err;
    }

    tmp = (macro * 12) >> 6;

    ls =
        (budget_us + (tmp >> 1)) / tmp - 1;

    ms = 0;

    while (ls > 0xFF) {
        ls >>= 1;
        ms++;
    }

    return w16(
        s,
        REG_RANGE_B,
        ((uint16_t)ms << 8) | (uint16_t)ls
    );
}

/* ---------------- LIDAR INITIALIZATION ---------------- */

esp_err_t vl53l4cd_init(
    vl53l4cd_t *s,
    i2c_master_bus_handle_t bus,
    uint8_t address,
    uint32_t timeout_ms)
{
    if (!s || !bus) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(s, 0, sizeof(*s));

    s->timeout_ms = timeout_ms ? timeout_ms : 3000;

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = I2C_SPEED_HZ
    };

    esp_err_t err = i2c_master_bus_add_device(
        bus,
        &cfg,
        &s->dev
    );

    if (err != ESP_OK) {
        return err;
    }

    uint16_t model = 0;

    err = r16(s, REG_MODEL, &model);

    if (err != ESP_OK) {
        return err;
    }

    if (model != 0xEBAA) {
        ESP_LOGE(
            TAG,
            "Wrong sensor ID: 0x%04X (expected 0xEBAA)",
            model
        );

        return ESP_ERR_NOT_SUPPORTED;
    }

    ESP_LOGI(TAG, "Sensor ID verified: 0x%04X", model);

    /* Wait for sensor boot */

    uint8_t fw = 0;

    TickType_t start = xTaskGetTickCount();

    do {
        err = r8(s, REG_FW, &fw);

        if (err != ESP_OK) {
            return err;
        }

        if (fw == 3) {
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(2));

    } while (
        (xTaskGetTickCount() - start) <
        pdMS_TO_TICKS(s->timeout_ms)
    );

    if (fw != 3) {
        ESP_LOGE(TAG, "Sensor boot timeout");
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Sensor boot complete");

    /* Load default configuration */

    err = w8(s, 0x002D, 0x00);
    if (err != ESP_OK) return err;

    err = w8(s, 0x002E, 0x01);
    if (err != ESP_OK) return err;

    err = w8(s, 0x002F, 0x01);
    if (err != ESP_OK) return err;

    for (
        size_t offset = 0;
        offset < sizeof(default_cfg);
    ) {
        size_t n = sizeof(default_cfg) - offset;

        if (n > 30) {
            n = 30;
        }

        err = wr(
            s,
            (uint16_t)(0x0030 + offset),
            default_cfg + offset,
            n
        );

        if (err != ESP_OK) {
            return err;
        }

        offset += n;
    }

    ESP_LOGI(TAG, "Default configuration loaded");

    /* VHV initialization */

    err = w8(s, REG_START, 0x40);
    if (err != ESP_OK) return err;

    err = wait_ready(s);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "VHV data-ready timeout");
        return err;
    }

    err = w8(s, REG_CLEAR, 0x01);
    if (err != ESP_OK) return err;

    err = w8(s, REG_START, 0x80);
    if (err != ESP_OK) return err;

    err = w8(s, 0x0008, 0x09);
    if (err != ESP_OK) return err;

    err = w8(s, 0x000B, 0x00);
    if (err != ESP_OK) return err;

    err = w16(s, 0x0024, 0x0500);
    if (err != ESP_OK) return err;

    s->initialized = true;

    err = vl53l4cd_set_timing(s, 50);

    if (err != ESP_OK) {
        s->initialized = false;
        return err;
    }

    ESP_LOGI(TAG, "VL53L4CD initialized successfully");

    return ESP_OK;
}

/* ---------------- START RANGING ---------------- */

esp_err_t vl53l4cd_start(vl53l4cd_t *s)
{
    if (!s || !s->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return w8(s, REG_START, 0x21);
}

/* ---------------- STOP RANGING ---------------- */

esp_err_t vl53l4cd_stop(vl53l4cd_t *s)
{
    if (!s || !s->dev) {
        return ESP_ERR_INVALID_STATE;
    }

    return w8(s, REG_START, 0x80);
}

/* ---------------- READ DISTANCE ---------------- */

esp_err_t vl53l4cd_read_mm(
    vl53l4cd_t *s,
    uint16_t *distance,
    uint8_t *status)
{
    if (!s || !s->initialized || !distance) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = wait_ready(s);

    if (err != ESP_OK) {
        return err;
    }

    uint8_t data[15];

    err = rd(s, REG_STATUS, data, sizeof(data));

    if (err != ESP_OK) {
        return err;
    }

    static const uint8_t status_map[24] = {
        255, 255, 255, 5, 2, 4, 1, 7,
        3, 0, 255, 255, 9, 13, 255, 255,
        255, 255, 10, 6, 255, 255, 11, 12
    };

    uint8_t range_status = data[0] & 0x1F;

    if (range_status < 24) {
        range_status = status_map[range_status];
    } else {
        range_status = 255;
    }

    if (status) {
        *status = range_status;
    }

    *distance =
        ((uint16_t)data[13] << 8) | data[14];

    err = w8(s, REG_CLEAR, 0x01);

    return err;
}
