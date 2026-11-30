/*
 * VL53L4CD driver for ESP-IDF (I2C master driver).
 *
 * The register sequence, the default configuration table and the timing
 * budget encoding are taken from ST's VL53L4CD ultra-lite driver, as
 * published in https://github.com/stm32duino/VL53L4CD (src/vl53l4cd_api.cpp,
 * V1.0.0), which carries this notice:
 *
 * COPYRIGHT(c) 2021 STMicroelectronics
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its contributors
 *      may be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "vl53l4cd.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_OSC_FREQUENCY             0x0006
#define REG_VHV_CONFIG_LOOP_BOUND     0x0008
#define REG_VHV_CONFIG_INIT           0x000B
#define REG_0x0024                    0x0024
#define REG_DEFAULT_CONFIG_FIRST      0x002D
#define REG_GPIO_HV_MUX_CTRL          0x0030
#define REG_RANGE_CONFIG_A            0x005E
#define REG_RANGE_CONFIG_B            0x0061
#define REG_INTERMEASUREMENT_MS       0x006C
#define REG_SYSTEM_INTERRUPT_CLEAR    0x0086
#define REG_SYSTEM_START              0x0087
#define REG_RESULT_RANGE_STATUS       0x0089
#define REG_FIRMWARE_SYSTEM_STATUS    0x00E5
#define REG_IDENTIFICATION_MODEL_ID   0x010F

#define SYSTEM_START_STOP       0x00
#define SYSTEM_START_CONTINUOUS 0x21
#define SYSTEM_START_VHV        0x40
#define FIRMWARE_BOOTED         0x03

#define I2C_TIMEOUT_MS   20
#define BOOT_TIMEOUT_MS  1000
/* RESULT__RANGE_STATUS (0x0089) .. RESULT__DISTANCE (0x0096, 2 bytes). */
#define RESULT_BLOCK_SIZE 15

static const char *TAG = "vl53l4cd";

/* Registers 0x2D..0x87 (VL53L4CD_DEFAULT_CONFIGURATION of the ULD). */
static const uint8_t k_default_config[] = {
    0x12, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, /* 0x2D */
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x14, 0x21, /* 0x3D */
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, /* 0x4D */
    0x00, 0x01, 0xcc, 0x07, 0x01, 0xf1, 0x05, 0x00, 0xa0, 0x00, 0x80, 0x08, 0x38, 0x00, 0x00, 0x00, /* 0x5D */
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00, /* 0x6D */
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,                               /* 0x7D */
};
_Static_assert(sizeof(k_default_config) == 0x87 - 0x2D + 1, "VL53L4CD default configuration covers 0x2D..0x87");

/* RESULT__RANGE_STATUS & 0x1F to the ULD range status. */
static const uint8_t k_range_status[24] = {
    255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255, 9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12,
};

static esp_err_t read_registers(vl53l4cd_t *tof, uint16_t reg, uint8_t *data, size_t length)
{
    const uint8_t index[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    return i2c_master_transmit_receive(tof->dev, index, sizeof(index), data, length, I2C_TIMEOUT_MS);
}

static esp_err_t write_registers(vl53l4cd_t *tof, uint16_t reg, const uint8_t *data, size_t length)
{
    uint8_t buffer[2 + sizeof(k_default_config)];
    if (length > sizeof(k_default_config)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buffer[0] = (uint8_t)(reg >> 8);
    buffer[1] = (uint8_t)reg;
    memcpy(&buffer[2], data, length);
    return i2c_master_transmit(tof->dev, buffer, 2 + length, I2C_TIMEOUT_MS);
}

static esp_err_t write_u8(vl53l4cd_t *tof, uint16_t reg, uint8_t value)
{
    return write_registers(tof, reg, &value, 1);
}

static esp_err_t write_u16(vl53l4cd_t *tof, uint16_t reg, uint16_t value)
{
    const uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)value};
    return write_registers(tof, reg, data, sizeof(data));
}

static esp_err_t write_u32(vl53l4cd_t *tof, uint16_t reg, uint32_t value)
{
    const uint8_t data[4] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8), (uint8_t)value};
    return write_registers(tof, reg, data, sizeof(data));
}

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static esp_err_t read_u16(vl53l4cd_t *tof, uint16_t reg, uint16_t *value)
{
    uint8_t data[2];
    const esp_err_t err = read_registers(tof, reg, data, sizeof(data));
    if (err == ESP_OK) {
        *value = be16(data);
    }
    return err;
}

/* VL53L4CD_CheckForDataReady: GPIO__TIO_HV_STATUS bit 0 equals the active interrupt level. */
static esp_err_t data_ready(vl53l4cd_t *tof, bool *ready)
{
    uint8_t regs[2]; /* GPIO__HV_MUX__CTRL, GPIO__TIO_HV_STATUS */
    const esp_err_t err = read_registers(tof, REG_GPIO_HV_MUX_CTRL, regs, sizeof(regs));
    if (err == ESP_OK) {
        const uint8_t active_level = (regs[0] & 0x10) ? 0 : 1;
        *ready = (regs[1] & 0x01) == active_level;
    }
    return err;
}

static esp_err_t wait_data_ready(vl53l4cd_t *tof, uint32_t timeout_ms)
{
    for (uint32_t waited = 0; waited <= timeout_ms; ++waited) {
        bool ready = false;
        const esp_err_t err = data_ready(tof, &ready);
        if (err != ESP_OK) {
            return err;
        }
        if (ready) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return ESP_ERR_TIMEOUT;
}

/* VL53L4CD_SetRangeTiming encoding of a macro-period count. */
static uint16_t encode_timeout(uint32_t budget_us, uint32_t period_scaled)
{
    const uint32_t shifted = budget_us << 12;
    const uint32_t divisor = period_scaled >> 6;
    uint32_t ls_byte = ((shifted + (divisor >> 1)) / divisor) - 1U;
    uint32_t ms_byte = 0;
    while ((ls_byte & 0xFFFFFF00U) > 0U) {
        ls_byte >>= 1;
        ++ms_byte;
    }
    return (uint16_t)((ms_byte << 8) + (ls_byte & 0xFFU));
}

/* VL53L4CD_SetRangeTiming(budget, 0): continuous ranging, one measurement per budget. */
static esp_err_t set_timing_budget(vl53l4cd_t *tof, uint32_t budget_ms)
{
    uint16_t osc_frequency = 0;
    esp_err_t err = read_u16(tof, REG_OSC_FREQUENCY, &osc_frequency);
    if (err != ESP_OK) {
        return err;
    }
    if (osc_frequency == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    const uint32_t macro_period_us = (2304U * (0x40000000U / osc_frequency)) >> 6;
    const uint32_t budget_us = budget_ms * 1000U - 2500U;
    err = write_u32(tof, REG_INTERMEASUREMENT_MS, 0);
    if (err == ESP_OK) {
        err = write_u16(tof, REG_RANGE_CONFIG_A, encode_timeout(budget_us, macro_period_us * 16U));
    }
    if (err == ESP_OK) {
        err = write_u16(tof, REG_RANGE_CONFIG_B, encode_timeout(budget_us, macro_period_us * 12U));
    }
    return err;
}

static esp_err_t init_device(vl53l4cd_t *tof)
{
    esp_err_t err = read_u16(tof, REG_IDENTIFICATION_MODEL_ID, &tof->model_id);
    if (err != ESP_OK) {
        return err;
    }
    if (tof->model_id != VL53L4CD_MODEL_ID) {
        ESP_LOGE(TAG, "the device at 0x%02X is not a VL53L4CD (model ID 0x%04X, expected 0x%04X)", tof->address,
                 tof->model_id, VL53L4CD_MODEL_ID);
        return ESP_ERR_NOT_SUPPORTED;
    }

    uint8_t status = 0;
    uint32_t waited = 0;
    for (;;) {
        err = read_registers(tof, REG_FIRMWARE_SYSTEM_STATUS, &status, 1);
        if (err == ESP_OK && status == FIRMWARE_BOOTED) {
            break;
        }
        if (++waited > BOOT_TIMEOUT_MS) {
            return err != ESP_OK ? err : ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    /* The sensor keeps ranging across an ESP32 restart without a power cycle: stop it first. */
    err = write_u8(tof, REG_SYSTEM_START, SYSTEM_START_STOP);
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    }
    if (err == ESP_OK) {
        err = write_registers(tof, REG_DEFAULT_CONFIG_FIRST, k_default_config, sizeof(k_default_config));
    }
    /* VHV (temperature) calibration: one measurement, then stop. */
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_START, SYSTEM_START_VHV);
    }
    if (err == ESP_OK) {
        err = wait_data_ready(tof, BOOT_TIMEOUT_MS);
    }
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    }
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_START, SYSTEM_START_STOP);
    }
    if (err == ESP_OK) {
        err = write_u8(tof, REG_VHV_CONFIG_LOOP_BOUND, 0x09);
    }
    if (err == ESP_OK) {
        err = write_u8(tof, REG_VHV_CONFIG_INIT, 0x00);
    }
    if (err == ESP_OK) {
        err = write_u16(tof, REG_0x0024, 0x0500);
    }
    if (err == ESP_OK) {
        err = set_timing_budget(tof, tof->timing_budget_ms);
    }
    /* VL53L4CD_StartRanging: continuous mode; the first measurement is discarded. */
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_START, SYSTEM_START_CONTINUOUS);
    }
    if (err == ESP_OK) {
        err = wait_data_ready(tof, BOOT_TIMEOUT_MS + tof->timing_budget_ms);
    }
    if (err == ESP_OK) {
        err = write_u8(tof, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    }
    return err;
}

esp_err_t vl53l4cd_init(vl53l4cd_t *tof, i2c_master_bus_handle_t bus, uint8_t address, uint32_t scl_hz,
                        uint32_t timing_budget_ms)
{
    if (tof == NULL || bus == NULL || scl_hz == 0 || timing_budget_ms < VL53L4CD_MIN_BUDGET_MS ||
        timing_budget_ms > VL53L4CD_MAX_BUDGET_MS) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(tof, 0, sizeof(*tof));
    tof->address = address;
    tof->timing_budget_ms = timing_budget_ms;

    esp_err_t err = i2c_master_probe(bus, address, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no device acknowledges address 0x%02X (%s)", address, esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = scl_hz,
    };
    err = i2c_master_bus_add_device(bus, &device_config, &tof->dev);
    if (err != ESP_OK) {
        return err;
    }
    err = init_device(tof);
    if (err != ESP_OK) {
        vl53l4cd_deinit(tof);
        return err;
    }
    ESP_LOGI(TAG, "VL53L4CD ready at 0x%02X: continuous ranging, timing budget %u ms", address,
             (unsigned int)timing_budget_ms);
    return ESP_OK;
}

esp_err_t vl53l4cd_poll(vl53l4cd_t *tof, bool *ready, vl53l4cd_result_t *result)
{
    *ready = false;
    bool is_ready = false;
    esp_err_t err = data_ready(tof, &is_ready);
    if (err != ESP_OK || !is_ready) {
        return err;
    }
    uint8_t raw[RESULT_BLOCK_SIZE];
    err = read_registers(tof, REG_RESULT_RANGE_STATUS, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }
    /* VL53L4CD_GetResult: offsets from 0x0089. */
    const uint8_t code = raw[0] & 0x1F;
    uint8_t status = code < sizeof(k_range_status) ? k_range_status[code] : VL53L4CD_STATUS_NONE;
    if (be16(&raw[3]) / 256U == 0) { /* RESULT__SPAD_NB: no SPADs, no target */
        status = VL53L4CD_STATUS_NONE;
    }
    const uint32_t signal_kcps = (uint32_t)be16(&raw[5]) * 8U;
    result->range_status = status;
    result->signal_kcps = signal_kcps > 0xFFFFU ? 0xFFFFU : (uint16_t)signal_kcps;
    result->sigma_q2 = be16(&raw[9]);
    result->distance_mm = be16(&raw[13]);
    *ready = true;
    /* Re-arm for the next measurement; the result above is complete either way. */
    return write_u8(tof, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

void vl53l4cd_deinit(vl53l4cd_t *tof)
{
    if (tof != NULL && tof->dev != NULL) {
        i2c_master_bus_rm_device(tof->dev);
        tof->dev = NULL;
    }
}
