#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

/* ST VL53L4CD time-of-flight distance sensor on I2C.  Register addresses and
 * procedures follow ST's VL53L4CD ultra-lite driver (ULD) v1.0.0, see vl53l4cd.c. */

#define VL53L4CD_DEFAULT_ADDRESS 0x29
#define VL53L4CD_MODEL_ID        0xEBAA
#define VL53L4CD_MIN_BUDGET_MS   10U
#define VL53L4CD_MAX_BUDGET_MS   200U

/* Range status codes of the ULD (VL53L4CD_GetResult). */
#define VL53L4CD_STATUS_VALID 0
#define VL53L4CD_STATUS_NONE  255 /* no target / no measurement */

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t address;
    uint16_t model_id;
    uint32_t timing_budget_ms;
} vl53l4cd_t;

typedef struct {
    uint8_t range_status;   /* 0 = valid; 1/2/6 = warnings; others = errors; 255 = none (ULD codes) */
    uint16_t distance_mm;
    uint16_t signal_kcps;   /* return signal rate, kcps (saturates at 65535) */
    uint16_t sigma_q2;      /* distance noise estimate, 1/4 mm */
} vl53l4cd_result_t;

/**
 * Probe the sensor on an existing bus, load the ULD default configuration,
 * run the VHV calibration and start continuous ranging with one measurement
 * per timing budget (10..200 ms).  Takes up to about 2 s if the sensor is slow to boot.
 */
esp_err_t vl53l4cd_init(vl53l4cd_t *tof, i2c_master_bus_handle_t bus, uint8_t address, uint32_t scl_hz,
                        uint32_t timing_budget_ms);

/**
 * Check for a new measurement; if there is one, read it and re-arm the sensor
 * (clear its interrupt).  *ready is false when no new measurement is waiting.
 */
esp_err_t vl53l4cd_poll(vl53l4cd_t *tof, bool *ready, vl53l4cd_result_t *result);

/** Remove the device from the bus (the bus itself is left alone). */
void vl53l4cd_deinit(vl53l4cd_t *tof);
