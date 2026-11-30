#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

/*
 * Ride height from a VL53L4CD time-of-flight sensor looking at the road,
 * read once per sampling tick in the PAW3395 sampling task (on the I2C bus
 * shared with the BMI270).  The sensor ranges continuously, one measurement
 * per timing budget; each measurement is reported in exactly one tick.
 *
 *   ride height = moving average of the valid distances + offset
 *
 * The offset (sensor face to the reference plane, e.g. the chassis bottom)
 * and the averaging window are set from the monitor page and kept in NVS.
 * The raw distance and range status of every measurement are reported too.
 */

/* Flags (low nibble of the navigation record's aux flags). */
#define RIDE_FLAG_NEW    0x01 /* a new measurement was read in this tick */
#define RIDE_FLAG_VALID  0x02 /* the newest measurement has range status 0 */
#define RIDE_FLAG_ERROR  0x04 /* I2C error in this tick */
#define RIDE_FLAG_ABSENT 0x08 /* no VL53L4CD (disabled, not found or failed at start-up) */

#define RIDE_MIN_OFFSET_MM (-1000.0f)
#define RIDE_MAX_OFFSET_MM 1000.0f

typedef struct {
    bool enabled;
    uint8_t address;
    uint32_t scl_hz;
    uint32_t timing_budget_ms; /* 10..200: one measurement per budget */
    uint32_t avg_window;       /* default until a saved one is loaded */
    float offset_mm;           /* default until a saved one is loaded */
    bool synthetic;            /* generate test measurements instead of using the sensor */
} ride_height_config_t;

typedef struct {
    uint16_t distance_mm;  /* newest measurement: raw VL53L4CD distance */
    uint8_t range_status;  /* its range status (ULD code; 255 = none yet) */
    uint8_t flags;         /* RIDE_FLAG_* */
    uint16_t signal_kcps;
    uint16_t sigma_q2;     /* noise estimate, 1/4 mm */
    float height_mm;       /* moving average + offset; NaN without a recent valid measurement */
} ride_height_output_t;

typedef struct {
    bool enabled;
    bool present;
    bool synthetic;
    uint8_t address;
    uint16_t model_id;
    uint32_t timing_budget_ms;
    uint32_t avg_window;
    float offset_mm;
    bool offset_saved;      /* the offset comes from NVS (zero adjusted on the page) */
    uint32_t default_avg_window;
    float default_offset_mm;
} ride_height_info_t;

typedef struct {
    uint32_t measurements;        /* since boot */
    uint32_t invalid;             /* measurements with a range status other than 0, since boot */
    uint32_t read_errors;         /* since boot */
    uint32_t window_measurements; /* in the last completed window of about 1 s */
    uint32_t window_us;
    uint32_t window_max_read_us;
    bool have_latest;
    ride_height_output_t latest;
} ride_height_stats_t;

/** Start the sensor on an existing I2C bus (bus may be NULL in synthetic mode). Non-fatal. */
esp_err_t ride_height_init(const ride_height_config_t *config, i2c_master_bus_handle_t bus);

/** Load the saved offset and window from NVS (call after nvs_flash_init). */
void ride_height_load_settings(void);

/** Use and save a new offset and/or window (any task; writes flash).  Applied from the next tick. */
esp_err_t ride_height_set(bool set_offset, float offset_mm, bool set_window, uint32_t window);

/** Call from the sampling task once per tick; now_us = that tick's sample time. */
void ride_height_poll(uint32_t now_us, ride_height_output_t *out);

void ride_height_get_info(ride_height_info_t *info);
void ride_height_get_stats(ride_height_stats_t *stats);

/** Summary line (call about once per second). */
void ride_height_log_summary(void);
