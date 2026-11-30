#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Spur gear speed from a DRV5033 hall switch (open-drain, low while a magnet
 * is near).  Each falling edge is timestamped in a GPIO interrupt; once per
 * sampling tick the edges of that tick give the spur gear speed (rpm_meter.h):
 *
 *   spur rpm  = 60e6 / (mean pulse interval [us] * pulses per revolution)
 *   motor rpm = spur rpm * primary reduction ratio (spur teeth / pinion teeth)
 *
 * The pulses per revolution (magnets on the spur gear) and the ratio are set
 * from the monitor page and kept in NVS.
 */

/* Flags (high nibble of the navigation record's aux flags). */
#define SPUR_FLAG_PULSE   0x10 /* at least one pulse in this tick */
#define SPUR_FLAG_STOPPED 0x20 /* no pulse within the timeout: rpm is 0 */
#define SPUR_FLAG_ABSENT  0x40 /* hall input disabled or not configured */

#define SPUR_MAX_PULSES_PER_REV 64U
#define SPUR_MIN_RATIO 0.1f
#define SPUR_MAX_RATIO 100.0f

typedef struct {
    bool enabled;
    int gpio;
    bool pullup;               /* internal pull-up (an external 10 kOhm to 3.3 V is still recommended) */
    uint32_t pulses_per_rev;   /* default until a saved one is loaded */
    float gear_ratio;          /* default until a saved one is loaded */
    uint32_t timeout_ms;       /* no pulse for this long: stopped */
    uint32_t min_interval_us;  /* edges closer than this to the previous one are ignored (noise) */
    bool synthetic;            /* generate test pulses instead of reading the GPIO */
} spur_speed_config_t;

typedef struct {
    uint32_t pulses;   /* accepted pulses since boot */
    float spur_rpm;
    float motor_rpm;   /* spur_rpm * gear ratio */
    uint8_t flags;     /* SPUR_FLAG_* */
} spur_speed_output_t;

typedef struct {
    bool enabled;
    bool present;
    bool synthetic;
    int gpio;
    uint32_t pulses_per_rev;
    float gear_ratio;
    bool settings_saved;   /* pulses per revolution and ratio come from NVS (set on the page) */
    uint32_t default_pulses_per_rev;
    float default_gear_ratio;
    uint32_t timeout_ms;
    uint32_t min_interval_us;
} spur_speed_info_t;

typedef struct {
    uint32_t pulses;           /* accepted, since boot */
    uint32_t glitches;         /* edges ignored by the minimum interval, since boot */
    uint32_t overflows;        /* ticks with more pulses than the edge buffer holds, since boot */
    bool have_latest;
    spur_speed_output_t latest;
} spur_speed_stats_t;

/** Configure the GPIO and its interrupt.  Non-fatal: without it the outputs are flagged absent. */
esp_err_t spur_speed_init(const spur_speed_config_t *config);

/** Load the saved pulses per revolution and ratio from NVS (call after nvs_flash_init). */
void spur_speed_load_settings(void);

/** Use and save new settings (any task; writes flash).  Applied from the next tick. */
esp_err_t spur_speed_set(bool set_pulses_per_rev, uint32_t pulses_per_rev, bool set_ratio, float gear_ratio);

/** Call from the sampling task once per tick. */
void spur_speed_update(spur_speed_output_t *out);

void spur_speed_get_info(spur_speed_info_t *info);
void spur_speed_get_stats(spur_speed_stats_t *stats);

/** Summary line (call about once per second). */
void spur_speed_log_summary(void);
