#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "imu_logger.h"
#include "motion_logger.h"
#include "yaw_estimator.h"

/*
 * Navigation results computed on the ESP32, one record per PAW3395 sample
 * (same sequence number), so that transport losses never corrupt them.  The
 * raw PAW3395 samples and IMU frames are kept unchanged in their own rings.
 * Phase 6 dev stage 3: yaw, rate, roll/pitch (reference) and gyro bias.
 */
typedef struct {
    uint32_t sequence;        /* PAW3395 sample sequence of this tick */
    uint32_t timestamp_us;    /* PAW3395 sample time (low 32 bits of esp_timer) */
    uint32_t imu_sequence;    /* newest IMU frame used (meaningless with YAW_FLAG_NO_IMU) */
    float yaw_deg;            /* unwrapped since the last reset, positive clockwise from above */
    float yaw_rate_dps;       /* bias-corrected vehicle-Z rate */
    float roll_deg;           /* reference only: disturbed by cornering/braking accelerations */
    float pitch_deg;
    float gyro_bias_z_dps;
    uint16_t flags;           /* YAW_FLAG_* */
    uint16_t imu_gaps;        /* IMU gaps since the last reset (saturating) */
    uint8_t reset_count;      /* +1 per yaw reset (wraps) */
} nav_sample_t;

typedef struct {
    yaw_config_t yaw;
    size_t ring_samples;
} nav_logger_config_t;

typedef struct {
    uint32_t next_sequence;
    uint32_t ring_samples;
    bool calibrated;
    bool stationary;
    float bias_dps[3];
    uint32_t still_periods;   /* confirmed stops since boot */
    bool have_still;
    uint32_t last_still_us;   /* time of the latest tick inside a confirmed stop */
    uint32_t imu_gap_ticks;   /* ticks with an IMU gap, since boot */
    uint32_t resets;          /* yaw resets applied, since boot */
    bool have_latest;
    nav_sample_t latest;
} nav_logger_stats_t;

esp_err_t nav_logger_init(const nav_logger_config_t *config);

/** Call from the sampling task once per tick, after the IMU poll of that tick. */
void nav_logger_update(const motion_sample_t *sample, const imu_frame_t *frames, size_t count);

/** Yaw back to 0 at the next tick (any task). */
void nav_logger_request_reset(void);

/** Same cursor semantics as motion_logger_read(). */
size_t nav_logger_read(uint32_t *cursor, nav_sample_t *records, size_t max_records, uint32_t *lost);

uint32_t nav_logger_next_sequence(void);
void nav_logger_get_stats(nav_logger_stats_t *stats);
void nav_logger_get_config(yaw_config_t *config);

/** One summary line (call about once per second). */
void nav_logger_log_summary(void);
