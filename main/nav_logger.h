#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "imu_logger.h"
#include "motion_logger.h"
#include "trajectory.h"
#include "yaw_estimator.h"

/* Record flags: YAW_FLAG_* (bits 0-9) plus: */
#define NAV_FLAG_TRAJ_SKIPPED 0x0400 /* this read's PAW3395 motion was not added (read error or no yaw) */

/* Accepted PAW3395 scale range (counts per metre). */
#define NAV_MIN_COUNTS_PER_M 100.0f
#define NAV_MAX_COUNTS_PER_M 10000000.0f

/*
 * Chassis sensors read in the same tick, stored with the record unchanged:
 * ride height (VL53L4CD, ride_height.h) and spur gear speed (DRV5033, spur_speed.h).
 */
typedef struct {
    uint16_t tof_distance_mm; /* newest VL53L4CD measurement, raw */
    uint8_t tof_status;       /* its range status (0 = valid, 255 = none) */
    uint8_t flags;            /* RIDE_FLAG_* (bits 0-3) | SPUR_FLAG_* (bits 4-6) */
    uint16_t tof_signal_kcps;
    uint16_t tof_sigma_q2;    /* 1/4 mm */
    float ride_height_mm;     /* moving average + offset; NaN without a recent valid measurement */
    uint32_t hall_pulses;     /* since boot */
    float spur_rpm;
    float motor_rpm;          /* spur rpm * primary reduction ratio */
} nav_aux_t;

/*
 * Navigation results computed on the ESP32, one record per PAW3395 sample
 * (same sequence number), so that transport losses never corrupt them.  The
 * raw PAW3395 samples and IMU frames are kept unchanged in their own rings.
 * Yaw, rate, roll/pitch (reference), gyro bias, and the road-frame trajectory
 * of the PAW3395 and of the body centre (see trajectory.h).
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
    uint16_t flags;           /* YAW_FLAG_* | NAV_FLAG_* */
    uint16_t imu_gaps;        /* IMU gaps since the last reset (saturating) */
    uint8_t reset_count;      /* +1 per reset (wraps) */
    float world_dx_mm;        /* PAW3395 displacement in this read, road frame */
    float world_dy_mm;
    float sensor_x_mm;        /* PAW3395 position, road frame */
    float sensor_y_mm;
    float center_x_mm;        /* body centre position, road frame */
    float center_y_mm;
    float distance_mm;        /* PAW3395 path length since the last reset */
    nav_aux_t aux;            /* ride height and spur gear speed of this tick */
} nav_sample_t;

typedef struct {
    yaw_config_t yaw;
    traj_config_t traj;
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
    uint32_t resets;          /* resets applied, since boot */
    uint32_t traj_skipped;    /* reads whose motion was not added, since boot */
    float counts_per_m;       /* PAW3395 scale in use */
    bool scale_saved;         /* the scale comes from NVS (calibrated), not the menuconfig default */
    bool have_latest;
    nav_sample_t latest;
} nav_logger_stats_t;

esp_err_t nav_logger_init(const nav_logger_config_t *config);

/** Load the saved PAW3395 scale from NVS (call after nvs_flash_init). */
void nav_logger_load_settings(void);

/** Use and save a new PAW3395 scale (any task; writes flash).  Applied from the next read. */
esp_err_t nav_logger_set_counts_per_m(float counts_per_m);

/** Call from the sampling task once per tick, after the IMU poll of that tick (aux may be NULL). */
void nav_logger_update(const motion_sample_t *sample, const imu_frame_t *frames, size_t count,
                       const nav_aux_t *aux);

/** Yaw to 0 and the trajectory to the origin at the next tick (any task). */
void nav_logger_request_reset(void);

/** Same cursor semantics as motion_logger_read(). */
size_t nav_logger_read(uint32_t *cursor, nav_sample_t *records, size_t max_records, uint32_t *lost);

uint32_t nav_logger_next_sequence(void);
void nav_logger_get_stats(nav_logger_stats_t *stats);
void nav_logger_get_config(yaw_config_t *yaw, traj_config_t *traj);

/** Summary lines (call about once per second). */
void nav_logger_log_summary(void);
