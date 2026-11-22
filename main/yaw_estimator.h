#pragma once

/*
 * Relative yaw angle from the BMI270 gyroscope, with gyro-bias calibration while
 * the car stands still.  Plain C without ESP-IDF dependencies so that it can be
 * tested on a PC (test/host/test_yaw_estimator.c).
 *
 * Vehicle frame (SAE): X forward, Y right, Z down.  Yaw is the time integral of
 * the bias-corrected vehicle-Z rate, positive clockwise seen from above (right
 * turn), 0 at start-up and after each reset.  It is relative: the BMI270 has no
 * magnetometer.  The yaw is deliberately not tilt-compensated: roll/pitch from
 * the accelerometer are disturbed by cornering and braking accelerations.
 *
 * Use per 10 ms tick: yaw_estimator_add_imu() for each IMU frame read in the
 * tick (oldest first), then yaw_estimator_end_tick() with the PAW3395 sample.
 *
 * Stationary detection (all must hold for every tick of still_hold_us):
 *   - PAW3395: read OK, SQUAL >= still_min_squal, |Delta_X| and |Delta_Y| <= still_paw_counts
 *   - IMU, every frame: | |a| - 1 g | < still_acc_g, |gyro - bias| < still_gyro_dps, no saturation
 *   - no IMU gap
 * While stationary the yaw is held (the whole qualifying window is rolled back
 * to its start) and the gyro bias is re-estimated from the window mean.
 */

#include <stdbool.h>
#include <stdint.h>

#define YAW_FLAG_UNCALIBRATED   0x0001 /* no stationary period yet: gyro bias not measured */
#define YAW_FLAG_STATIONARY     0x0002 /* confirmed stationary: yaw held, bias being updated */
#define YAW_FLAG_STILL          0x0004 /* this tick met all stationary conditions */
#define YAW_FLAG_IMU_GAP        0x0008 /* IMU samples were lost in this tick: that interval is not integrated */
#define YAW_FLAG_IMU_STALE      0x0010 /* no IMU frame near the PAW3395 time: yaw not extrapolated */
#define YAW_FLAG_NO_IMU         0x0020 /* no IMU frame received yet (or no IMU) */
#define YAW_FLAG_RESET          0x0040 /* first record after a yaw reset */
#define YAW_FLAG_GYRO_SATURATED 0x0080 /* a frame in this tick was at full scale */
#define YAW_FLAG_TILT_GYRO_ONLY 0x0100 /* acceleration too far from 1 g: roll/pitch from the gyro only */
#define YAW_FLAG_PAW_INVALID    0x0200 /* PAW3395 read error or SQUAL below still_min_squal */

typedef struct {
    float still_gyro_dps;     /* stationary: |gyro - bias| (vector norm) below this */
    float still_acc_g;        /* stationary: | |a| - 1 g | below this */
    int still_paw_counts;     /* stationary: |Delta_X|, |Delta_Y| at most this */
    int still_min_squal;      /* stationary: SQUAL at least this */
    uint32_t still_hold_us;   /* conditions must hold this long */
    bool still_correction;    /* true: correct at every stop; false: only at the first one */
    float bias_tau_s;         /* weight of a later stop of length T: T / (T + tau); 0 = replace */
    float tilt_tau_s;         /* complementary-filter time constant of roll/pitch */
    float tilt_acc_gate_g;    /* accelerometer used for roll/pitch only if | |a| - 1 g | < this */
    uint32_t imu_period_us;   /* nominal IMU sample period */
} yaw_config_t;

typedef struct {
    uint32_t timestamp_us;    /* sample time (ESP32 clock, wraps) */
    float acc_g[3];           /* vehicle frame */
    float gyr_dps[3];         /* vehicle frame, bias not removed */
    uint16_t lost_before;     /* IMU samples lost just before this one */
    bool saturated;
} yaw_imu_sample_t;

typedef struct {
    uint32_t timestamp_us;
    int16_t delta_x;
    int16_t delta_y;
    uint8_t squal;
    bool valid;               /* false after a read error */
} yaw_paw_sample_t;

typedef struct {
    double yaw_deg;           /* unwrapped since reset, at the PAW3395 sample time */
    float yaw_rate_dps;       /* bias-corrected vehicle-Z rate of the newest frame */
    float roll_deg;           /* reference only (see above) */
    float pitch_deg;
    float bias_dps[3];
    uint16_t flags;           /* YAW_FLAG_* */
    uint16_t gaps;            /* IMU gaps since reset (saturating) */
} yaw_output_t;

typedef struct {
    yaw_config_t config;

    /* Integration state. */
    bool have_frame;
    uint32_t last_us;
    float last_gyr[3];        /* raw vehicle-frame rate of the newest frame */
    double yaw_deg;           /* unwrapped, at last_us */
    double tick_start_yaw_deg;
    bool tilt_valid;
    float roll_deg;
    float pitch_deg;
    float bias[3];
    bool calibrated;
    uint16_t gaps;
    bool reset_flag;
    bool reset_pending;       /* yaw_estimator_reset() called; applied in the next end_tick() */

    /* Current tick. */
    uint32_t tick_frames;
    bool tick_still;
    bool tick_gap;
    bool tick_saturated;
    bool tick_tilt_gyro_only;
    double tick_sum[3];
    double tick_anchor_yaw_deg; /* yaw after the first interval of the tick (rollback anchor) */
    double tick_held_deg;       /* rotation not applied because the car was stationary */
    bool last_frame_still;

    /* Stationary detection. */
    bool have_paw;
    uint32_t last_paw_us;
    bool candidate;
    bool candidate_first;     /* started before the first calibration */
    uint64_t candidate_us;    /* length of the candidate window */
    double candidate_yaw_deg;
    double candidate_sum[3];
    uint32_t candidate_frames;
    float candidate_bias_ref[3];
    bool stationary;
    uint32_t still_periods;   /* confirmed stationary periods since init */
} yaw_estimator_t;

void yaw_estimator_init(yaw_estimator_t *est, const yaw_config_t *config);

/** Yaw to 0 at the PAW3395 time of the next end_tick() (the bias and its calibration are kept). */
void yaw_estimator_reset(yaw_estimator_t *est);

void yaw_estimator_add_imu(yaw_estimator_t *est, const yaw_imu_sample_t *sample);

void yaw_estimator_end_tick(yaw_estimator_t *est, const yaw_paw_sample_t *paw, yaw_output_t *out);

/** Angle in (-180, 180]. */
double yaw_wrap_deg(double deg);
