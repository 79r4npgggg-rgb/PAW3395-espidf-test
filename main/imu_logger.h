#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "bmi270.h"

/* Per-frame flags (also sent unchanged in WebSocket protocol v2). */
#define IMU_FRAME_FLAG_TIME_ESTIMATED 0x01 /* read without a sensortime frame: time = previous frame + period */
#define IMU_FRAME_FLAG_GAP_BEFORE     0x02 /* frames were lost or the time base was resynchronised before this one */
#define IMU_FRAME_FLAG_SYNTHETIC      0x04 /* generated test data, not read from the BMI270 */
#define IMU_FRAME_FLAG_ACC_SATURATED  0x08 /* an accelerometer axis is at full scale */
#define IMU_FRAME_FLAG_GYR_SATURATED  0x10 /* a gyroscope axis is at full scale */
#define IMU_FRAME_FLAG_CONFIG_CHANGE  0x20 /* BMI270 filter/range configuration changed before this one */
#define IMU_FRAME_FLAG_NO_TIME_BASE   0x40 /* before the first sensortime frame: time from the ESP32 read time */

/**
 * One BMI270 sample.  acc/gyr are raw LSB in the BMI270 sensor frame, exactly
 * as read from the FIFO; imu_logger_to_body() converts them to the vehicle frame.
 */
typedef struct {
    uint32_t sequence;      /* +1 per stored frame since boot (contiguous; see lost_before) */
    uint32_t tick_sequence; /* motion_logger sample sequence of the 10 ms tick that read this frame */
    uint32_t timestamp_us;  /* low 32 bits of the ESP32 esp_timer time of the sample */
    uint32_t sensortime;    /* low 32 bits of the unwrapped BMI270 sensortime of the sample (39.0625 us/LSB) */
    int16_t acc[3];
    int16_t gyr[3];
    uint8_t flags;          /* IMU_FRAME_FLAG_* */
    uint16_t lost_before;   /* BMI270 samples lost (FIFO overflow, I2C error) just before this one */
} imu_frame_t;

typedef struct {
    bmi270_config_t bmi270;
    /* BMI270 axis seen as vehicle X (forward), Y (right), Z (down), e.g. "+X", "-Y", "-Z". */
    const char *body_axes[3];
    size_t ring_samples;
    bool synthetic;         /* generate test frames instead of using the BMI270 */
} imu_logger_config_t;

typedef struct {
    bool present;
    bool synthetic;
    uint8_t chip_id;
    uint8_t address;
    uint32_t odr_hz;
    uint32_t acc_range_g;
    uint32_t gyr_range_dps;
    float acc_lsb_per_g;
    float gyr_lsb_per_dps;
    char body_axes[3][3];   /* normalised, e.g. {"+X", "-Y", "-Z"} */
    bool axes_right_handed; /* false: the mapping is a mirror image, which no mounting can produce */
    uint32_t ring_samples;
} imu_logger_info_t;

typedef struct {
    uint32_t next_sequence;
    uint32_t read_errors;      /* since boot */
    uint32_t skipped_frames;   /* BMI270 samples lost (FIFO overflow or I2C errors), since boot */
    uint32_t estimated_frames; /* timestamped without a sensortime frame, since boot */
    uint32_t resyncs;          /* time base corrections larger than one period, since boot */
    uint32_t partial_frames;   /* accelerometer-only/gyroscope-only frames ignored, since boot */
    uint32_t parse_errors;     /* since boot */
    uint32_t saturated_frames; /* since boot */
    /* Last completed window of about one second (ESP32 clock). */
    uint32_t window_frames;
    uint32_t window_us;
    uint32_t window_polls;
    uint32_t window_max_frames_per_poll;
    uint32_t window_max_read_us;
    float tick_us;             /* measured ESP32 microseconds per sensortime LSB (nominal 39.0625) */
} imu_logger_stats_t;

/**
 * Initialise the BMI270 (or the synthetic source).  On failure the logger stays
 * absent and imu_logger_poll() does nothing, so the PAW3395 keeps running.
 */
esp_err_t imu_logger_init(const imu_logger_config_t *config);

bool imu_logger_present(void);

/**
 * Read the BMI270 FIFO.  Call from the sampling task once per tick.  Returns the
 * number of frames stored by this call; *frames (if not NULL) points to them
 * until the next call.
 */
size_t imu_logger_poll(uint32_t tick_sequence, const imu_frame_t **frames);

/** Same cursor semantics as motion_logger_read(). */
size_t imu_logger_read(uint32_t *cursor, imu_frame_t *frames, size_t max_frames, uint32_t *lost);

uint32_t imu_logger_next_sequence(void);
void imu_logger_get_stats(imu_logger_stats_t *stats);
void imu_logger_get_info(imu_logger_info_t *info);

/** Vehicle-frame acceleration in g and angular rate in deg/s. */
void imu_logger_to_body(const imu_frame_t *frame, float acc_g[3], float gyr_dps[3]);

/** Print one summary line of the latest frame and the rate (call about once per second). */
void imu_logger_log_summary(void);
