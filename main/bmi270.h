#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

/* Bosch BMI270 6-axis IMU on I2C.  Register map and procedures follow the
 * BMI270 datasheet BST-BMI270-DS000-08 (sections 4.4, 4.6.15, 4.7, 5.2). */

#define BMI270_CHIP_ID            0x24
#define BMI270_CONFIG_FILE_SIZE   8192
#define BMI270_FIFO_SIZE          2048
/* One accelerometer + gyroscope FIFO frame in header mode: header + 12 bytes. */
#define BMI270_FIFO_FRAME_SIZE    13
/* Sensortime counter: 24 bits, 39.0625 us per LSB. */
#define BMI270_SENSORTIME_US      39.0625f
#define BMI270_SENSORTIME_MASK    0xFFFFFFu

extern const uint8_t bmi270_config_file[BMI270_CONFIG_FILE_SIZE];

typedef enum {
    BMI270_ODR_100HZ = 0x08,
    BMI270_ODR_200HZ = 0x09,
} bmi270_odr_t;

typedef enum {
    BMI270_ACC_RANGE_2G = 0x00,
    BMI270_ACC_RANGE_4G = 0x01,
    BMI270_ACC_RANGE_8G = 0x02,
    BMI270_ACC_RANGE_16G = 0x03,
} bmi270_acc_range_t;

typedef enum {
    BMI270_GYR_RANGE_2000 = 0x00,
    BMI270_GYR_RANGE_1000 = 0x01,
    BMI270_GYR_RANGE_500 = 0x02,
    BMI270_GYR_RANGE_250 = 0x03,
    BMI270_GYR_RANGE_125 = 0x04,
} bmi270_gyr_range_t;

typedef struct {
    int sda_gpio;
    int scl_gpio;
    uint8_t address;    /* 0x68 (SDO low, SparkFun default) or 0x69 */
    uint32_t scl_hz;
    bmi270_odr_t odr;   /* same ODR for accelerometer and gyroscope */
    bmi270_acc_range_t acc_range;
    bmi270_gyr_range_t gyr_range;
    /* Existing bus to use (shared with other devices); NULL: create one on sda_gpio/scl_gpio. */
    i2c_master_bus_handle_t bus;
} bmi270_config_t;

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    bmi270_config_t config;
    uint8_t chip_id;
    bool owns_bus;      /* the bus was created by bmi270_init */
} bmi270_t;

/* One FIFO frame in the BMI270 sensor frame, raw LSB. */
typedef struct {
    int16_t acc[3];
    int16_t gyr[3];
    uint8_t flags; /* BMI270_FRAME_FLAG_* */
} bmi270_frame_t;

#define BMI270_FRAME_FLAG_AFTER_SKIP    0x01 /* a FIFO overflow dropped frames before this one */
#define BMI270_FRAME_FLAG_CONFIG_CHANGE 0x02 /* filter/range configuration changed before this one */

typedef struct {
    size_t frames;          /* complete accelerometer + gyroscope frames returned */
    uint32_t skipped;       /* frames lost to a FIFO overflow (255 means 255 or more) */
    bool has_sensortime;    /* the burst emptied the FIFO and ended with a sensortime frame */
    uint32_t sensortime;    /* 24-bit SENSORTIME when the last byte of the last frame was read */
    uint32_t partial;       /* accelerometer-only or gyroscope-only frames ignored (sensor start-up) */
    bool parse_error;       /* unexpected header; the rest of the burst was discarded */
} bmi270_fifo_info_t;

/** Reset the BMI270 (creating the I2C bus unless config->bus is given), upload its config file and start the FIFO. */
esp_err_t bmi270_init(bmi270_t *imu, const bmi270_config_t *config);

/** FIFO fill level in bytes (FIFO_LENGTH_0/1). */
esp_err_t bmi270_fifo_length(bmi270_t *imu, uint16_t *length);

/** Burst read of FIFO_DATA.  A partly read frame is repeated by the device next time. */
esp_err_t bmi270_fifo_read(bmi270_t *imu, uint8_t *buffer, size_t length);

/** Split a FIFO burst (header mode) into frames.  Returns the number of frames stored. */
size_t bmi270_fifo_parse(const uint8_t *buffer, size_t length, bmi270_frame_t *frames,
                         size_t max_frames, bmi270_fifo_info_t *info);

float bmi270_acc_lsb_per_g(bmi270_acc_range_t range);
float bmi270_gyr_lsb_per_dps(bmi270_gyr_range_t range);
uint32_t bmi270_odr_hz(bmi270_odr_t odr);
/** Sensortime LSBs between two samples (data updates when this bit position toggles). */
uint32_t bmi270_odr_period_ticks(bmi270_odr_t odr);
