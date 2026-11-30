#pragma once

#include <stddef.h>
#include <stdint.h>

#include "imu_logger.h"
#include "motion_logger.h"
#include "nav_logger.h"

/*
 * Binary WebSocket packet, protocol version 1.  All multi-byte fields are
 * little-endian.  Every packet is one binary WebSocket message:
 *
 * Header (16 bytes)
 *   0  uint8[2]  magic "PW" (0x50 0x57)
 *   2  uint8     protocol version (1)
 *   3  uint8     header size in bytes (16)
 *   4  uint8     sample size in bytes (16)
 *   5  uint8     sample count in this packet (1..64)
 *   6  uint16    reserved (0)
 *   8  uint32    packet sequence (0 for the first packet on each WebSocket connection)
 *  12  uint32    scheduled sample period in microseconds
 *
 * Sample (16 bytes, repeated sample-count times)
 *   0  uint32    sample sequence (since ESP32 boot, +1 per scheduled read)
 *   4  uint32    timestamp in microseconds (low 32 bits of esp_timer; wraps after ~71.6 min)
 *   8  int16     Delta_X counts (PAW3395 register value; same value as BLE 0003)
 *  10  int16     Delta_Y counts (PAW3395 register value; same value as BLE 0004)
 *  12  uint8     SQUAL
 *  13  uint8     Motion register
 *  14  uint8     flags (MOTION_SAMPLE_FLAG_*)
 *  15  uint8     reserved (0)
 *
 * The BLE "graph" characteristics 0006/0007 carry delta + 32768 as uint16;
 * this protocol carries the signed delta itself, with no offset.
 *
 * Protocol version 3 (phase 6) adds BMI270 frames and navigation results.
 * The header is 20 bytes; the first 16 are as above except:
 *   2  uint8     protocol version (3)
 *   3  uint8     header size in bytes (20)
 *   5  uint8     PAW3395 sample count (0..64)
 *   6  uint8     IMU frame size in bytes (32)
 *   7  uint8     IMU frame count (0..64)
 *  16  uint8     navigation record size in bytes (92)
 *  17  uint8     navigation record count (0..64)
 *  18  uint16    reserved (0)
 * The PAW3395 samples (same 16-byte layout as above) are followed by the IMU
 * frames and then by the navigation records.  Readers must step by the sizes
 * in the header: later stages may append fields to a frame or record.
 *
 * IMU frame (32 bytes):
 *   0  uint32    IMU frame sequence (+1 per frame stored; contiguous)
 *   4  uint32    timestamp in microseconds of the sample (same clock as above)
 *   8  uint32    PAW3395 sample sequence of the 10 ms tick that read this frame
 *  12  uint32    BMI270 sensortime of the sample, low 32 bits (39.0625 us/LSB; 0 if unknown)
 *  16  int16[3]  accelerometer X, Y, Z, BMI270 sensor frame, raw LSB
 *  22  int16[3]  gyroscope X, Y, Z, BMI270 sensor frame, raw LSB
 *  28  uint8     flags (IMU_FRAME_FLAG_*)
 *  29  uint8     reserved (0)
 *  30  uint16    BMI270 samples lost just before this frame (FIFO overflow, I2C error)
 *
 * Navigation record (92 bytes, one per PAW3395 sample, computed or read on the ESP32 in that tick):
 *   0  uint32    PAW3395 sample sequence of the tick
 *   4  uint32    timestamp in microseconds (that sample's)
 *   8  uint32    sequence of the newest IMU frame used
 *  12  float32   yaw [deg], unwrapped since the last reset, positive clockwise seen from above
 *  16  float32   yaw rate [deg/s], gyro bias removed
 *  20  float32   roll [deg] (reference only)
 *  24  float32   pitch [deg] (reference only)
 *  28  float32   gyro bias Z [deg/s]
 *  32  uint16    flags (YAW_FLAG_*, NAV_FLAG_*)
 *  34  uint16    IMU gaps since the last reset
 *  36  uint8     reset count (+1 per yaw/trajectory reset)
 *  37  uint8[3]  reserved (0)
 *  40  float32   PAW3395 displacement in this read, road X [mm]
 *  44  float32   PAW3395 displacement in this read, road Y [mm]
 *  48  float32   PAW3395 position, road X [mm]
 *  52  float32   PAW3395 position, road Y [mm]
 *  56  float32   body centre position, road X [mm]
 *  60  float32   body centre position, road Y [mm]
 *  64  float32   PAW3395 path length since the last reset [mm]
 *  68  uint16    VL53L4CD distance of the newest measurement [mm] (raw)
 *  70  uint8     its range status (0 = valid; 1, 2, 6 = warnings; 255 = none; ST ULD codes)
 *  71  uint8     aux flags (RIDE_FLAG_* bits 0-3, SPUR_FLAG_* bits 4-6)
 *  72  uint16    VL53L4CD signal rate [kcps]
 *  74  uint16    VL53L4CD sigma [1/4 mm]
 *  76  float32   ride height [mm] = moving average of the valid distances + offset (NaN = none recent)
 *  80  uint32    DRV5033 pulses since boot
 *  84  float32   spur gear speed [rpm]
 *  88  float32   motor speed [rpm] = spur gear speed * primary reduction ratio
 * Road frame: X/Y = vehicle forward/right at the last reset, origin = body
 * centre at the last reset (see trajectory.h).  Early phase 6 builds sent
 * 40-byte records (up to offset 39) and then 68-byte records (up to offset 67).
 *
 * Protocol version 2 (early phase 6 builds) is version 3 without the
 * navigation block, with a 16-byte header.
 */
#define MOTION_PROTOCOL_VERSION 1
#define MOTION_PROTOCOL_VERSION_IMU 3
#define MOTION_PROTOCOL_HEADER_SIZE 16
#define MOTION_PROTOCOL_HEADER_SIZE_IMU 20
#define MOTION_PROTOCOL_SAMPLE_SIZE 16
#define MOTION_PROTOCOL_IMU_FRAME_SIZE 32
#define MOTION_PROTOCOL_NAV_RECORD_SIZE 92
#define MOTION_PROTOCOL_MAX_SAMPLES 64
#define MOTION_PROTOCOL_MAX_IMU_FRAMES 64
#define MOTION_PROTOCOL_MAX_NAV_RECORDS 64
#define MOTION_PROTOCOL_MAX_PACKET_SIZE \
    (MOTION_PROTOCOL_HEADER_SIZE + MOTION_PROTOCOL_MAX_SAMPLES * MOTION_PROTOCOL_SAMPLE_SIZE)
#define MOTION_PROTOCOL_MAX_IMU_PACKET_SIZE                                                       \
    (MOTION_PROTOCOL_HEADER_SIZE_IMU + MOTION_PROTOCOL_MAX_SAMPLES * MOTION_PROTOCOL_SAMPLE_SIZE + \
     MOTION_PROTOCOL_MAX_IMU_FRAMES * MOTION_PROTOCOL_IMU_FRAME_SIZE +                             \
     MOTION_PROTOCOL_MAX_NAV_RECORDS * MOTION_PROTOCOL_NAV_RECORD_SIZE)

/**
 * Encode one packet.  Returns the number of bytes written, or 0 if the
 * arguments are invalid or the buffer is too small.
 */
size_t motion_protocol_encode(uint8_t *buffer, size_t capacity, uint32_t packet_sequence,
                              uint32_t period_us, const motion_sample_t *samples,
                              size_t sample_count);

/** Encode one protocol v3 packet (at least one sample, frame or record). */
size_t motion_protocol_encode_imu(uint8_t *buffer, size_t capacity, uint32_t packet_sequence,
                                  uint32_t period_us, const motion_sample_t *samples,
                                  size_t sample_count, const imu_frame_t *frames,
                                  size_t frame_count, const nav_sample_t *records,
                                  size_t record_count);
