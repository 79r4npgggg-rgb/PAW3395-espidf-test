#pragma once

#include <stddef.h>
#include <stdint.h>

#include "imu_logger.h"
#include "motion_logger.h"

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
 * Protocol version 2 (phase 6) adds BMI270 frames.  The header is the same
 * except:
 *   2  uint8     protocol version (2)
 *   5  uint8     PAW3395 sample count (0..64)
 *   6  uint8     IMU frame size in bytes (32)
 *   7  uint8     IMU frame count (0..64)
 * The PAW3395 samples (same 16-byte layout as above) are followed by the IMU
 * frames (32 bytes each):
 *   0  uint32    IMU frame sequence (+1 per frame stored; contiguous)
 *   4  uint32    timestamp in microseconds of the sample (same clock as above)
 *   8  uint32    PAW3395 sample sequence of the 10 ms tick that read this frame
 *  12  uint32    BMI270 sensortime of the sample, low 32 bits (39.0625 us/LSB; 0 if unknown)
 *  16  int16[3]  accelerometer X, Y, Z, BMI270 sensor frame, raw LSB
 *  22  int16[3]  gyroscope X, Y, Z, BMI270 sensor frame, raw LSB
 *  28  uint8     flags (IMU_FRAME_FLAG_*)
 *  29  uint8     reserved (0)
 *  30  uint16    BMI270 samples lost just before this frame (FIFO overflow, I2C error)
 */
#define MOTION_PROTOCOL_VERSION 1
#define MOTION_PROTOCOL_VERSION_IMU 2
#define MOTION_PROTOCOL_HEADER_SIZE 16
#define MOTION_PROTOCOL_SAMPLE_SIZE 16
#define MOTION_PROTOCOL_IMU_FRAME_SIZE 32
#define MOTION_PROTOCOL_MAX_SAMPLES 64
#define MOTION_PROTOCOL_MAX_IMU_FRAMES 64
#define MOTION_PROTOCOL_MAX_PACKET_SIZE \
    (MOTION_PROTOCOL_HEADER_SIZE + MOTION_PROTOCOL_MAX_SAMPLES * MOTION_PROTOCOL_SAMPLE_SIZE)
#define MOTION_PROTOCOL_MAX_IMU_PACKET_SIZE                                                   \
    (MOTION_PROTOCOL_HEADER_SIZE + MOTION_PROTOCOL_MAX_SAMPLES * MOTION_PROTOCOL_SAMPLE_SIZE + \
     MOTION_PROTOCOL_MAX_IMU_FRAMES * MOTION_PROTOCOL_IMU_FRAME_SIZE)

/**
 * Encode one packet.  Returns the number of bytes written, or 0 if the
 * arguments are invalid or the buffer is too small.
 */
size_t motion_protocol_encode(uint8_t *buffer, size_t capacity, uint32_t packet_sequence,
                              uint32_t period_us, const motion_sample_t *samples,
                              size_t sample_count);

/** Encode one protocol v2 packet (at least one sample or frame). */
size_t motion_protocol_encode_imu(uint8_t *buffer, size_t capacity, uint32_t packet_sequence,
                                  uint32_t period_us, const motion_sample_t *samples,
                                  size_t sample_count, const imu_frame_t *frames,
                                  size_t frame_count);
