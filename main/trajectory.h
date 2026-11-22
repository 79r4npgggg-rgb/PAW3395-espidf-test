#pragma once

/*
 * Road-frame trajectory from the PAW3395 motion and the yaw angle.  Plain C
 * without ESP-IDF dependencies (tested by test/host/test_trajectory.c).
 *
 * Frames (SAE, Z down, as for the yaw):
 *   vehicle: X forward, Y right; origin at the body centre
 *   road:    X = vehicle X and Y = vehicle Y at the last reset; origin = body
 *            centre at the last reset
 *
 * Per PAW3395 read: d = (vehicle-frame displacement of the sensor point, mm)
 * = sign * Delta[axis] / counts_per_m * 1000, rotated by the mean yaw over the
 * read interval:
 *   [dX]   [cos psi  -sin psi] [dx]
 *   [dY] = [sin psi   cos psi] [dy]        psi positive clockwise from above
 * The sensor position is the running sum.  The body centre is
 *   centre = sensor - R(psi) * r
 * with r = sensor position relative to the body centre in the vehicle frame,
 * so the centre starts at (0, 0) and the sensor at r.  The motion of a read is
 * not added (and is flagged) when the read failed or no yaw is available.
 */

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float counts_per_m;      /* PAW3395 counts per metre of travel */
    uint8_t paw_axis[2];     /* PAW3395 axis (0 = X, 1 = Y) seen as vehicle X (forward), Y (right) */
    int8_t paw_sign[2];
    float mount_x_mm;        /* PAW3395 position from the body centre: forward, */
    float mount_y_mm;        /* right (vehicle frame) */
    bool offset_correction;  /* false: the centre trajectory is the sensor trajectory */
} traj_config_t;

typedef struct {
    float world_dx_mm;       /* displacement of the sensor point in this read, road frame */
    float world_dy_mm;
    double sensor_x_mm;      /* road frame */
    double sensor_y_mm;
    double center_x_mm;
    double center_y_mm;
    double distance_mm;      /* path length of the sensor point since the reset */
    bool skipped;            /* this read's motion was not added */
} traj_output_t;

typedef struct {
    traj_config_t config;
    double mm_per_count;
    double sensor_x_mm;
    double sensor_y_mm;
    double distance_mm;
    bool have_yaw;
    double last_yaw_rad;     /* yaw at the previous read */
} traj_state_t;

/** Parse "+X", "-Y", ... (case-insensitive). */
bool traj_parse_axis(const char *text, uint8_t *axis, int8_t *sign);

void traj_init(traj_state_t *traj, const traj_config_t *config);

/** Centre back to the origin, heading reference = yaw 0 (reset the yaw at the same time). */
void traj_reset(traj_state_t *traj);

/** New scale from the next read on; positions so far are kept. */
void traj_set_counts_per_m(traj_state_t *traj, float counts_per_m);

void traj_update(traj_state_t *traj, int16_t delta_x, int16_t delta_y, bool paw_valid, double yaw_deg,
                 bool yaw_valid, traj_output_t *out);
