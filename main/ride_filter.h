#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Moving average of the newest valid distance measurements (plain C, no
 * ESP-IDF dependency).  Only measurements with a valid range status are
 * added.  If no valid measurement came for longer than max_gap_us, the old
 * ones are dropped first so that the average never spans a long dropout.
 */

#define RIDE_FILTER_MAX_WINDOW 64U

typedef struct {
    uint32_t window;         /* 1..RIDE_FILTER_MAX_WINDOW measurements; 1 = no averaging */
    uint32_t max_gap_us;
    uint16_t values[RIDE_FILTER_MAX_WINDOW];
    uint32_t count;          /* measurements in the average (<= window) */
    uint32_t next;           /* slot for the next measurement */
    uint32_t sum;
    bool have_last;
    uint32_t last_us;        /* time of the newest measurement (wrapping 32-bit microseconds) */
} ride_filter_t;

void ride_filter_init(ride_filter_t *filter, uint32_t window, uint32_t max_gap_us);

/** Change the window (clamped to 1..RIDE_FILTER_MAX_WINDOW); the average restarts. */
void ride_filter_set_window(ride_filter_t *filter, uint32_t window);

/** Add a valid measurement taken at t_us. */
void ride_filter_add(ride_filter_t *filter, uint16_t distance_mm, uint32_t t_us);

/** Mean of the measurements in the window; false before the first one. */
bool ride_filter_mean(const ride_filter_t *filter, float *mean_mm);
