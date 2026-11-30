#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Rotational speed from pulse times (plain C, no ESP-IDF dependency).
 *
 * A hall switch gives one pulse each time a magnet on the gear passes it, so
 * there are pulses_per_rev pulses per revolution.  Once per sampling tick the
 * caller passes the times of the pulses seen since the previous tick:
 *
 *   rpm = 60e6 * intervals / (sum of those intervals [us] * pulses_per_rev)
 *
 * over the intervals that ended in this tick, so at high speed it averages
 * all pulses of the tick and at low speed it holds the last interval.  An
 * interval longer than timeout_us started from standstill and is not used.
 * Without a new pulse the speed can be at most one pulse interval per the
 * time since the last pulse, so the reading falls as soon as the gear slows
 * down, and it becomes 0 when no pulse came for timeout_us.
 */

typedef struct {
    uint32_t pulses_per_rev; /* magnets on the gear (>= 1) */
    uint32_t timeout_us;     /* no pulse for longer than this: stopped */
} rpm_meter_config_t;

typedef struct {
    rpm_meter_config_t config;
    bool have_edge;
    int64_t last_edge_us;
    float rpm;
} rpm_meter_t;

typedef struct {
    float rpm;               /* gear revolutions per minute (>= 0) */
    uint32_t pulses;         /* pulses in this update */
    bool measured;           /* rpm comes from pulse intervals that ended in this update */
    bool stopped;            /* no pulse within the timeout (rpm is 0) */
} rpm_meter_output_t;

void rpm_meter_init(rpm_meter_t *meter, const rpm_meter_config_t *config);

/** Takes effect from the next measured interval (0 is ignored). */
void rpm_meter_set_pulses_per_rev(rpm_meter_t *meter, uint32_t pulses_per_rev);

/**
 * edges: times [us, increasing] of the newest `stored` of the `count` pulses
 * that arrived since the previous update.  stored < count when more pulses
 * arrived than the caller could keep; the intervals between the kept ones are used.
 * now_us: time of this update (not earlier than the last edge).
 */
void rpm_meter_update(rpm_meter_t *meter, const int64_t *edges, size_t stored, uint32_t count, int64_t now_us,
                      rpm_meter_output_t *out);
