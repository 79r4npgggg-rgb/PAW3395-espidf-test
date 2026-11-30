#include "rpm_meter.h"

#include <string.h>

void rpm_meter_init(rpm_meter_t *meter, const rpm_meter_config_t *config)
{
    memset(meter, 0, sizeof(*meter));
    meter->config = *config;
    if (meter->config.pulses_per_rev == 0) {
        meter->config.pulses_per_rev = 1;
    }
}

void rpm_meter_set_pulses_per_rev(rpm_meter_t *meter, uint32_t pulses_per_rev)
{
    if (pulses_per_rev > 0) {
        meter->config.pulses_per_rev = pulses_per_rev;
    }
}

static float rpm_from(int64_t interval_sum_us, uint32_t intervals, uint32_t pulses_per_rev)
{
    return (float)(60.0e6 * (double)intervals / ((double)interval_sum_us * (double)pulses_per_rev));
}

void rpm_meter_update(rpm_meter_t *meter, const int64_t *edges, size_t stored, uint32_t count, int64_t now_us,
                      rpm_meter_output_t *out)
{
    const int64_t timeout_us = (int64_t)meter->config.timeout_us;
    memset(out, 0, sizeof(*out));
    out->pulses = count;

    if (count > 0 && stored > 0) {
        int64_t sum_us = 0;
        uint32_t intervals = 0;
        /* The previous pulse precedes edges[0] only if no pulse time was dropped (stored == count). */
        int64_t previous = meter->last_edge_us;
        bool have_previous = meter->have_edge && stored >= count;
        for (size_t k = 0; k < stored; ++k) {
            const int64_t d = edges[k] - previous;
            if (have_previous && d > 0 && d <= timeout_us) {
                sum_us += d;
                ++intervals;
            }
            previous = edges[k];
            have_previous = true;
        }
        meter->have_edge = true;
        meter->last_edge_us = edges[stored - 1];
        if (intervals > 0) {
            meter->rpm = rpm_from(sum_us, intervals, meter->config.pulses_per_rev);
            out->measured = true;
        } else {
            /* First pulse after standstill: the speed is known from the next one. */
            meter->rpm = 0.0f;
        }
    } else if (!meter->have_edge || now_us - meter->last_edge_us > timeout_us) {
        /* Stopped: the last pulse no longer starts a valid interval. */
        meter->have_edge = false;
        meter->rpm = 0.0f;
        out->stopped = true;
    } else if (meter->rpm > 0.0f && now_us > meter->last_edge_us) {
        const float bound = rpm_from(now_us - meter->last_edge_us, 1, meter->config.pulses_per_rev);
        if (bound < meter->rpm) {
            meter->rpm = bound;
        }
    }
    out->rpm = meter->rpm;
}
