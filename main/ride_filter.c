#include "ride_filter.h"

#include <string.h>

static uint32_t clamp_window(uint32_t window)
{
    return window < 1U ? 1U : window > RIDE_FILTER_MAX_WINDOW ? RIDE_FILTER_MAX_WINDOW : window;
}

void ride_filter_init(ride_filter_t *filter, uint32_t window, uint32_t max_gap_us)
{
    memset(filter, 0, sizeof(*filter));
    filter->window = clamp_window(window);
    filter->max_gap_us = max_gap_us;
}

void ride_filter_set_window(ride_filter_t *filter, uint32_t window)
{
    ride_filter_init(filter, window, filter->max_gap_us);
}

void ride_filter_add(ride_filter_t *filter, uint16_t distance_mm, uint32_t t_us)
{
    if (filter->have_last && t_us - filter->last_us > filter->max_gap_us) {
        filter->count = 0;
        filter->next = 0;
        filter->sum = 0;
    }
    if (filter->count == filter->window) {
        filter->sum -= filter->values[filter->next];
    } else {
        ++filter->count;
    }
    filter->values[filter->next] = distance_mm;
    filter->sum += distance_mm;
    filter->next = (filter->next + 1U) % filter->window;
    filter->have_last = true;
    filter->last_us = t_us;
}

bool ride_filter_mean(const ride_filter_t *filter, float *mean_mm)
{
    if (filter->count == 0) {
        return false;
    }
    *mean_mm = (float)filter->sum / (float)filter->count;
    return true;
}
