#include "trajectory.h"

#include <ctype.h>
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

bool traj_parse_axis(const char *text, uint8_t *axis, int8_t *sign)
{
    if (text == NULL) {
        return false;
    }
    while (isspace((unsigned char)*text)) ++text;
    *sign = 1;
    if (*text == '+' || *text == '-') {
        *sign = *text == '-' ? -1 : 1;
        ++text;
    }
    const char c = (char)toupper((unsigned char)*text);
    if (c != 'X' && c != 'Y') {
        return false;
    }
    *axis = (uint8_t)(c - 'X');
    ++text;
    while (isspace((unsigned char)*text)) ++text;
    return *text == '\0';
}

static double mm_per_count_for(float counts_per_m)
{
    return counts_per_m > 0.0f ? 1000.0 / (double)counts_per_m : 0.0;
}

void traj_init(traj_state_t *traj, const traj_config_t *config)
{
    memset(traj, 0, sizeof(*traj));
    traj->config = *config;
    traj->mm_per_count = mm_per_count_for(config->counts_per_m);
    traj_reset(traj);
}

void traj_reset(traj_state_t *traj)
{
    /* R(0) = I: the sensor starts at its mounting offset from the centre. */
    traj->sensor_x_mm = traj->config.offset_correction ? (double)traj->config.mount_x_mm : 0.0;
    traj->sensor_y_mm = traj->config.offset_correction ? (double)traj->config.mount_y_mm : 0.0;
    traj->distance_mm = 0.0;
    traj->have_yaw = false;
    traj->last_yaw_rad = 0.0;
}

void traj_set_counts_per_m(traj_state_t *traj, float counts_per_m)
{
    traj->config.counts_per_m = counts_per_m;
    traj->mm_per_count = mm_per_count_for(counts_per_m);
}

/* Angle in [-pi, pi) so that single-precision sin/cos stay accurate for any turn count. */
static float wrap_rad(double rad)
{
    return (float)(rad - 2.0 * PI * floor((rad + PI) / (2.0 * PI)));
}

void traj_update(traj_state_t *traj, int16_t delta_x, int16_t delta_y, bool paw_valid, double yaw_deg,
                 bool yaw_valid, traj_output_t *out)
{
    const traj_config_t *c = &traj->config;
    const double yaw_rad = yaw_deg * (PI / 180.0);
    float dx_world = 0.0f;
    float dy_world = 0.0f;
    const bool use = paw_valid && yaw_valid;
    if (use) {
        const int16_t raw[2] = {delta_x, delta_y};
        const double bx = (double)(c->paw_sign[0] * raw[c->paw_axis[0]]) * traj->mm_per_count;
        const double by = (double)(c->paw_sign[1] * raw[c->paw_axis[1]]) * traj->mm_per_count;
        /* Delta covers the interval since the previous read: use the mean heading over it. */
        const double previous = traj->have_yaw ? traj->last_yaw_rad : yaw_rad;
        const float heading = wrap_rad(0.5 * (previous + yaw_rad));
        const double cos_h = (double)cosf(heading);
        const double sin_h = (double)sinf(heading);
        dx_world = (float)(cos_h * bx - sin_h * by);
        dy_world = (float)(sin_h * bx + cos_h * by);
        traj->sensor_x_mm += cos_h * bx - sin_h * by;
        traj->sensor_y_mm += sin_h * bx + cos_h * by;
        traj->distance_mm += sqrt(bx * bx + by * by);
    }
    if (yaw_valid) {
        traj->last_yaw_rad = yaw_rad;
        traj->have_yaw = true;
    } else {
        /* After an outage the first interval must not mix in a stale heading. */
        traj->have_yaw = false;
    }

    double center_x = traj->sensor_x_mm;
    double center_y = traj->sensor_y_mm;
    if (c->offset_correction) {
        /* Without a current yaw, the last known heading is the best estimate. */
        const float heading = wrap_rad(yaw_valid ? yaw_rad : traj->last_yaw_rad);
        const double cos_h = (double)cosf(heading);
        const double sin_h = (double)sinf(heading);
        center_x -= cos_h * (double)c->mount_x_mm - sin_h * (double)c->mount_y_mm;
        center_y -= sin_h * (double)c->mount_x_mm + cos_h * (double)c->mount_y_mm;
    }

    *out = (traj_output_t){
        .world_dx_mm = dx_world,
        .world_dy_mm = dy_world,
        .sensor_x_mm = traj->sensor_x_mm,
        .sensor_y_mm = traj->sensor_y_mm,
        .center_x_mm = center_x,
        .center_y_mm = center_y,
        .distance_mm = traj->distance_mm,
        .skipped = !use && (delta_x != 0 || delta_y != 0 || !paw_valid),
    };
}
