#include "yaw_estimator.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DEG_PER_RAD_F 57.29578f
/* No extrapolation from an IMU frame further than this many periods from the PAW3395 time. */
#define STALE_PERIODS 3U
/* tan(pitch) in the Euler-rate equations is limited to this pitch. */
#define MAX_TILT_PITCH_DEG 85.0f

void yaw_estimator_init(yaw_estimator_t *est, const yaw_config_t *config)
{
    memset(est, 0, sizeof(*est));
    est->config = *config;
    if (est->config.imu_period_us == 0) {
        est->config.imu_period_us = 10000;
    }
    est->tick_still = true;
    est->reset_flag = true;
}

void yaw_estimator_reset(yaw_estimator_t *est)
{
    /* Applied in the next end_tick(), so that the yaw is exactly 0 at that PAW3395 time. */
    est->reset_pending = true;
}

double yaw_wrap_deg(double deg)
{
    double wrapped = fmod(deg, 360.0);
    if (wrapped <= -180.0) {
        wrapped += 360.0;
    } else if (wrapped > 180.0) {
        wrapped -= 360.0;
    }
    return wrapped;
}

static float norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float wrap_deg_f(float deg)
{
    float wrapped = fmodf(deg, 360.0f);
    if (wrapped <= -180.0f) {
        wrapped += 360.0f;
    } else if (wrapped > 180.0f) {
        wrapped -= 360.0f;
    }
    return wrapped;
}

/* Roll/pitch are for reference only, so single precision (the ESP32-S3 FPU) is enough. */
static void update_tilt(yaw_estimator_t *est, const float rate_dps[3], const float acc_g[3], float dt_s)
{
    const yaw_config_t *c = &est->config;
    /* Specific force at rest is (0, 0, -1 g) in the SAE frame. */
    const float roll_acc = atan2f(-acc_g[1], -acc_g[2]) * DEG_PER_RAD_F;
    const float pitch_acc = atan2f(acc_g[0], sqrtf(acc_g[1] * acc_g[1] + acc_g[2] * acc_g[2])) * DEG_PER_RAD_F;
    const bool acc_usable = fabsf(norm3(acc_g) - 1.0f) < c->tilt_acc_gate_g;
    if (!acc_usable) {
        est->tick_tilt_gyro_only = true;
    }
    if (!est->tilt_valid) {
        est->roll_deg = roll_acc;
        est->pitch_deg = pitch_acc;
        est->tilt_valid = true;
        return;
    }

    float roll = est->roll_deg;
    float pitch = est->pitch_deg;
    if (dt_s > 0.0f) {
        const float phi = roll / DEG_PER_RAD_F;
        float theta = pitch;
        if (theta > MAX_TILT_PITCH_DEG) theta = MAX_TILT_PITCH_DEG;
        if (theta < -MAX_TILT_PITCH_DEG) theta = -MAX_TILT_PITCH_DEG;
        theta /= DEG_PER_RAD_F;
        const float p = rate_dps[0];
        const float q = rate_dps[1];
        const float r = rate_dps[2];
        roll += (p + tanf(theta) * (q * sinf(phi) + r * cosf(phi))) * dt_s;
        pitch += (q * cosf(phi) - r * sinf(phi)) * dt_s;
        if (acc_usable) {
            const float alpha = dt_s / (c->tilt_tau_s + dt_s);
            roll += alpha * wrap_deg_f(roll_acc - roll);
            pitch += alpha * (pitch_acc - pitch);
        }
    }
    if (pitch > 90.0f) pitch = 90.0f;
    if (pitch < -90.0f) pitch = -90.0f;
    est->roll_deg = wrap_deg_f(roll);
    est->pitch_deg = pitch;
}

static void note_gap(yaw_estimator_t *est)
{
    if (est->gaps < UINT16_MAX) {
        ++est->gaps;
    }
    est->tick_gap = true;
    est->tick_still = false;
    est->candidate = false;
    est->stationary = false;
}

void yaw_estimator_add_imu(yaw_estimator_t *est, const yaw_imu_sample_t *sample)
{
    const yaw_config_t *c = &est->config;
    float rate[3];
    for (int i = 0; i < 3; ++i) {
        rate[i] = sample->gyr_dps[i] - est->bias[i];
    }
    const bool still = !sample->saturated && fabsf(norm3(sample->acc_g) - 1.0f) < c->still_acc_g &&
                       norm3(rate) < c->still_gyro_dps;

    double dt_s = 0.0;
    if (est->have_frame) {
        if (sample->lost_before > 0) {
            /* Samples are missing: their rotation is unknown, so it is not integrated. */
            note_gap(est);
        } else {
            /* Consecutive samples are one ODR period apart.  The time stamp difference is
             * used when it is plausible; a jump means the time base moved, not lost data. */
            const int32_t dt_us = (int32_t)(sample->timestamp_us - est->last_us);
            const int32_t period = (int32_t)c->imu_period_us;
            dt_s = (dt_us >= period / 2 && dt_us <= period + period / 2 ? (double)dt_us : (double)period) * 1e-6;
        }
    }

    if (est->stationary && !still) {
        est->stationary = false;
        est->candidate = false;
        /* The car is moving in this tick after all: apply what earlier frames held back. */
        est->yaw_deg += est->tick_held_deg;
        est->tick_held_deg = 0.0;
    }
    if (dt_s > 0.0) {
        const float previous = est->last_gyr[2] - est->bias[2];
        const double increment = 0.5 * ((double)previous + (double)rate[2]) * dt_s;
        /* While stationary the rotation is held back until end_tick() knows the PAW3395 result. */
        if (est->stationary) {
            est->tick_held_deg += increment;
        } else {
            est->yaw_deg += increment;
        }
    }
    update_tilt(est, rate, sample->acc_g, (float)dt_s);

    if (est->tick_frames == 0) {
        /* A stop starting with this tick keeps the interval leading into it, which may still
         * include rotation from before the stop. */
        est->tick_anchor_yaw_deg = est->yaw_deg;
    }
    ++est->tick_frames;
    if (!still) {
        est->tick_still = false;
    }
    for (int i = 0; i < 3; ++i) {
        est->tick_sum[i] += (double)sample->gyr_dps[i];
        est->last_gyr[i] = sample->gyr_dps[i];
    }
    if (sample->saturated) {
        est->tick_saturated = true;
    }
    est->last_frame_still = still;
    est->last_us = sample->timestamp_us;
    est->have_frame = true;
}

static void update_stationary(yaw_estimator_t *est, const yaw_paw_sample_t *paw, bool still)
{
    const yaw_config_t *c = &est->config;
    if (!still) {
        est->candidate = false;
        est->stationary = false;
        return;
    }
    if (!est->candidate) {
        est->candidate = true;
        est->candidate_first = !est->calibrated;
        est->candidate_us = 0;
        est->candidate_yaw_deg = est->tick_frames > 0 ? est->tick_anchor_yaw_deg : est->tick_start_yaw_deg;
        est->candidate_frames = 0;
        for (int i = 0; i < 3; ++i) {
            est->candidate_sum[i] = 0.0;
            est->candidate_bias_ref[i] = est->bias[i];
        }
    }
    /* The tick covers the interval since the previous PAW3395 sample.  64 bits: a stop may
     * outlast the 71.6 min wrap of the 32-bit time stamps. */
    est->candidate_us += est->have_paw ? (uint32_t)(paw->timestamp_us - est->last_paw_us) : c->imu_period_us;
    est->candidate_frames += est->tick_frames;
    for (int i = 0; i < 3; ++i) {
        est->candidate_sum[i] += est->tick_sum[i];
    }

    if (!est->stationary && est->candidate_us >= c->still_hold_us && est->candidate_frames > 0 &&
        (c->still_correction || est->candidate_first)) {
        est->stationary = true;
        /* The whole window was stationary: drop the rotation integrated in it. */
        est->yaw_deg = est->candidate_yaw_deg;
        ++est->still_periods;
    }
    if (est->stationary) {
        const double duration_s = (double)est->candidate_us * 1e-6;
        const double tau_s = (double)c->bias_tau_s;
        const double weight = est->candidate_first || tau_s <= 0.0 ? 1.0 : duration_s / (duration_s + tau_s);
        for (int i = 0; i < 3; ++i) {
            const double mean = est->candidate_sum[i] / (double)est->candidate_frames;
            const double reference = (double)est->candidate_bias_ref[i];
            est->bias[i] = (float)(reference + weight * (mean - reference));
        }
        est->calibrated = true;
    }
}

void yaw_estimator_end_tick(yaw_estimator_t *est, const yaw_paw_sample_t *paw, yaw_output_t *out)
{
    const yaw_config_t *c = &est->config;
    const int32_t stale_us = (int32_t)(STALE_PERIODS * c->imu_period_us);
    const int32_t since_frame_us = (int32_t)(paw->timestamp_us - est->last_us);
    const bool fresh = est->have_frame && since_frame_us >= -stale_us && since_frame_us <= stale_us;

    const bool paw_ok = paw->valid && paw->squal >= c->still_min_squal;
    const bool paw_still = paw_ok && abs(paw->delta_x) <= c->still_paw_counts &&
                           abs(paw->delta_y) <= c->still_paw_counts;
    /* A tick without a frame (the two clocks drift) uses the newest frame. */
    const bool imu_still = fresh && (est->tick_frames > 0 ? est->tick_still : est->last_frame_still);
    const bool still = paw_still && imu_still && !est->tick_gap;
    if (!still) {
        /* Only the PAW3395 saw the car move: keep the rotation held back in this tick. */
        est->yaw_deg += est->tick_held_deg;
    }
    est->tick_held_deg = 0.0;
    update_stationary(est, paw, still);

    const double rate = est->have_frame ? (double)(est->last_gyr[2] - est->bias[2]) : 0.0;
    /* Yaw of the newest frame carried to the PAW3395 time. */
    const double carry = fresh && !est->stationary ? rate * (double)since_frame_us * 1e-6 : 0.0;
    if (est->reset_pending) {
        est->reset_pending = false;
        est->yaw_deg = -carry;
        /* A stop in progress must not roll the yaw back to a value from before the reset. */
        est->candidate_yaw_deg = est->yaw_deg;
        est->gaps = 0;
        est->reset_flag = true;
    }
    const double yaw = est->yaw_deg + carry;

    uint16_t flags = 0;
    if (!est->calibrated) flags |= YAW_FLAG_UNCALIBRATED;
    if (est->stationary) flags |= YAW_FLAG_STATIONARY;
    if (still) flags |= YAW_FLAG_STILL;
    if (est->tick_gap) flags |= YAW_FLAG_IMU_GAP;
    if (!est->have_frame) flags |= YAW_FLAG_NO_IMU;
    else if (!fresh) flags |= YAW_FLAG_IMU_STALE;
    if (est->reset_flag) flags |= YAW_FLAG_RESET;
    if (est->tick_saturated) flags |= YAW_FLAG_GYRO_SATURATED;
    if (est->tick_tilt_gyro_only) flags |= YAW_FLAG_TILT_GYRO_ONLY;
    if (!paw_ok) flags |= YAW_FLAG_PAW_INVALID;

    *out = (yaw_output_t){
        .yaw_deg = yaw,
        .yaw_rate_dps = (float)rate,
        .roll_deg = est->roll_deg,
        .pitch_deg = est->pitch_deg,
        .bias_dps = {est->bias[0], est->bias[1], est->bias[2]},
        .flags = flags,
        .gaps = est->gaps,
    };

    est->reset_flag = false;
    est->tick_frames = 0;
    est->tick_still = true;
    est->tick_gap = false;
    est->tick_saturated = false;
    est->tick_tilt_gyro_only = false;
    for (int i = 0; i < 3; ++i) {
        est->tick_sum[i] = 0.0;
    }
    est->tick_start_yaw_deg = est->yaw_deg;
    est->last_paw_us = paw->timestamp_us;
    est->have_paw = true;
}
