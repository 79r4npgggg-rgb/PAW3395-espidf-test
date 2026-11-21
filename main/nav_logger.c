#include "nav_logger.h"

#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#define MIN_RING_SAMPLES 256U

static const char *TAG = "nav";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
/* Guarded by s_lock. */
static nav_sample_t *s_ring;
static uint32_t s_ring_size; /* power of two */
static uint32_t s_ring_mask;
static uint32_t s_filled;
static nav_logger_stats_t s_stats;
static uint32_t s_reset_requests;

/* Owned by the sampling task. */
static yaw_estimator_t s_est;
static uint32_t s_resets_applied;
static uint8_t s_reset_count;
static uint32_t s_imu_sequence;

esp_err_t nav_logger_init(const nav_logger_config_t *config)
{
    if (config == NULL || s_ring != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t size = MIN_RING_SAMPLES;
    while (size < config->ring_samples && size < (1U << 16)) {
        size <<= 1;
    }
    /* Prefer a shorter resume history over failing when internal RAM is short. */
    while ((s_ring = heap_caps_calloc(size, sizeof(nav_sample_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)) == NULL &&
           size > MIN_RING_SAMPLES) {
        size >>= 1;
    }
    if (s_ring == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (size < config->ring_samples) {
        ESP_LOGW(TAG, "only %u yaw records fit in RAM (requested %u)", (unsigned int)size,
                 (unsigned int)config->ring_samples);
    }
    s_ring_size = size;
    s_ring_mask = size - 1;
    s_stats.ring_samples = size;
    yaw_estimator_init(&s_est, &config->yaw);
    ESP_LOGI(TAG, "yaw estimate: stationary when gyro < %.2f deg/s, | |a| - 1 g | < %.3f g, "
             "PAW3395 |Delta| <= %d, SQUAL >= %d for %u ms; drift correction at %s; ring %u",
             (double)config->yaw.still_gyro_dps, (double)config->yaw.still_acc_g, config->yaw.still_paw_counts,
             config->yaw.still_min_squal, (unsigned int)(config->yaw.still_hold_us / 1000U),
             config->yaw.still_correction ? "every stop" : "the first stop only", (unsigned int)size);
    return ESP_OK;
}

void nav_logger_request_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    ++s_reset_requests;
    portEXIT_CRITICAL(&s_lock);
}

void nav_logger_update(const motion_sample_t *sample, const imu_frame_t *frames, size_t count)
{
    if (s_ring == NULL || sample == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const uint32_t requests = s_reset_requests;
    portEXIT_CRITICAL(&s_lock);
    const bool reset = requests != s_resets_applied;
    if (reset) {
        s_resets_applied = requests;
        yaw_estimator_reset(&s_est);
        ++s_reset_count;
    }

    for (size_t i = 0; i < count; ++i) {
        const imu_frame_t *frame = &frames[i];
        yaw_imu_sample_t input = {
            .timestamp_us = frame->timestamp_us,
            .lost_before = frame->lost_before,
            .saturated = (frame->flags & IMU_FRAME_FLAG_GYR_SATURATED) != 0,
        };
        imu_logger_to_body(frame, input.acc_g, input.gyr_dps);
        yaw_estimator_add_imu(&s_est, &input);
        s_imu_sequence = frame->sequence;
    }

    const yaw_paw_sample_t paw = {
        .timestamp_us = sample->timestamp_us,
        .delta_x = sample->delta_x,
        .delta_y = sample->delta_y,
        .squal = sample->squal,
        .valid = (sample->flags & MOTION_SAMPLE_FLAG_READ_ERROR) == 0,
    };
    yaw_output_t out;
    yaw_estimator_end_tick(&s_est, &paw, &out);

    const nav_sample_t record = {
        .sequence = sample->sequence,
        .timestamp_us = sample->timestamp_us,
        .imu_sequence = s_imu_sequence,
        .yaw_deg = (float)out.yaw_deg,
        .yaw_rate_dps = out.yaw_rate_dps,
        .roll_deg = out.roll_deg,
        .pitch_deg = out.pitch_deg,
        .gyro_bias_z_dps = out.bias_dps[2],
        .flags = out.flags,
        .imu_gaps = out.gaps,
        .reset_count = s_reset_count,
    };

    portENTER_CRITICAL(&s_lock);
    s_ring[record.sequence & s_ring_mask] = record;
    if (s_filled < s_ring_size) {
        ++s_filled;
    }
    s_stats.next_sequence = record.sequence + 1;
    s_stats.calibrated = (out.flags & YAW_FLAG_UNCALIBRATED) == 0;
    s_stats.stationary = (out.flags & YAW_FLAG_STATIONARY) != 0;
    memcpy(s_stats.bias_dps, out.bias_dps, sizeof(s_stats.bias_dps));
    s_stats.still_periods = s_est.still_periods;
    if (s_stats.stationary) {
        s_stats.have_still = true;
        s_stats.last_still_us = record.timestamp_us;
    }
    if (out.flags & YAW_FLAG_IMU_GAP) {
        ++s_stats.imu_gap_ticks;
    }
    if (reset) {
        ++s_stats.resets;
    }
    s_stats.latest = record;
    s_stats.have_latest = true;
    portEXIT_CRITICAL(&s_lock);
}

size_t nav_logger_read(uint32_t *cursor, nav_sample_t *records, size_t max_records, uint32_t *lost)
{
    if (lost != NULL) {
        *lost = 0;
    }
    if (cursor == NULL || records == NULL || max_records == 0 || s_ring == NULL) {
        return 0;
    }

    uint32_t skipped = 0;
    uint32_t position = *cursor;
    size_t count;

    portENTER_CRITICAL(&s_lock);
    const uint32_t next = s_stats.next_sequence;
    const uint32_t oldest = next - s_filled;
    if ((int32_t)(next - position) < 0) {
        position = next;
    } else if ((int32_t)(position - oldest) < 0) {
        skipped = oldest - position;
        position = oldest;
    }
    const uint32_t available = next - position;
    count = available < max_records ? available : max_records;
    for (size_t i = 0; i < count; ++i) {
        records[i] = s_ring[(position + i) & s_ring_mask];
    }
    portEXIT_CRITICAL(&s_lock);

    *cursor = position + (uint32_t)count;
    if (lost != NULL) {
        *lost = skipped;
    }
    return count;
}

uint32_t nav_logger_next_sequence(void)
{
    portENTER_CRITICAL(&s_lock);
    const uint32_t next = s_stats.next_sequence;
    portEXIT_CRITICAL(&s_lock);
    return next;
}

void nav_logger_get_stats(nav_logger_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_lock);
}

void nav_logger_get_config(yaw_config_t *config)
{
    if (config != NULL) {
        *config = s_est.config;
    }
}

void nav_logger_log_summary(void)
{
    nav_logger_stats_t stats;
    nav_logger_get_stats(&stats);
    if (!stats.have_latest) {
        return;
    }
    const nav_sample_t *r = &stats.latest;
    const char *state = (r->flags & YAW_FLAG_NO_IMU)          ? "no IMU"
                        : (r->flags & YAW_FLAG_UNCALIBRATED)  ? "UNCALIBRATED - keep the car still"
                        : (r->flags & YAW_FLAG_STATIONARY)    ? "stationary, correcting"
                                                              : "calibrated";
    ESP_LOGI(TAG, "yaw %+7.2f deg (total %+.1f) rate %+7.2f dps | roll %+5.1f pitch %+5.1f | "
             "bias z %+.3f dps, %s | stops %u, gap ticks %u, resets %u",
             yaw_wrap_deg((double)r->yaw_deg), (double)r->yaw_deg, (double)r->yaw_rate_dps,
             (double)r->roll_deg, (double)r->pitch_deg, (double)r->gyro_bias_z_dps, state,
             (unsigned int)stats.still_periods, (unsigned int)stats.imu_gap_ticks, (unsigned int)stats.resets);
}
