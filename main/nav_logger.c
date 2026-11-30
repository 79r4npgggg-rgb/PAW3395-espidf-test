#include "nav_logger.h"

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

#define MIN_RING_SAMPLES 256U
/* Internal RAM left free when the ring is allocated: the PAW3395 ring (allocated later),
 * Wi-Fi, the HTTP server and the task stacks.  The ring is shortened rather than starving them. */
#define HEAP_RESERVE_BYTES (100U * 1024U)
#define NVS_NAMESPACE "paw3395_nav"
#define NVS_KEY_SCALE "cnt_per_m"

static const char *TAG = "nav";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
/* Guarded by s_lock. */
static nav_sample_t *s_ring;
static uint32_t s_ring_size; /* power of two */
static uint32_t s_ring_mask;
static uint32_t s_filled;
static nav_logger_stats_t s_stats;
static uint32_t s_reset_requests;
static bool s_scale_pending;
static float s_pending_scale;

/* Constant after init. */
static yaw_config_t s_yaw_config;
static traj_config_t s_traj_config;

/* Owned by the sampling task. */
static yaw_estimator_t s_est;
static traj_state_t s_traj;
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
    /* Prefer a shorter resume history over failing or starving Wi-Fi when internal RAM is short. */
    const size_t free_bytes = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    while (size > MIN_RING_SAMPLES && size * sizeof(nav_sample_t) + HEAP_RESERVE_BYTES > free_bytes) {
        size >>= 1;
    }
    while ((s_ring = heap_caps_calloc(size, sizeof(nav_sample_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)) == NULL &&
           size > MIN_RING_SAMPLES) {
        size >>= 1;
    }
    if (s_ring == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (size < config->ring_samples) {
        ESP_LOGW(TAG, "only %u yaw records fit in RAM (requested %u; %u bytes free)", (unsigned int)size,
                 (unsigned int)config->ring_samples, (unsigned int)free_bytes);
    }
    s_ring_size = size;
    s_ring_mask = size - 1;
    s_stats.ring_samples = size;
    s_stats.counts_per_m = config->traj.counts_per_m;
    s_yaw_config = config->yaw;
    s_traj_config = config->traj;
    yaw_estimator_init(&s_est, &config->yaw);
    traj_init(&s_traj, &config->traj);
    ESP_LOGI(TAG, "yaw estimate: stationary when gyro < %.2f deg/s, | |a| - 1 g | < %.3f g, "
             "PAW3395 |Delta| <= %d, SQUAL >= %d for %u ms; drift correction at %s; ring %u",
             (double)config->yaw.still_gyro_dps, (double)config->yaw.still_acc_g, config->yaw.still_paw_counts,
             config->yaw.still_min_squal, (unsigned int)(config->yaw.still_hold_us / 1000U),
             config->yaw.still_correction ? "every stop" : "the first stop only", (unsigned int)size);
    const traj_config_t *t = &config->traj;
    ESP_LOGI(TAG, "trajectory: vehicle X = %cPAW %c, Y = %cPAW %c; PAW3395 at %+.0f mm forward, %+.0f mm right "
             "of the body centre (correction %s); %.1f counts/m until a saved calibration is loaded",
             t->paw_sign[0] < 0 ? '-' : '+', 'X' + t->paw_axis[0], t->paw_sign[1] < 0 ? '-' : '+',
             'X' + t->paw_axis[1], (double)t->mount_x_mm, (double)t->mount_y_mm,
             t->offset_correction ? "on" : "off", (double)t->counts_per_m);
    return ESP_OK;
}

static void use_scale(float counts_per_m, bool saved)
{
    portENTER_CRITICAL(&s_lock);
    s_pending_scale = counts_per_m;
    s_scale_pending = true;
    s_stats.counts_per_m = counts_per_m;
    s_stats.scale_saved = saved;
    portEXIT_CRITICAL(&s_lock);
}

void nav_logger_load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        ESP_LOGW(TAG, "no saved PAW3395 scale: using %.1f counts/m from menuconfig (calibrate on the page)",
                 (double)s_traj_config.counts_per_m);
        return;
    }
    uint32_t bits = 0;
    const esp_err_t err = nvs_get_u32(handle, NVS_KEY_SCALE, &bits);
    nvs_close(handle);
    float counts_per_m;
    memcpy(&counts_per_m, &bits, sizeof(counts_per_m));
    if (err == ESP_OK && counts_per_m >= NAV_MIN_COUNTS_PER_M && counts_per_m <= NAV_MAX_COUNTS_PER_M) {
        use_scale(counts_per_m, true);
        ESP_LOGI(TAG, "saved PAW3395 scale: %.1f counts/m", (double)counts_per_m);
    } else {
        ESP_LOGW(TAG, "no saved PAW3395 scale: using %.1f counts/m from menuconfig (calibrate on the page)",
                 (double)s_traj_config.counts_per_m);
    }
}

esp_err_t nav_logger_set_counts_per_m(float counts_per_m)
{
    if (!(counts_per_m >= NAV_MIN_COUNTS_PER_M && counts_per_m <= NAV_MAX_COUNTS_PER_M)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        uint32_t bits;
        memcpy(&bits, &counts_per_m, sizeof(bits));
        err = nvs_set_u32(handle, NVS_KEY_SCALE, bits);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    /* Used even if saving failed; it then lasts until the next reboot. */
    use_scale(counts_per_m, err == ESP_OK);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "PAW3395 scale set and saved: %.1f counts/m", (double)counts_per_m);
    } else {
        ESP_LOGE(TAG, "PAW3395 scale %.1f counts/m in use but not saved: %s", (double)counts_per_m,
                 esp_err_to_name(err));
    }
    return err;
}

void nav_logger_request_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    ++s_reset_requests;
    portEXIT_CRITICAL(&s_lock);
}

void nav_logger_update(const motion_sample_t *sample, const imu_frame_t *frames, size_t count,
                       const nav_aux_t *aux)
{
    if (s_ring == NULL || sample == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const uint32_t requests = s_reset_requests;
    const bool scale_pending = s_scale_pending;
    const float scale = s_pending_scale;
    s_scale_pending = false;
    portEXIT_CRITICAL(&s_lock);
    if (scale_pending) {
        traj_set_counts_per_m(&s_traj, scale);
    }
    const bool reset = requests != s_resets_applied;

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
    if (reset) {
        /* After this tick's IMU frames and before its PAW3395 motion is added: both cover
         * the time before the request, so the new origin is where the car is now. */
        s_resets_applied = requests;
        yaw_estimator_reset(&s_est);
        traj_reset(&s_traj);
        ++s_reset_count;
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

    /* Without a current yaw the heading of the motion is unknown. */
    const bool yaw_valid = (out.flags & (YAW_FLAG_NO_IMU | YAW_FLAG_IMU_STALE)) == 0;
    traj_output_t traj;
    traj_update(&s_traj, reset ? 0 : sample->delta_x, reset ? 0 : sample->delta_y, paw.valid, out.yaw_deg,
                yaw_valid, &traj);

    const nav_sample_t record = {
        .sequence = sample->sequence,
        .timestamp_us = sample->timestamp_us,
        .imu_sequence = s_imu_sequence,
        .yaw_deg = (float)out.yaw_deg,
        .yaw_rate_dps = out.yaw_rate_dps,
        .roll_deg = out.roll_deg,
        .pitch_deg = out.pitch_deg,
        .gyro_bias_z_dps = out.bias_dps[2],
        .flags = (uint16_t)(out.flags | (traj.skipped ? NAV_FLAG_TRAJ_SKIPPED : 0)),
        .imu_gaps = out.gaps,
        .reset_count = s_reset_count,
        .world_dx_mm = traj.world_dx_mm,
        .world_dy_mm = traj.world_dy_mm,
        .sensor_x_mm = (float)traj.sensor_x_mm,
        .sensor_y_mm = (float)traj.sensor_y_mm,
        .center_x_mm = (float)traj.center_x_mm,
        .center_y_mm = (float)traj.center_y_mm,
        .distance_mm = (float)traj.distance_mm,
        .aux = aux != NULL ? *aux : (nav_aux_t){.tof_status = 255, .ride_height_mm = NAN},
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
    if (traj.skipped) {
        ++s_stats.traj_skipped;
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

void nav_logger_get_config(yaw_config_t *yaw, traj_config_t *traj)
{
    if (yaw != NULL) {
        *yaw = s_yaw_config;
    }
    if (traj != NULL) {
        *traj = s_traj_config;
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
    ESP_LOGI(TAG, "trajectory: centre X %+.1f Y %+.1f mm | PAW3395 X %+.1f Y %+.1f mm | distance %.3f m | "
             "%.1f counts/m (%s) | skipped reads %u",
             (double)r->center_x_mm, (double)r->center_y_mm, (double)r->sensor_x_mm, (double)r->sensor_y_mm,
             (double)r->distance_mm / 1000.0, (double)stats.counts_per_m,
             stats.scale_saved ? "calibrated" : "menuconfig default, not calibrated",
             (unsigned int)stats.traj_skipped);
}
