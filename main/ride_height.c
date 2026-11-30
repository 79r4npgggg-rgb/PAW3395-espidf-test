#include "ride_height.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

#include "ride_filter.h"
#include "vl53l4cd.h"

#define NVS_NAMESPACE   "paw3395_aux"
#define NVS_KEY_OFFSET  "ride_off"
#define NVS_KEY_WINDOW  "ride_avg"
#define STATS_WINDOW_US 1000000U
/* The average restarts after this long without a valid measurement (at least 200 ms). */
#define MIN_GAP_US      200000U
#define GAP_BUDGETS     20U

static const char *TAG = "ride";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
/* Guarded by s_lock. */
static ride_height_info_t s_info;
static ride_height_stats_t s_stats;
static bool s_window_pending;

/* Owned by the sampling task after init. */
static ride_height_config_t s_config;
static vl53l4cd_t s_tof;
static ride_filter_t s_filter;
static uint32_t s_max_gap_us;
static bool s_have_measurement;
static vl53l4cd_result_t s_last;
static uint32_t s_window_start_us;
static uint32_t s_window_count;
static uint32_t s_window_max_read_us;
static bool s_window_started;
static uint32_t s_synthetic_last_us;
static bool s_synthetic_started;
static uint32_t s_synthetic_noise = 0x12345678U;

static uint32_t clamp_window(uint32_t window)
{
    return window < 1U ? 1U : window > RIDE_FILTER_MAX_WINDOW ? RIDE_FILTER_MAX_WINDOW : window;
}

esp_err_t ride_height_init(const ride_height_config_t *config, i2c_master_bus_handle_t bus)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_config = *config;
    s_config.avg_window = clamp_window(config->avg_window);
    memset(&s_info, 0, sizeof(s_info));
    s_info.enabled = config->enabled;
    s_info.synthetic = config->synthetic;
    s_info.address = config->address;
    s_info.timing_budget_ms = config->timing_budget_ms;
    s_info.avg_window = s_config.avg_window;
    s_info.offset_mm = config->offset_mm;
    s_info.default_avg_window = s_config.avg_window;
    s_info.default_offset_mm = config->offset_mm;
    s_max_gap_us = config->timing_budget_ms * 1000U * GAP_BUDGETS;
    if (s_max_gap_us < MIN_GAP_US) {
        s_max_gap_us = MIN_GAP_US;
    }
    ride_filter_init(&s_filter, s_config.avg_window, s_max_gap_us);
    if (!config->enabled) {
        ESP_LOGI(TAG, "ride height (VL53L4CD) disabled in menuconfig");
        return ESP_OK;
    }
    if (!config->synthetic) {
        if (bus == NULL) {
            ESP_LOGE(TAG, "no I2C bus: ride height unavailable");
            return ESP_ERR_INVALID_STATE;
        }
        const esp_err_t err = vl53l4cd_init(&s_tof, bus, config->address, config->scl_hz, config->timing_budget_ms);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "VL53L4CD unavailable (%s); continuing without ride height", esp_err_to_name(err));
            return err;
        }
        s_info.model_id = s_tof.model_id;
    }
    s_info.present = true;
    ESP_LOGI(TAG, "%s: %u Hz (timing budget %u ms), moving average of %u, offset %+.1f mm until a saved one "
             "is loaded", config->synthetic ? "SYNTHETIC RIDE HEIGHT" : "VL53L4CD",
             (unsigned int)(1000U / config->timing_budget_ms), (unsigned int)config->timing_budget_ms,
             (unsigned int)s_config.avg_window, (double)config->offset_mm);
    return ESP_OK;
}

void ride_height_load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    uint32_t bits = 0;
    uint32_t window = 0;
    const bool have_offset = nvs_get_u32(handle, NVS_KEY_OFFSET, &bits) == ESP_OK;
    const bool have_window = nvs_get_u32(handle, NVS_KEY_WINDOW, &window) == ESP_OK;
    nvs_close(handle);
    float offset_mm;
    memcpy(&offset_mm, &bits, sizeof(offset_mm));
    portENTER_CRITICAL(&s_lock);
    if (have_offset && offset_mm >= RIDE_MIN_OFFSET_MM && offset_mm <= RIDE_MAX_OFFSET_MM) {
        s_info.offset_mm = offset_mm;
        s_info.offset_saved = true;
    }
    if (have_window && window >= 1U && window <= RIDE_FILTER_MAX_WINDOW) {
        s_info.avg_window = window;
        s_window_pending = true;
    }
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "ride height settings: offset %+.2f mm (%s), moving average of %u", (double)s_info.offset_mm,
             s_info.offset_saved ? "saved" : "menuconfig default", (unsigned int)s_info.avg_window);
}

esp_err_t ride_height_set(bool set_offset, float offset_mm, bool set_window, uint32_t window)
{
    if ((!set_offset && !set_window) ||
        (set_offset && !(offset_mm >= RIDE_MIN_OFFSET_MM && offset_mm <= RIDE_MAX_OFFSET_MM)) ||
        (set_window && (window < 1U || window > RIDE_FILTER_MAX_WINDOW))) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        if (set_offset) {
            uint32_t bits;
            memcpy(&bits, &offset_mm, sizeof(bits));
            err = nvs_set_u32(handle, NVS_KEY_OFFSET, bits);
        }
        if (err == ESP_OK && set_window) {
            err = nvs_set_u32(handle, NVS_KEY_WINDOW, window);
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    /* Used even if saving failed; it then lasts until the next reboot. */
    portENTER_CRITICAL(&s_lock);
    if (set_offset) {
        s_info.offset_mm = offset_mm;
        s_info.offset_saved = err == ESP_OK;
    }
    if (set_window) {
        s_info.avg_window = window;
        s_window_pending = true;
    }
    portEXIT_CRITICAL(&s_lock);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ride height settings saved: offset %+.2f mm, moving average of %u", (double)s_info.offset_mm,
                 (unsigned int)s_info.avg_window);
    } else {
        ESP_LOGE(TAG, "ride height settings in use but not saved: %s", esp_err_to_name(err));
    }
    return err;
}

/* About 40 mm with a slow 3 mm swell and +/-1 mm noise, one measurement per timing budget. */
static bool synthetic_measurement(uint32_t now_us, vl53l4cd_result_t *result)
{
    const uint32_t period_us = s_config.timing_budget_ms * 1000U;
    if (s_synthetic_started && now_us - s_synthetic_last_us < period_us) {
        return false;
    }
    /* Keep a steady measurement grid unless the ticks fell behind by a whole period. */
    const bool on_grid = s_synthetic_started && now_us - s_synthetic_last_us < 2U * period_us;
    s_synthetic_last_us = on_grid ? s_synthetic_last_us + period_us : now_us;
    s_synthetic_started = true;
    s_synthetic_noise = s_synthetic_noise * 1664525U + 1013904223U;
    const float noise = (float)(s_synthetic_noise >> 24) / 128.0f - 1.0f;
    const float t = (float)now_us * 1e-6f;
    const float distance = 40.0f + 3.0f * sinf(2.0f * (float)M_PI * 0.5f * t) + noise;
    result->range_status = VL53L4CD_STATUS_VALID;
    result->distance_mm = (uint16_t)lroundf(distance);
    result->signal_kcps = 4000;
    result->sigma_q2 = 4;
    return true;
}

void ride_height_poll(uint32_t now_us, ride_height_output_t *out)
{
    if (!s_info.present) {
        *out = (ride_height_output_t){
            .range_status = VL53L4CD_STATUS_NONE,
            .flags = RIDE_FLAG_ABSENT,
            .height_mm = NAN,
        };
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const float offset_mm = s_info.offset_mm;
    const bool window_pending = s_window_pending;
    const uint32_t window = s_info.avg_window;
    s_window_pending = false;
    portEXIT_CRITICAL(&s_lock);
    if (window_pending) {
        ride_filter_set_window(&s_filter, window);
    }
    /* Drop an expired average now, so that it can never look recent again when the 32-bit time wraps. */
    if (s_filter.have_last && now_us - s_filter.last_us > s_max_gap_us) {
        ride_filter_set_window(&s_filter, s_filter.window);
    }

    uint8_t flags = 0;
    bool ready = false;
    vl53l4cd_result_t result = {0};
    esp_err_t err = ESP_OK;
    const int64_t start_us = esp_timer_get_time();
    if (s_config.synthetic) {
        ready = synthetic_measurement(now_us, &result);
    } else {
        err = vl53l4cd_poll(&s_tof, &ready, &result);
    }
    const uint32_t read_us = (uint32_t)(esp_timer_get_time() - start_us);
    if (err != ESP_OK) {
        flags |= RIDE_FLAG_ERROR;
    }
    if (ready) {
        flags |= RIDE_FLAG_NEW;
        s_last = result;
        s_have_measurement = true;
        if (result.range_status == VL53L4CD_STATUS_VALID) {
            ride_filter_add(&s_filter, result.distance_mm, now_us);
        }
    }
    if (s_have_measurement && s_last.range_status == VL53L4CD_STATUS_VALID) {
        flags |= RIDE_FLAG_VALID;
    }
    float mean_mm = 0.0f;
    const bool recent = s_filter.have_last && now_us - s_filter.last_us <= s_max_gap_us;
    *out = (ride_height_output_t){
        .distance_mm = s_have_measurement ? s_last.distance_mm : 0,
        .range_status = s_have_measurement ? s_last.range_status : VL53L4CD_STATUS_NONE,
        .flags = flags,
        .signal_kcps = s_have_measurement ? s_last.signal_kcps : 0,
        .sigma_q2 = s_have_measurement ? s_last.sigma_q2 : 0,
        .height_mm = recent && ride_filter_mean(&s_filter, &mean_mm) ? mean_mm + offset_mm : NAN,
    };

    if (!s_window_started) {
        s_window_started = true;
        s_window_start_us = now_us;
    }
    s_window_count += ready ? 1U : 0U;
    if (read_us > s_window_max_read_us) {
        s_window_max_read_us = read_us;
    }
    const uint32_t window_us = now_us - s_window_start_us;
    portENTER_CRITICAL(&s_lock);
    if (ready) {
        ++s_stats.measurements;
        if (result.range_status != VL53L4CD_STATUS_VALID) {
            ++s_stats.invalid;
        }
    }
    if (err != ESP_OK) {
        ++s_stats.read_errors;
    }
    if (window_us >= STATS_WINDOW_US) {
        s_stats.window_measurements = s_window_count;
        s_stats.window_us = window_us;
        s_stats.window_max_read_us = s_window_max_read_us;
    }
    s_stats.latest = *out;
    s_stats.have_latest = true;
    portEXIT_CRITICAL(&s_lock);
    if (window_us >= STATS_WINDOW_US) {
        s_window_start_us = now_us;
        s_window_count = 0;
        s_window_max_read_us = 0;
    }
}

void ride_height_get_info(ride_height_info_t *info)
{
    portENTER_CRITICAL(&s_lock);
    *info = s_info;
    portEXIT_CRITICAL(&s_lock);
}

void ride_height_get_stats(ride_height_stats_t *stats)
{
    portENTER_CRITICAL(&s_lock);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_lock);
}

void ride_height_log_summary(void)
{
    ride_height_info_t info;
    ride_height_stats_t stats;
    ride_height_get_info(&info);
    ride_height_get_stats(&stats);
    if (!info.present || !stats.have_latest) {
        return;
    }
    const ride_height_output_t *r = &stats.latest;
    const double rate =
        stats.window_us > 0 ? (double)stats.window_measurements * 1e6 / (double)stats.window_us : 0.0;
    ESP_LOGI(TAG, "ride height %.1f mm (distance %u mm, status %u, offset %+.1f mm, average of %u) | %.1f Hz, "
             "max read %u us | invalid %u, read errors %u",
             (double)r->height_mm, (unsigned int)r->distance_mm, (unsigned int)r->range_status,
             (double)info.offset_mm, (unsigned int)info.avg_window, rate, (unsigned int)stats.window_max_read_us,
             (unsigned int)stats.invalid, (unsigned int)stats.read_errors);
}
