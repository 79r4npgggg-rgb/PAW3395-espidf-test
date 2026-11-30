#include "spur_speed.h"

#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

#include "rpm_meter.h"

#define NVS_NAMESPACE "paw3395_aux"
#define NVS_KEY_PPR   "hall_ppr"
#define NVS_KEY_RATIO "gear_ratio"
/* Pulse times kept between two ticks (power of two): 16 per 10 ms = 96000 rpm with one magnet. */
#define EDGE_RING 16U
/* Synthetic spur speed: 0 -> 3000 rpm -> 0 every 20 s. */
#define SYNTHETIC_PEAK_RPM 3000.0
#define SYNTHETIC_CYCLE_S  20.0

static const char *TAG = "spur";

static portMUX_TYPE s_isr_lock = portMUX_INITIALIZER_UNLOCKED;
/* Written by the GPIO interrupt (or the synthetic generator); guarded by s_isr_lock. */
static int64_t s_edges[EDGE_RING];
static uint32_t s_edge_count;
static uint32_t s_glitches;
static bool s_have_edge;
static int64_t s_last_edge_us;
static int64_t s_min_interval_us;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
/* Guarded by s_lock. */
static spur_speed_info_t s_info;
static spur_speed_stats_t s_stats;
static bool s_ppr_pending;

/* Owned by the sampling task after init. */
static spur_speed_config_t s_config;
static rpm_meter_t s_meter;
static uint32_t s_seen;
static bool s_synthetic_started;
static int64_t s_synthetic_last_us;
static double s_synthetic_phase;

static bool valid_ratio(float ratio)
{
    return ratio >= SPUR_MIN_RATIO && ratio <= SPUR_MAX_RATIO;
}

static bool valid_ppr(uint32_t ppr)
{
    return ppr >= 1U && ppr <= SPUR_MAX_PULSES_PER_REV;
}

/* Call with s_isr_lock held.  In IRAM like the interrupt, so that pulses keep their times while
 * the flash cache is off (NVS writes of the settings). */
static void IRAM_ATTR record_edge(int64_t now_us)
{
    if (s_have_edge && now_us - s_last_edge_us < s_min_interval_us) {
        ++s_glitches;
        return;
    }
    s_edges[s_edge_count & (EDGE_RING - 1U)] = now_us;
    ++s_edge_count;
    s_have_edge = true;
    s_last_edge_us = now_us;
}

static void IRAM_ATTR hall_isr(void *arg)
{
    (void)arg;
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_isr_lock);
    record_edge(now_us);
    portEXIT_CRITICAL_ISR(&s_isr_lock);
}

esp_err_t spur_speed_init(const spur_speed_config_t *config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_config = *config;
    if (!valid_ppr(s_config.pulses_per_rev)) {
        s_config.pulses_per_rev = 1;
    }
    if (!valid_ratio(s_config.gear_ratio)) {
        ESP_LOGW(TAG, "menuconfig gear ratio out of range (%.3f): using 1.0", (double)s_config.gear_ratio);
        s_config.gear_ratio = 1.0f;
    }
    memset(&s_info, 0, sizeof(s_info));
    s_info.enabled = config->enabled;
    s_info.synthetic = config->synthetic;
    s_info.gpio = config->gpio;
    s_info.pulses_per_rev = s_config.pulses_per_rev;
    s_info.gear_ratio = s_config.gear_ratio;
    s_info.default_pulses_per_rev = s_config.pulses_per_rev;
    s_info.default_gear_ratio = s_config.gear_ratio;
    s_info.timeout_ms = config->timeout_ms;
    s_info.min_interval_us = config->min_interval_us;
    const rpm_meter_config_t meter_config = {
        .pulses_per_rev = s_config.pulses_per_rev,
        .timeout_us = config->timeout_ms * 1000U,
    };
    rpm_meter_init(&s_meter, &meter_config);
    s_min_interval_us = config->min_interval_us;
    if (!config->enabled) {
        ESP_LOGI(TAG, "spur gear speed (DRV5033) disabled in menuconfig");
        return ESP_OK;
    }
    if (!config->synthetic) {
        if (!GPIO_IS_VALID_GPIO(config->gpio)) {
            ESP_LOGE(TAG, "GPIO%d cannot be an input: spur gear speed unavailable", config->gpio);
            return ESP_ERR_INVALID_ARG;
        }
        const gpio_config_t io_config = {
            .pin_bit_mask = 1ULL << config->gpio,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = config->pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_NEGEDGE,
        };
        esp_err_t err = gpio_config(&io_config);
        if (err == ESP_OK) {
            err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
            if (err == ESP_ERR_INVALID_STATE) { /* already installed */
                err = ESP_OK;
            }
        }
        if (err == ESP_OK) {
            err = gpio_isr_handler_add(config->gpio, hall_isr, NULL);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "hall input on GPIO%d failed (%s): spur gear speed unavailable", config->gpio,
                     esp_err_to_name(err));
            gpio_reset_pin(config->gpio);
            return err;
        }
    }
    s_info.present = true;
    ESP_LOGI(TAG, "%s: %u pulse(s) per spur revolution, primary ratio %.3f until saved ones are loaded; "
             "stopped after %u ms without a pulse",
             config->synthetic ? "SYNTHETIC SPUR PULSES" : "DRV5033 hall switch", (unsigned int)s_config.pulses_per_rev,
             (double)s_config.gear_ratio, (unsigned int)config->timeout_ms);
    if (!config->synthetic) {
        ESP_LOGI(TAG, "DRV5033 output on GPIO%d (falling edge = magnet arrives)", config->gpio);
    }
    return ESP_OK;
}

void spur_speed_load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    uint32_t ppr = 0;
    uint32_t bits = 0;
    const bool have_ppr = nvs_get_u32(handle, NVS_KEY_PPR, &ppr) == ESP_OK && valid_ppr(ppr);
    bool have_ratio = nvs_get_u32(handle, NVS_KEY_RATIO, &bits) == ESP_OK;
    nvs_close(handle);
    float ratio;
    memcpy(&ratio, &bits, sizeof(ratio));
    have_ratio = have_ratio && valid_ratio(ratio);
    portENTER_CRITICAL(&s_lock);
    if (have_ppr) {
        s_info.pulses_per_rev = ppr;
        s_ppr_pending = true;
    }
    if (have_ratio) {
        s_info.gear_ratio = ratio;
    }
    s_info.settings_saved = have_ppr || have_ratio;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "spur gear settings: %u pulse(s) per revolution, primary ratio %.3f (%s)",
             (unsigned int)s_info.pulses_per_rev, (double)s_info.gear_ratio,
             s_info.settings_saved ? "saved" : "menuconfig default");
}

esp_err_t spur_speed_set(bool set_pulses_per_rev, uint32_t pulses_per_rev, bool set_ratio, float gear_ratio)
{
    if ((!set_pulses_per_rev && !set_ratio) || (set_pulses_per_rev && !valid_ppr(pulses_per_rev)) ||
        (set_ratio && !valid_ratio(gear_ratio))) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        if (set_pulses_per_rev) {
            err = nvs_set_u32(handle, NVS_KEY_PPR, pulses_per_rev);
        }
        if (err == ESP_OK && set_ratio) {
            uint32_t bits;
            memcpy(&bits, &gear_ratio, sizeof(bits));
            err = nvs_set_u32(handle, NVS_KEY_RATIO, bits);
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    /* Used even if saving failed; it then lasts until the next reboot. */
    portENTER_CRITICAL(&s_lock);
    if (set_pulses_per_rev) {
        s_info.pulses_per_rev = pulses_per_rev;
        s_ppr_pending = true;
    }
    if (set_ratio) {
        s_info.gear_ratio = gear_ratio;
    }
    s_info.settings_saved = err == ESP_OK;
    portEXIT_CRITICAL(&s_lock);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "spur gear settings saved: %u pulse(s) per revolution, primary ratio %.3f",
                 (unsigned int)s_info.pulses_per_rev, (double)s_info.gear_ratio);
    } else {
        ESP_LOGE(TAG, "spur gear settings in use but not saved: %s", esp_err_to_name(err));
    }
    return err;
}

/* Pulses of a gear that speeds up to SYNTHETIC_PEAK_RPM and slows down again. */
static void synthetic_edges(int64_t now_us)
{
    if (!s_synthetic_started) {
        s_synthetic_started = true;
        s_synthetic_last_us = now_us;
        return;
    }
    const double t = (double)now_us * 1e-6;
    const double rpm = SYNTHETIC_PEAK_RPM / 2.0 * (1.0 - cos(2.0 * M_PI * t / SYNTHETIC_CYCLE_S));
    const int64_t span_us = now_us - s_synthetic_last_us;
    const double step = rpm / 60.0 * (double)s_meter.config.pulses_per_rev * (double)span_us * 1e-6;
    const double next_phase = s_synthetic_phase + step;
    portENTER_CRITICAL(&s_isr_lock);
    for (double edge = floor(s_synthetic_phase) + 1.0; step > 0.0 && edge <= next_phase; edge += 1.0) {
        const double fraction = (edge - s_synthetic_phase) / step;
        record_edge(s_synthetic_last_us + (int64_t)(fraction * (double)span_us));
    }
    portEXIT_CRITICAL(&s_isr_lock);
    s_synthetic_phase = next_phase - floor(next_phase);
    s_synthetic_last_us = now_us;
}

void spur_speed_update(spur_speed_output_t *out)
{
    if (!s_info.present) {
        *out = (spur_speed_output_t){.flags = SPUR_FLAG_ABSENT};
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const float ratio = s_info.gear_ratio;
    const bool ppr_pending = s_ppr_pending;
    const uint32_t ppr = s_info.pulses_per_rev;
    s_ppr_pending = false;
    portEXIT_CRITICAL(&s_lock);
    if (ppr_pending) {
        rpm_meter_set_pulses_per_rev(&s_meter, ppr);
    }
    if (s_config.synthetic) {
        synthetic_edges(esp_timer_get_time());
    }

    int64_t edges[EDGE_RING];
    portENTER_CRITICAL(&s_isr_lock);
    const uint32_t total = s_edge_count;
    const uint32_t glitches = s_glitches;
    const uint32_t count = total - s_seen;
    const size_t stored = count < EDGE_RING ? count : EDGE_RING;
    for (size_t k = 0; k < stored; ++k) {
        edges[k] = s_edges[(total - (uint32_t)stored + (uint32_t)k) & (EDGE_RING - 1U)];
    }
    portEXIT_CRITICAL(&s_isr_lock);
    s_seen = total;
    /* After the snapshot, so that no edge in it is later than now. */
    const int64_t now_us = esp_timer_get_time();

    rpm_meter_output_t meter;
    rpm_meter_update(&s_meter, edges, stored, count, now_us, &meter);
    *out = (spur_speed_output_t){
        .pulses = total,
        .spur_rpm = meter.rpm,
        .motor_rpm = meter.rpm * ratio,
        .flags = (uint8_t)((count > 0 ? SPUR_FLAG_PULSE : 0) | (meter.stopped ? SPUR_FLAG_STOPPED : 0)),
    };

    portENTER_CRITICAL(&s_lock);
    s_stats.pulses = total;
    s_stats.glitches = glitches;
    if (count > EDGE_RING) {
        ++s_stats.overflows;
    }
    s_stats.latest = *out;
    s_stats.have_latest = true;
    portEXIT_CRITICAL(&s_lock);
}

void spur_speed_get_info(spur_speed_info_t *info)
{
    portENTER_CRITICAL(&s_lock);
    *info = s_info;
    portEXIT_CRITICAL(&s_lock);
}

void spur_speed_get_stats(spur_speed_stats_t *stats)
{
    portENTER_CRITICAL(&s_lock);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_lock);
}

void spur_speed_log_summary(void)
{
    spur_speed_info_t info;
    spur_speed_stats_t stats;
    spur_speed_get_info(&info);
    spur_speed_get_stats(&stats);
    if (!info.present || !stats.have_latest) {
        return;
    }
    ESP_LOGI(TAG, "spur %.0f rpm, motor %.0f rpm (ratio %.3f, %u pulse(s)/rev)%s | pulses %u, ignored %u, "
             "overflows %u",
             (double)stats.latest.spur_rpm, (double)stats.latest.motor_rpm, (double)info.gear_ratio,
             (unsigned int)info.pulses_per_rev, (stats.latest.flags & SPUR_FLAG_STOPPED) ? " stopped" : "",
             (unsigned int)stats.pulses, (unsigned int)stats.glitches, (unsigned int)stats.overflows);
}
