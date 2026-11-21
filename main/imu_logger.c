#include "imu_logger.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define MIN_RING_SAMPLES        64U
/* Bytes read per tick at most: bounds the I2C time spent in the sampling task
 * (about 5 ms at 400 kHz).  A larger backlog drains over the next ticks. */
#define MAX_FRAMES_PER_POLL     16U
#define FIFO_READ_CAP           (MAX_FRAMES_PER_POLL * BMI270_FIFO_FRAME_SIZE + 4U)
#define STATS_WINDOW_US         1000000U
/* Time-base anchors kept for the clock-ratio estimate: one per second. */
#define ANCHOR_COUNT            64U
#define ANCHOR_INTERVAL_US      1000000
#define MIN_ANCHOR_SPAN_US      2000000.0
/* Larger disagreement between the predicted and measured read time restarts the time base. */
#define TIME_BASE_RESET_US      3000.0
#define TIME_BASE_GAIN          0.05
/* Consecutive reads disagreeing by exactly one period in the same direction
 * mean the frame grid was anchored one period off; re-anchor after this many. */
#define GRID_EDGE_RESYNC_READS  50

static const char *TAG = "imu_logger";

typedef struct {
    int64_t esp_us;
    uint64_t sensortime;
} anchor_t;

static bmi270_t s_imu;
static imu_logger_config_t s_config;
static imu_logger_info_t s_info;
static uint8_t s_axis[3];
static int8_t s_sign[3];
static uint32_t s_period_ticks;

/* Ring buffer and published state, guarded by s_lock. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_frame_t *s_ring;
static uint32_t s_ring_size; /* power of two */
static uint32_t s_ring_mask;
static uint32_t s_filled;
static uint32_t s_next_sequence;
static imu_logger_stats_t s_stats;
static imu_frame_t s_latest;
static bool s_have_latest;

/* Owned by the sampling task (imu_logger_poll). */
static uint8_t s_fifo_buffer[FIFO_READ_CAP];
static bmi270_frame_t s_frames[MAX_FRAMES_PER_POLL + 1];
static imu_frame_t s_out[MAX_FRAMES_PER_POLL + 1];
static uint32_t s_sequence;
static uint32_t s_pending_lost;        /* lost samples not yet attached to a stored frame */
static int s_grid_edge_streak;         /* signed count of consecutive +/-1 period disagreements */
static bool s_sensortime_valid;
static uint32_t s_last_sensortime24;
static uint64_t s_sensortime;
static bool s_expected_valid;
static uint64_t s_expected_sensortime; /* sensortime of the next frame */
static bool s_after_read_error;
static bool s_map_valid;
static double s_map_esp_us;            /* ESP32 time of s_map_sensortime */
static uint64_t s_map_sensortime;
static double s_tick_us = BMI270_SENSORTIME_US;
static anchor_t s_anchors[ANCHOR_COUNT];
static uint32_t s_anchor_count;
static uint32_t s_anchor_next;
static int64_t s_last_anchor_us;
static uint32_t s_totals_read_errors;
static uint32_t s_totals_skipped;
static uint32_t s_totals_estimated;
static uint32_t s_totals_resyncs;
static uint32_t s_totals_partial;
static uint32_t s_totals_parse_errors;
static uint32_t s_totals_saturated;

typedef struct {
    bool started;
    int64_t start_us;
    uint32_t frames;
    uint32_t polls;
    uint32_t max_frames_per_poll;
    uint32_t max_read_us;
} stats_window_t;
static stats_window_t s_window;

static bool parse_axis(const char *text, uint8_t *axis, int8_t *sign)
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
    if (c < 'X' || c > 'Z') {
        return false;
    }
    *axis = (uint8_t)(c - 'X');
    ++text;
    while (isspace((unsigned char)*text)) ++text;
    return *text == '\0';
}

static esp_err_t configure_axes(const char *const texts[3])
{
    bool used[3] = {false, false, false};
    for (int i = 0; i < 3; ++i) {
        if (!parse_axis(texts[i], &s_axis[i], &s_sign[i]) || used[s_axis[i]]) {
            ESP_LOGE(TAG, "invalid axis mapping \"%s\", \"%s\", \"%s\": use each of X, Y, Z once, e.g. +X -Y -Z",
                     texts[0] ? texts[0] : "", texts[1] ? texts[1] : "", texts[2] ? texts[2] : "");
            return ESP_ERR_INVALID_ARG;
        }
        used[s_axis[i]] = true;
        s_info.body_axes[i][0] = s_sign[i] < 0 ? '-' : '+';
        s_info.body_axes[i][1] = (char)('X' + s_axis[i]);
        s_info.body_axes[i][2] = '\0';
    }
    /* Determinant of the signed permutation: even permutations are rotations of (X, Y, Z). */
    const bool even = (s_axis[0] + 1) % 3 == s_axis[1];
    const int determinant = (even ? 1 : -1) * s_sign[0] * s_sign[1] * s_sign[2];
    s_info.axes_right_handed = determinant > 0;
    if (!s_info.axes_right_handed) {
        ESP_LOGW(TAG, "axis mapping %s %s %s is a mirror image; no mounting can produce it - check the signs",
                 s_info.body_axes[0], s_info.body_axes[1], s_info.body_axes[2]);
    }
    return ESP_OK;
}

static esp_err_t allocate_ring(size_t requested)
{
    uint32_t size = MIN_RING_SAMPLES;
    while (size < requested && size < (1U << 16)) {
        size <<= 1;
    }
    s_ring = heap_caps_calloc(size, sizeof(imu_frame_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (s_ring == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_ring_size = size;
    s_ring_mask = size - 1;
    s_info.ring_samples = size;
    return ESP_OK;
}

esp_err_t imu_logger_init(const imu_logger_config_t *config)
{
    if (config == NULL || s_ring != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_config = *config;
    memset(&s_info, 0, sizeof(s_info));
    esp_err_t err = configure_axes(config->body_axes);
    if (err != ESP_OK) {
        return err;
    }

    const bmi270_config_t *bmi = &config->bmi270;
    s_info.synthetic = config->synthetic;
    s_info.address = bmi->address;
    s_info.odr_hz = bmi270_odr_hz(bmi->odr);
    s_info.acc_range_g = 2U << bmi->acc_range;
    s_info.gyr_range_dps = 2000U >> bmi->gyr_range;
    s_info.acc_lsb_per_g = bmi270_acc_lsb_per_g(bmi->acc_range);
    s_info.gyr_lsb_per_dps = bmi270_gyr_lsb_per_dps(bmi->gyr_range);
    s_period_ticks = bmi270_odr_period_ticks(bmi->odr);

    if (!config->synthetic) {
        err = bmi270_init(&s_imu, bmi);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "BMI270 unavailable (%s); continuing with the PAW3395 only", esp_err_to_name(err));
            return err;
        }
        s_info.chip_id = s_imu.chip_id;
    }

    err = allocate_ring(config->ring_samples);
    if (err != ESP_OK) {
        return err;
    }
    s_info.present = true;
    ESP_LOGI(TAG, "%s: body X=%s Y=%s Z=%s (vehicle frame: X forward, Y right, Z down); ring %u frames",
             config->synthetic ? "SYNTHETIC IMU DATA" : "BMI270",
             s_info.body_axes[0], s_info.body_axes[1], s_info.body_axes[2], (unsigned int)s_ring_size);
    return ESP_OK;
}

bool imu_logger_present(void)
{
    return s_info.present;
}

static uint64_t unwrap_sensortime(uint32_t value24)
{
    if (!s_sensortime_valid) {
        s_sensortime_valid = true;
        s_sensortime = value24;
    } else {
        s_sensortime += (value24 - s_last_sensortime24) & BMI270_SENSORTIME_MASK;
    }
    s_last_sensortime24 = value24;
    return s_sensortime;
}

static void update_time_base(int64_t measured_us, uint64_t sensortime)
{
    if (!s_map_valid) {
        s_map_valid = true;
        s_map_esp_us = (double)measured_us;
    } else {
        const double predicted = s_map_esp_us + (double)(int64_t)(sensortime - s_map_sensortime) * s_tick_us;
        const double residual = (double)measured_us - predicted;
        if (fabs(residual) > TIME_BASE_RESET_US) {
            s_map_esp_us = (double)measured_us;
            ++s_totals_resyncs;
        } else {
            /* The read time jitters by tens of microseconds; follow it slowly. */
            s_map_esp_us = predicted + TIME_BASE_GAIN * residual;
        }
    }
    s_map_sensortime = sensortime;

    if (s_anchor_count == 0 || measured_us - s_last_anchor_us >= ANCHOR_INTERVAL_US) {
        s_anchors[s_anchor_next] = (anchor_t){.esp_us = measured_us, .sensortime = sensortime};
        s_anchor_next = (s_anchor_next + 1) % ANCHOR_COUNT;
        if (s_anchor_count < ANCHOR_COUNT) ++s_anchor_count;
        s_last_anchor_us = measured_us;
        const anchor_t *oldest = &s_anchors[s_anchor_count < ANCHOR_COUNT ? 0 : s_anchor_next];
        const double span_us = (double)(measured_us - oldest->esp_us);
        if (span_us >= MIN_ANCHOR_SPAN_US && sensortime > oldest->sensortime) {
            const double ratio = span_us / (double)(sensortime - oldest->sensortime);
            /* Ignore implausible values (more than 5 % from nominal). */
            if (fabs(ratio / BMI270_SENSORTIME_US - 1.0) < 0.05) {
                s_tick_us = ratio;
            }
        }
    }
}

static int64_t sensortime_to_esp_us(uint64_t sensortime)
{
    return (int64_t)llround(s_map_esp_us + (double)(int64_t)(sensortime - s_map_sensortime) * s_tick_us);
}

static bool saturated(const int16_t v[3])
{
    for (int i = 0; i < 3; ++i) {
        if (v[i] == INT16_MAX || v[i] == INT16_MIN) return true;
    }
    return false;
}

static void publish_window(int64_t end_us)
{
    s_stats.window_frames = s_window.frames;
    s_stats.window_us = (uint32_t)(end_us - s_window.start_us);
    s_stats.window_polls = s_window.polls;
    s_stats.window_max_frames_per_poll = s_window.max_frames_per_poll;
    s_stats.window_max_read_us = s_window.max_read_us;
}

static void account_poll(int64_t start_us, uint32_t frames, uint32_t read_us)
{
    portENTER_CRITICAL(&s_lock);
    if (!s_window.started || start_us - s_window.start_us >= STATS_WINDOW_US) {
        if (s_window.started) {
            publish_window(start_us);
        }
        s_window = (stats_window_t){.started = true, .start_us = start_us};
    }
    s_window.frames += frames;
    ++s_window.polls;
    if (frames > s_window.max_frames_per_poll) s_window.max_frames_per_poll = frames;
    if (read_us > s_window.max_read_us) s_window.max_read_us = read_us;
    s_stats.read_errors = s_totals_read_errors;
    s_stats.skipped_frames = s_totals_skipped;
    s_stats.estimated_frames = s_totals_estimated;
    s_stats.resyncs = s_totals_resyncs;
    s_stats.partial_frames = s_totals_partial;
    s_stats.parse_errors = s_totals_parse_errors;
    s_stats.saturated_frames = s_totals_saturated;
    s_stats.tick_us = (float)s_tick_us;
    portEXIT_CRITICAL(&s_lock);
}

static void store_frames(const imu_frame_t *frames, size_t count)
{
    portENTER_CRITICAL(&s_lock);
    for (size_t i = 0; i < count; ++i) {
        s_ring[frames[i].sequence & s_ring_mask] = frames[i];
        if (s_filled < s_ring_size) ++s_filled;
    }
    if (count > 0) {
        s_next_sequence = frames[count - 1].sequence + 1;
        s_latest = frames[count - 1];
        s_have_latest = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

static size_t poll_synthetic(uint32_t tick_sequence)
{
    const int64_t now = esp_timer_get_time();
    const float t = (float)now * 1e-6f;
    const float two_pi = 6.2831853f;
    const float a = s_info.acc_lsb_per_g;
    const float g = s_info.gyr_lsb_per_dps;
    /* Sensor lying face up: +1 g on the BMI270 Z axis at rest. */
    s_out[0] = (imu_frame_t){
        .sequence = s_sequence++,
        .tick_sequence = tick_sequence,
        .timestamp_us = (uint32_t)now,
        .sensortime = (uint32_t)((double)now / BMI270_SENSORTIME_US),
        .acc = {(int16_t)lroundf(a * 0.15f * sinf(two_pi * t / 6.0f)),
                (int16_t)lroundf(a * 0.30f * sinf(two_pi * t / 2.0f)),
                (int16_t)lroundf(a * (1.0f + 0.02f * sinf(two_pi * t * 7.0f)))},
        .gyr = {(int16_t)lroundf(g * 2.0f * sinf(two_pi * t * 3.0f)),
                (int16_t)lroundf(g * 1.5f * sinf(two_pi * t * 2.0f)),
                (int16_t)lroundf(g * 90.0f * sinf(two_pi * t / 2.0f))},
        .flags = IMU_FRAME_FLAG_SYNTHETIC,
    };
    store_frames(s_out, 1);
    account_poll(now, 1, 0);
    return 1;
}

size_t imu_logger_poll(uint32_t tick_sequence, const imu_frame_t **frames)
{
    if (frames != NULL) {
        *frames = s_out;
    }
    if (!s_info.present) {
        return 0;
    }
    if (s_config.synthetic) {
        return poll_synthetic(tick_sequence);
    }

    const int64_t start = esp_timer_get_time();
    uint16_t length = 0;
    esp_err_t err = bmi270_fifo_length(&s_imu, &length);
    if (err != ESP_OK || length == 0) {
        if (err != ESP_OK) {
            ++s_totals_read_errors;
            s_after_read_error = true;
        }
        account_poll(start, 0, (uint32_t)(esp_timer_get_time() - start));
        return 0;
    }

    size_t to_read = (size_t)length + 4U; /* + the sensortime frame that follows the last frame */
    if (to_read > sizeof(s_fifo_buffer)) {
        to_read = sizeof(s_fifo_buffer);
    }
    err = bmi270_fifo_read(&s_imu, s_fifo_buffer, to_read);
    const int64_t end = esp_timer_get_time();
    if (err != ESP_OK) {
        /* Part of the FIFO may have been consumed; the next sensortime frame shows how much. */
        ++s_totals_read_errors;
        s_after_read_error = true;
        account_poll(start, 0, (uint32_t)(end - start));
        return 0;
    }

    bmi270_fifo_info_t info;
    const size_t count = bmi270_fifo_parse(s_fifo_buffer, to_read, s_frames,
                                           sizeof(s_frames) / sizeof(s_frames[0]), &info);
    s_totals_partial += info.partial;
    if (info.parse_error) {
        ++s_totals_parse_errors;
        s_after_read_error = true;
    }

    const uint64_t period = s_period_ticks;
    /* Skipped frames advance the expected sensortime.  A skip count of 255 means
     * "255 or more": count 255 now and let the next sensortime reconcile the rest. */
    uint32_t lost = info.skipped;
    uint8_t first_flags = info.skipped > 0 ? IMU_FRAME_FLAG_GAP_BEFORE : 0;
    if (info.skipped > 0 && s_expected_valid) {
        s_expected_sensortime += (uint64_t)info.skipped * period;
    }
    if (info.skipped >= 255) {
        s_after_read_error = true;
    }

    bool timed = false;
    uint64_t first_sensortime = 0;
    uint8_t time_flags = 0;
    if (info.has_sensortime) {
        const uint64_t now_ticks = unwrap_sensortime(info.sensortime);
        /* The sensortime frame is copied when the last byte of the last frame is read;
         * that is the end of this transaction minus the 4 bytes of the frame itself. */
        const int64_t tail_us = (int64_t)(38U * 1000000U / s_imu.config.scl_hz);
        update_time_base(end - tail_us, now_ticks);
        if (count > 0) {
            /* Data updates on the sensortime grid (datasheet 4.6.15), so the newest
             * frame belongs to the last grid point at or before the read. */
            const uint64_t newest = now_ticks - now_ticks % period;
            const uint64_t by_time = newest - (uint64_t)(count - 1) * period;
            first_sensortime = by_time;
            if (s_expected_valid) {
                const int64_t diff = (int64_t)(by_time - s_expected_sensortime);
                const bool grid_edge = diff == (int64_t)period || diff == -(int64_t)period;
                if (grid_edge && !s_after_read_error) {
                    const int step = diff > 0 ? 1 : -1;
                    s_grid_edge_streak = s_grid_edge_streak * step > 0 ? s_grid_edge_streak + step : step;
                }
                if (diff == 0) {
                    s_grid_edge_streak = 0;
                } else if (grid_edge && !s_after_read_error &&
                           abs(s_grid_edge_streak) < GRID_EDGE_RESYNC_READS) {
                    first_sensortime = s_expected_sensortime; /* read landed on a grid edge */
                } else {
                    ++s_totals_resyncs;
                    s_grid_edge_streak = 0;
                    /* The frame grid moves, so the time stamps are discontinuous here. */
                    first_flags |= IMU_FRAME_FLAG_GAP_BEFORE;
                    if ((!grid_edge || s_after_read_error) && diff > 0 && diff % (int64_t)period == 0) {
                        lost += (uint32_t)(diff / (int64_t)period);
                    }
                }
            }
            timed = true;
            s_after_read_error = false;
        }
    } else if (count > 0 && s_expected_valid) {
        /* No sensortime in this read (more frames are waiting): continue the grid.  After an
         * error the expected position is a lower bound, so these time stamps may be early;
         * the next sensortime reconciles the difference and marks the gap. */
        first_sensortime = s_expected_sensortime;
        time_flags = IMU_FRAME_FLAG_TIME_ESTIMATED;
        s_totals_estimated += (uint32_t)count;
        timed = true;
    }

    s_totals_skipped += lost;
    s_pending_lost += lost;
    for (size_t i = 0; i < count; ++i) {
        imu_frame_t *frame = &s_out[i];
        memcpy(frame->acc, s_frames[i].acc, sizeof(frame->acc));
        memcpy(frame->gyr, s_frames[i].gyr, sizeof(frame->gyr));
        frame->sequence = s_sequence++;
        frame->tick_sequence = tick_sequence;
        frame->flags = time_flags;
        frame->lost_before = (uint16_t)(s_pending_lost > UINT16_MAX ? UINT16_MAX : s_pending_lost);
        s_pending_lost = 0;
        if (i == 0) frame->flags |= first_flags;
        if (s_frames[i].flags & BMI270_FRAME_FLAG_AFTER_SKIP) frame->flags |= IMU_FRAME_FLAG_GAP_BEFORE;
        if (s_frames[i].flags & BMI270_FRAME_FLAG_CONFIG_CHANGE) frame->flags |= IMU_FRAME_FLAG_CONFIG_CHANGE;
        if (saturated(frame->acc)) frame->flags |= IMU_FRAME_FLAG_ACC_SATURATED;
        if (saturated(frame->gyr)) frame->flags |= IMU_FRAME_FLAG_GYR_SATURATED;
        if (frame->flags & (IMU_FRAME_FLAG_ACC_SATURATED | IMU_FRAME_FLAG_GYR_SATURATED)) ++s_totals_saturated;

        if (timed && s_map_valid) {
            const uint64_t st = first_sensortime + (uint64_t)i * period;
            frame->sensortime = (uint32_t)st;
            frame->timestamp_us = (uint32_t)sensortime_to_esp_us(st);
        } else {
            /* No time base yet: spread the frames back from the read time. */
            const double back_us = (double)(count - 1 - i) * (double)period * s_tick_us;
            frame->sensortime = 0;
            frame->timestamp_us = (uint32_t)(end - (int64_t)back_us);
            frame->flags |= IMU_FRAME_FLAG_NO_TIME_BASE;
        }
    }
    if (timed && count > 0) {
        s_expected_sensortime = first_sensortime + (uint64_t)count * period;
        s_expected_valid = true;
    }

    store_frames(s_out, count);
    account_poll(start, (uint32_t)count, (uint32_t)(end - start));
    return count;
}

size_t imu_logger_read(uint32_t *cursor, imu_frame_t *frames, size_t max_frames, uint32_t *lost)
{
    if (lost != NULL) {
        *lost = 0;
    }
    if (cursor == NULL || frames == NULL || max_frames == 0 || s_ring == NULL) {
        return 0;
    }

    uint32_t skipped = 0;
    uint32_t position = *cursor;
    size_t count;

    portENTER_CRITICAL(&s_lock);
    const uint32_t next = s_next_sequence;
    const uint32_t oldest = next - s_filled;
    if ((int32_t)(next - position) < 0) {
        position = next;
    } else if ((int32_t)(position - oldest) < 0) {
        skipped = oldest - position;
        position = oldest;
    }
    const uint32_t available = next - position;
    count = available < max_frames ? available : max_frames;
    for (size_t i = 0; i < count; ++i) {
        frames[i] = s_ring[(position + i) & s_ring_mask];
    }
    portEXIT_CRITICAL(&s_lock);

    *cursor = position + (uint32_t)count;
    if (lost != NULL) {
        *lost = skipped;
    }
    return count;
}

uint32_t imu_logger_next_sequence(void)
{
    portENTER_CRITICAL(&s_lock);
    const uint32_t next = s_next_sequence;
    portEXIT_CRITICAL(&s_lock);
    return next;
}

void imu_logger_get_stats(imu_logger_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    *stats = s_stats;
    stats->next_sequence = s_next_sequence;
    portEXIT_CRITICAL(&s_lock);
}

void imu_logger_get_info(imu_logger_info_t *info)
{
    if (info != NULL) {
        *info = s_info;
    }
}

void imu_logger_to_body(const imu_frame_t *frame, float acc_g[3], float gyr_dps[3])
{
    for (int i = 0; i < 3; ++i) {
        acc_g[i] = (float)s_sign[i] * (float)frame->acc[s_axis[i]] / s_info.acc_lsb_per_g;
        gyr_dps[i] = (float)s_sign[i] * (float)frame->gyr[s_axis[i]] / s_info.gyr_lsb_per_dps;
    }
}

void imu_logger_log_summary(void)
{
    if (!s_info.present) {
        return;
    }
    imu_frame_t latest;
    imu_logger_stats_t stats;
    bool have_latest;
    portENTER_CRITICAL(&s_lock);
    latest = s_latest;
    have_latest = s_have_latest;
    stats = s_stats;
    portEXIT_CRITICAL(&s_lock);
    if (!have_latest) {
        ESP_LOGW(TAG, "no IMU frame received yet (read errors %u)", (unsigned int)stats.read_errors);
        return;
    }
    float acc[3];
    float gyr[3];
    imu_logger_to_body(&latest, acc, gyr);
    const float rate = stats.window_us > 0 ? (float)stats.window_frames * 1e6f / (float)stats.window_us : 0.0f;
    ESP_LOGI(TAG, "%.1f Hz | acc[g] X=%+.3f Y=%+.3f Z=%+.3f | gyro[dps] X=%+.2f Y=%+.2f Z=%+.2f | "
             "max %u frames/tick, read max %u us | errors %u, lost %u, saturated %u",
             (double)rate, (double)acc[0], (double)acc[1], (double)acc[2],
             (double)gyr[0], (double)gyr[1], (double)gyr[2],
             (unsigned int)stats.window_max_frames_per_poll, (unsigned int)stats.window_max_read_us,
             (unsigned int)stats.read_errors, (unsigned int)stats.skipped_frames,
             (unsigned int)stats.saturated_frames);
}
