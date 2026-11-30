#include "motion_webserver.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "imu_logger.h"
#include "motion_logger.h"
#include "motion_protocol.h"
#include "motion_wifi.h"
#include "nav_logger.h"
#include "ride_height.h"
#include "spur_speed.h"

#if (CONFIG_PAW3395_TEST_PHASE_WIFI_MONITOR || CONFIG_PAW3395_TEST_PHASE_IMU_MONITOR) && !CONFIG_HTTPD_WS_SUPPORT
#error "Phases 5 and 6 need CONFIG_HTTPD_WS_SUPPORT (selected automatically by their menu entries)"
#endif

/* All sources compile in every phase; WebSocket support is enabled only by phases 5 and 6. */
#if CONFIG_HTTPD_WS_SUPPORT

#define SENDER_TASK_PRIORITY 5
#define SENDER_TASK_STACK    6144
/* Phase 6 formats larger hello/status messages (IMU, yaw and chassis sensor fields) on this stack. */
#define SENDER_TASK_STACK_IMU 9216
#define STATUS_INTERVAL_US   1000000
/* Packets sent back-to-back per wake-up while catching up after a stall. */
#define MAX_PACKETS_PER_WAKE 8

static const char *TAG = "motion_web";

/* Web files, gzip-compressed and embedded by main/CMakeLists.txt; sent with Content-Encoding: gzip. */
extern const uint8_t index_html_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_gz_end");
extern const uint8_t style_css_start[] asm("_binary_style_css_gz_start");
extern const uint8_t style_css_end[] asm("_binary_style_css_gz_end");
extern const uint8_t app_js_start[] asm("_binary_app_js_gz_start");
extern const uint8_t app_js_end[] asm("_binary_app_js_gz_end");

typedef struct {
    const uint8_t *start;
    const uint8_t *end;
    const char *content_type;
} static_file_t;

static const static_file_t k_index_file = {index_html_start, index_html_end, "text/html; charset=utf-8"};
static const static_file_t k_style_file = {style_css_start, style_css_end, "text/css; charset=utf-8"};
static const static_file_t k_app_file = {app_js_start, app_js_end, "text/javascript; charset=utf-8"};

typedef enum {
    STREAM_REQUEST_NONE,
    STREAM_REQUEST_LIVE,
    STREAM_REQUEST_FROM,
} stream_request_t;

/* The single WebSocket client.  A new connection replaces the previous one. */
typedef struct {
    int fd;
    uint32_t generation;
    stream_request_t request;
    uint32_t request_from;
    bool request_imu_from_valid;
    uint32_t request_imu_from;
    bool request_nav_from_valid;
    uint32_t request_nav_from;
} ws_client_t;

static httpd_handle_t s_server;
static motion_webserver_config_t s_config;
/* Changes on every boot so the browser can tell that sequence numbers restarted. */
static uint32_t s_boot_id;
static portMUX_TYPE s_client_lock = portMUX_INITIALIZER_UNLOCKED;
static ws_client_t s_client = {.fd = -1};
/* SSID as a JSON string body: up to 32 bytes, each at most 6 characters escaped. */
static char s_ssid_json[32 * 6 + 1];

static void json_escape(const char *in, char *out, size_t capacity)
{
    size_t n = 0;
    for (; *in != '\0' && n + 7 < capacity; ++in) {
        const unsigned char c = (unsigned char)*in;
        if (c == '"' || c == '\\') {
            out[n++] = '\\';
            out[n++] = (char)c;
        } else if (c < 0x20) {
            n += (size_t)snprintf(out + n, capacity - n, "\\u%04x", (unsigned int)c);
        } else {
            out[n++] = (char)c;
        }
    }
    out[n] = '\0';
}

static esp_err_t static_file_handler(httpd_req_t *request)
{
    const static_file_t *file = request->user_ctx;
    httpd_resp_set_type(request, file->content_type);
    httpd_resp_set_hdr(request, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, (const char *)file->start, file->end - file->start);
}

/* The IMU code is linked only into phase 6; other phases keep protocol v1 without it.
 * A macro (not a function) so that the constant-false branches fold away at any -O level. */
#if CONFIG_PAW3395_TEST_PHASE_IMU_MONITOR
#define IMU_BUILD 1
#else
#define IMU_BUILD 0
#endif
#define imu_enabled() (IMU_BUILD && s_config.imu)

static int protocol_version(void)
{
    return imu_enabled() ? MOTION_PROTOCOL_VERSION_IMU : MOTION_PROTOCOL_VERSION;
}

static const char *firmware_name(void)
{
    return imu_enabled() ? "paw3395-imu-monitor" : "paw3395-wifi-monitor";
}

static esp_err_t info_handler(httpd_req_t *request)
{
    int stations = 0;
    int rssi = 0;
    motion_wifi_get_link(&stations, &rssi);

    char body[512];
    const int length = snprintf(
        body, sizeof(body),
        "{\"firmware\":\"%s\",\"protocol\":%d,\"boot_id\":\"%08" PRIx32 "\","
        "\"uptime_ms\":%" PRIu64 ",\"ssid\":\"%s\",\"ip\":\"%s\",\"stations\":%d,\"rssi_dbm\":%d,"
        "\"period_us\":%" PRIu32 ",\"synthetic\":%s}",
        firmware_name(), protocol_version(), s_boot_id, (uint64_t)esp_timer_get_time() / 1000U,
        s_ssid_json, motion_wifi_ip(), stations, rssi,
        s_config.sample_period_ms * 1000U, s_config.synthetic ? "true" : "false");
    if (length < 0 || length >= (int)sizeof(body)) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "info too long");
    }
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, body, length);
}

static esp_err_t no_content_handler(httpd_req_t *request)
{
    httpd_resp_set_status(request, "204 No Content");
    return httpd_resp_send(request, NULL, 0);
}

/* Value of "<key>":<unsigned> in a command, if present. */
static bool parse_u32_field(const char *text, const char *key, uint32_t *value)
{
    const char *field = strstr(text, key);
    if (field == NULL) {
        return false;
    }
    const char *digits = field + strlen(key);
    char *end = NULL;
    const unsigned long parsed = strtoul(digits, &end, 10);
    if (end == digits) {
        return false;
    }
    *value = (uint32_t)parsed;
    return true;
}

typedef enum {
    FIELD_ABSENT,
    FIELD_INVALID, /* present, but not a number (null, a string, ...) or not as required */
    FIELD_OK,
} field_state_t;

/* "<key>":<number> in a command.  Parsed as double so that no fraction is rounded away. */
static field_state_t number_field(const char *text, const char *key, double *value)
{
    const char *field = strstr(text, key);
    if (field == NULL) {
        return FIELD_ABSENT;
    }
    const char *digits = field + strlen(key);
    char *end = NULL;
    *value = strtod(digits, &end);
    return end != digits && isfinite(*value) ? FIELD_OK : FIELD_INVALID;
}

/* "<key>":<whole number from min to max>; anything else present is invalid. */
static field_state_t whole_field(const char *text, const char *key, uint32_t min, uint32_t max, uint32_t *value)
{
    double parsed = 0.0;
    field_state_t state = number_field(text, key, &parsed);
    if (state == FIELD_OK && !(parsed >= (double)min && parsed <= (double)max && parsed == floor(parsed))) {
        state = FIELD_INVALID;
    }
    *value = state == FIELD_OK ? (uint32_t)parsed : 0;
    return state;
}

static void handle_command(int fd, const char *text)
{
    bool current;
    portENTER_CRITICAL(&s_client_lock);
    current = s_client.fd == fd;
    portEXIT_CRITICAL(&s_client_lock);
    if (strstr(text, "\"cmd\":\"reset_nav\"") != NULL) {
        if (current && imu_enabled()) {
            nav_logger_request_reset();
            ESP_LOGI(TAG, "yaw/trajectory reset requested by the browser");
        }
        return;
    }
    if (strstr(text, "\"cmd\":\"set_scale\"") != NULL) {
        const char *field = strstr(text, "\"counts_per_m\":");
        if (current && imu_enabled() && field != NULL) {
            const char *digits = field + strlen("\"counts_per_m\":");
            char *end = NULL;
            const float value = strtof(digits, &end);
            if (end == digits || nav_logger_set_counts_per_m(value) == ESP_ERR_INVALID_ARG) {
                ESP_LOGW(TAG, "rejected PAW3395 scale: %s", text);
            }
        }
        return;
    }
    if (strstr(text, "\"cmd\":\"set_ride\"") != NULL) {
        double offset_mm = 0.0;
        uint32_t window = 0;
        const field_state_t offset = number_field(text, "\"offset_mm\":", &offset_mm);
        const field_state_t avg = whole_field(text, "\"avg\":", 1, 64, &window);
        /* A present but invalid field rejects the whole command; the setter checks the ranges. */
        if (current && imu_enabled() &&
            (offset == FIELD_INVALID || avg == FIELD_INVALID ||
             ride_height_set(offset == FIELD_OK, (float)offset_mm, avg == FIELD_OK, window) == ESP_ERR_INVALID_ARG)) {
            ESP_LOGW(TAG, "rejected ride height settings: %s", text);
        }
        return;
    }
    if (strstr(text, "\"cmd\":\"set_gear\"") != NULL) {
        uint32_t ppr = 0;
        double ratio = 0.0;
        const field_state_t pulses = whole_field(text, "\"ppr\":", 1, SPUR_MAX_PULSES_PER_REV, &ppr);
        const field_state_t gear = number_field(text, "\"ratio\":", &ratio);
        if (current && imu_enabled() &&
            (pulses == FIELD_INVALID || gear == FIELD_INVALID ||
             spur_speed_set(pulses == FIELD_OK, ppr, gear == FIELD_OK, (float)ratio) == ESP_ERR_INVALID_ARG)) {
            ESP_LOGW(TAG, "rejected spur gear settings: %s", text);
        }
        return;
    }
    if (strstr(text, "\"cmd\":\"stream\"") == NULL) {
        ESP_LOGW(TAG, "ignored WebSocket command: %s", text);
        return;
    }
    uint32_t from = 0;
    const stream_request_t request =
        parse_u32_field(text, "\"from\":", &from) ? STREAM_REQUEST_FROM : STREAM_REQUEST_LIVE;
    uint32_t imu_from = 0;
    const bool imu_from_valid = parse_u32_field(text, "\"imu_from\":", &imu_from);
    uint32_t nav_from = 0;
    const bool nav_from_valid = parse_u32_field(text, "\"nav_from\":", &nav_from);

    portENTER_CRITICAL(&s_client_lock);
    if (s_client.fd == fd) {
        s_client.request = request;
        s_client.request_from = from;
        s_client.request_imu_from_valid = imu_from_valid;
        s_client.request_imu_from = imu_from;
        s_client.request_nav_from_valid = nav_from_valid;
        s_client.request_nav_from = nav_from;
    }
    portEXIT_CRITICAL(&s_client_lock);
}

static esp_err_t ws_handler(httpd_req_t *request)
{
    const int fd = httpd_req_to_sockfd(request);
    if (request->method == HTTP_GET) {
        /* Handshake completed: this connection becomes the only streaming client. */
        int previous_fd;
        portENTER_CRITICAL(&s_client_lock);
        previous_fd = s_client.fd;
        s_client.fd = fd;
        ++s_client.generation;
        s_client.request = STREAM_REQUEST_NONE;
        portEXIT_CRITICAL(&s_client_lock);
        if (previous_fd >= 0 && previous_fd != fd) {
            /* Still open (its close callback would have cleared s_client.fd). */
            shutdown(previous_fd, SHUT_RDWR);
        }
        const int no_delay = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay));
        ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(request, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    char text[128];
    if (frame.len >= sizeof(text)) {
        ESP_LOGW(TAG, "WebSocket message too long (%u bytes)", (unsigned int)frame.len);
        return ESP_FAIL;
    }
    frame.payload = (uint8_t *)text;
    if (frame.len > 0) {
        err = httpd_ws_recv_frame(request, &frame, sizeof(text) - 1);
        if (err != ESP_OK) {
            return err;
        }
    }
    text[frame.len] = '\0';
    if (frame.type == HTTPD_WS_TYPE_TEXT) {
        handle_command(fd, text);
    }
    return ESP_OK;
}

static void session_closed(httpd_handle_t server, int fd)
{
    (void)server;
    portENTER_CRITICAL(&s_client_lock);
    if (s_client.fd == fd) {
        s_client.fd = -1;
        s_client.request = STREAM_REQUEST_NONE;
    }
    portEXIT_CRITICAL(&s_client_lock);
    close(fd);
}

/* Identifies one WebSocket connection; lwIP reuses fd numbers after a close. */
typedef struct {
    int fd;
    uint32_t generation;
} ws_target_t;

typedef struct {
    ws_target_t target;
    bool close_session;
    httpd_ws_frame_t frame;
    esp_err_t result;
} ws_job_t;

/* One job at a time, issued only by the sender task. */
static ws_job_t s_job;
static SemaphoreHandle_t s_job_done;

/*
 * Runs in the HTTP server task.  The handshake handler and the close callback
 * run there too, so the client cannot be replaced between this check and the
 * send or close: a frame or close meant for an old connection is never applied
 * to a new connection that happens to get the same fd number.
 */
static void ws_job_run(void *arg)
{
    ws_job_t *job = arg;
    portENTER_CRITICAL(&s_client_lock);
    const bool current = s_client.fd == job->target.fd && s_client.generation == job->target.generation;
    portEXIT_CRITICAL(&s_client_lock);

    if (!current || httpd_ws_get_fd_info(s_server, job->target.fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        job->result = ESP_ERR_INVALID_STATE;
    } else if (job->close_session) {
        /* Not httpd_sess_trigger_close(): that queues another callback, which could
         * run after this fd has been reused.  The server cleans up on the EOF. */
        job->result = shutdown(job->target.fd, SHUT_RDWR) == 0 ? ESP_OK : ESP_FAIL;
    } else {
        job->result = httpd_ws_send_frame_async(s_server, job->target.fd, &job->frame);
        if (job->result == ESP_OK) {
            /* The browser rarely sends on this socket; keep LRU purge from picking it. */
            httpd_sess_update_lru_counter(s_server, job->target.fd);
        }
    }
    xSemaphoreGive(s_job_done);
}

static esp_err_t run_ws_job(const ws_target_t *target, bool close_session, httpd_ws_type_t type,
                            const void *data, size_t length)
{
    s_job = (ws_job_t){
        .target = *target,
        .close_session = close_session,
        .frame = {.type = type, .payload = (uint8_t *)data, .len = length},
        .result = ESP_FAIL,
    };
    const esp_err_t err = httpd_queue_work(s_server, ws_job_run, &s_job);
    if (err != ESP_OK) {
        return err;
    }
    xSemaphoreTake(s_job_done, portMAX_DELAY);
    return s_job.result;
}

static esp_err_t send_ws(const ws_target_t *target, httpd_ws_type_t type, const void *data, size_t length)
{
    return run_ws_job(target, false, type, data, length);
}

static void format_imu_hello(char *out, size_t capacity)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    imu_logger_info_t info;
    imu_logger_get_info(&info);
    snprintf(out, capacity,
             ",\"imu\":{\"present\":%s,\"synthetic\":%s,\"chip_id\":%u,\"address\":%u,\"odr_hz\":%" PRIu32 ","
             "\"acc_range_g\":%" PRIu32 ",\"gyr_range_dps\":%" PRIu32 ",\"acc_lsb_per_g\":%.1f,"
             "\"gyr_lsb_per_dps\":%.1f,\"body_axes\":[\"%s\",\"%s\",\"%s\"],\"right_handed\":%s,"
             "\"ring_samples\":%" PRIu32 ",\"next_seq\":%" PRIu32 "}",
             info.present ? "true" : "false", info.synthetic ? "true" : "false",
             (unsigned int)info.chip_id, (unsigned int)info.address, info.odr_hz, info.acc_range_g,
             info.gyr_range_dps, (double)info.acc_lsb_per_g, (double)info.gyr_lsb_per_dps,
             info.body_axes[0], info.body_axes[1], info.body_axes[2],
             info.axes_right_handed ? "true" : "false", info.ring_samples, imu_logger_next_sequence());
}

static void format_nav_hello(char *out, size_t capacity)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    yaw_config_t c;
    traj_config_t t;
    nav_logger_get_config(&c, &t);
    nav_logger_stats_t stats;
    nav_logger_get_stats(&stats);
    snprintf(out, capacity,
             ",\"nav\":{\"record_size\":%d,\"ring_samples\":%" PRIu32 ",\"next_seq\":%" PRIu32 ","
             "\"still_gyro_dps\":%.3f,\"still_acc_g\":%.3f,\"still_paw_counts\":%d,\"still_min_squal\":%d,"
             "\"still_hold_ms\":%" PRIu32 ",\"still_correction\":%s,\"bias_tau_ms\":%" PRIu32 ","
             "\"tilt_tau_ms\":%" PRIu32 ",\"tilt_gate_g\":%.3f,"
             "\"paw_axes\":[\"%c%c\",\"%c%c\"],\"mount_x_mm\":%.1f,\"mount_y_mm\":%.1f,\"offset_correction\":%s,"
             "\"counts_per_m\":%.2f,\"scale_saved\":%s,\"default_counts_per_m\":%.2f}",
             MOTION_PROTOCOL_NAV_RECORD_SIZE, stats.ring_samples, stats.next_sequence,
             (double)c.still_gyro_dps, (double)c.still_acc_g, c.still_paw_counts, c.still_min_squal,
             c.still_hold_us / 1000U, c.still_correction ? "true" : "false",
             (uint32_t)lroundf(c.bias_tau_s * 1000.0f), (uint32_t)lroundf(c.tilt_tau_s * 1000.0f),
             (double)c.tilt_acc_gate_g, t.paw_sign[0] < 0 ? '-' : '+', 'X' + t.paw_axis[0],
             t.paw_sign[1] < 0 ? '-' : '+', 'X' + t.paw_axis[1], (double)t.mount_x_mm, (double)t.mount_y_mm,
             t.offset_correction ? "true" : "false", (double)stats.counts_per_m, stats.scale_saved ? "true" : "false",
             (double)t.counts_per_m);
}

/* JSON number, or null for NaN/infinity (no reading). */
static void format_float_or_null(char *out, size_t capacity, float value, int decimals)
{
    if (isfinite(value)) {
        snprintf(out, capacity, "%.*f", decimals, (double)value);
    } else {
        snprintf(out, capacity, "null");
    }
}

static void format_aux_hello(char *out, size_t capacity)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    ride_height_info_t ride;
    ride_height_get_info(&ride);
    spur_speed_info_t spur;
    spur_speed_get_info(&spur);
    snprintf(out, capacity,
             ",\"tof\":{\"enabled\":%s,\"present\":%s,\"synthetic\":%s,\"address\":%u,\"model_id\":%u,"
             "\"timing_budget_ms\":%" PRIu32 ",\"avg_window\":%" PRIu32 ",\"offset_mm\":%.2f,\"offset_saved\":%s,"
             "\"default_avg_window\":%" PRIu32 ",\"default_offset_mm\":%.2f}"
             ",\"hall\":{\"enabled\":%s,\"present\":%s,\"synthetic\":%s,\"gpio\":%d,\"pulses_per_rev\":%" PRIu32 ","
             "\"gear_ratio\":%.4f,\"settings_saved\":%s,\"default_pulses_per_rev\":%" PRIu32 ","
             "\"default_gear_ratio\":%.4f,\"timeout_ms\":%" PRIu32 ",\"min_interval_us\":%" PRIu32 "}",
             ride.enabled ? "true" : "false", ride.present ? "true" : "false", ride.synthetic ? "true" : "false",
             (unsigned int)ride.address, (unsigned int)ride.model_id, ride.timing_budget_ms, ride.avg_window,
             (double)ride.offset_mm, ride.offset_saved ? "true" : "false", ride.default_avg_window,
             (double)ride.default_offset_mm, spur.enabled ? "true" : "false", spur.present ? "true" : "false",
             spur.synthetic ? "true" : "false", spur.gpio, spur.pulses_per_rev, (double)spur.gear_ratio,
             spur.settings_saved ? "true" : "false", spur.default_pulses_per_rev, (double)spur.default_gear_ratio,
             spur.timeout_ms, spur.min_interval_us);
}

static esp_err_t send_hello(const ws_target_t *target)
{
    motion_logger_stats_t stats;
    motion_logger_get_stats(&stats);
    char imu[400];
    format_imu_hello(imu, sizeof(imu));
    char nav[700];
    format_nav_hello(nav, sizeof(nav));
    char aux[IMU_BUILD ? 640 : 1];
    format_aux_hello(aux, sizeof(aux));
    char json[IMU_BUILD ? 2400 : 1800];
    const int length = snprintf(
        json, sizeof(json),
        "{\"type\":\"hello\",\"protocol\":%d,\"firmware\":\"%s\","
        "\"boot_id\":\"%08" PRIx32 "\",\"period_us\":%" PRIu32 ",\"packet_samples\":%" PRIu32 ","
        "\"ring_samples\":%" PRIu32 ",\"synthetic\":%s,\"next_seq\":%" PRIu32 ",\"ssid\":\"%s\"%s%s%s}",
        protocol_version(), firmware_name(), s_boot_id, s_config.sample_period_ms * 1000U,
        s_config.samples_per_packet, stats.ring_samples, s_config.synthetic ? "true" : "false",
        stats.next_sequence, s_ssid_json, imu, nav, aux);
    if (length < 0 || length >= (int)sizeof(json)) {
        return ESP_ERR_INVALID_SIZE;
    }
    return send_ws(target, HTTPD_WS_TYPE_TEXT, json, (size_t)length);
}

typedef struct {
    uint32_t packets;
    uint32_t send_failures;
    uint32_t ring_lost;
    uint32_t backlog;
    uint32_t imu_ring_lost;
    uint32_t imu_backlog;
    uint32_t nav_ring_lost;
    uint32_t nav_backlog;
} session_counters_t;

static void format_imu_status(char *out, size_t capacity, const session_counters_t *session)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    imu_logger_stats_t imu;
    imu_logger_get_stats(&imu);
    snprintf(out, capacity,
             ",\"imu_present\":%s,\"imu_next_seq\":%" PRIu32 ",\"imu_window_frames\":%" PRIu32 ","
             "\"imu_window_us\":%" PRIu32 ",\"imu_window_polls\":%" PRIu32 ",\"imu_max_per_poll\":%" PRIu32 ","
             "\"imu_max_read_us\":%" PRIu32 ",\"imu_read_errors\":%" PRIu32 ",\"imu_lost\":%" PRIu32 ","
             "\"imu_estimated\":%" PRIu32 ",\"imu_resyncs\":%" PRIu32 ",\"imu_partial\":%" PRIu32 ","
             "\"imu_parse_errors\":%" PRIu32 ",\"imu_saturated\":%" PRIu32 ",\"imu_tick_ns\":%.1f,"
             "\"imu_backlog\":%" PRIu32 ",\"imu_ring_lost\":%" PRIu32,
             imu_logger_present() ? "true" : "false", imu.next_sequence, imu.window_frames,
             imu.window_us, imu.window_polls, imu.window_max_frames_per_poll, imu.window_max_read_us,
             imu.read_errors, imu.skipped_frames, imu.estimated_frames, imu.resyncs, imu.partial_frames,
             imu.parse_errors, imu.saturated_frames, (double)imu.tick_us * 1000.0,
             session->imu_backlog, session->imu_ring_lost);
}

static void format_nav_status(char *out, size_t capacity, const session_counters_t *session)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    nav_logger_stats_t nav;
    nav_logger_get_stats(&nav);
    const uint32_t now_us = (uint32_t)esp_timer_get_time();
    const long last_still_ms = nav.have_still ? (long)((now_us - nav.last_still_us) / 1000U) : -1L;
    snprintf(out, capacity,
             ",\"nav_next_seq\":%" PRIu32 ",\"nav_calibrated\":%s,\"nav_stationary\":%s,"
             "\"nav_bias_dps\":[%.4f,%.4f,%.4f],\"nav_still_periods\":%" PRIu32 ",\"nav_last_still_ms\":%ld,"
             "\"nav_gap_ticks\":%" PRIu32 ",\"nav_resets\":%" PRIu32 ",\"nav_backlog\":%" PRIu32 ","
             "\"nav_ring_lost\":%" PRIu32 ",\"nav_counts_per_m\":%.2f,\"nav_scale_saved\":%s,"
             "\"nav_traj_skipped\":%" PRIu32,
             nav.next_sequence, nav.calibrated ? "true" : "false", nav.stationary ? "true" : "false",
             (double)nav.bias_dps[0], (double)nav.bias_dps[1], (double)nav.bias_dps[2], nav.still_periods,
             last_still_ms, nav.imu_gap_ticks, nav.resets, session->nav_backlog, session->nav_ring_lost,
             (double)nav.counts_per_m, nav.scale_saved ? "true" : "false", nav.traj_skipped);
}

static void format_aux_status(char *out, size_t capacity)
{
    out[0] = '\0';
    if (!imu_enabled()) {
        return;
    }
    ride_height_info_t ride_info;
    ride_height_get_info(&ride_info);
    ride_height_stats_t ride;
    ride_height_get_stats(&ride);
    spur_speed_info_t spur_info;
    spur_speed_get_info(&spur_info);
    spur_speed_stats_t spur;
    spur_speed_get_stats(&spur);
    char height[16];
    format_float_or_null(height, sizeof(height), ride.have_latest ? ride.latest.height_mm : NAN, 2);
    snprintf(out, capacity,
             ",\"tof_measurements\":%" PRIu32 ",\"tof_invalid\":%" PRIu32 ",\"tof_read_errors\":%" PRIu32 ","
             "\"tof_window_measurements\":%" PRIu32 ",\"tof_window_us\":%" PRIu32 ",\"tof_max_read_us\":%" PRIu32 ","
             "\"tof_height_mm\":%s,\"tof_avg_window\":%" PRIu32 ",\"tof_offset_mm\":%.2f,\"tof_offset_saved\":%s,"
             "\"hall_pulses\":%" PRIu32 ",\"hall_glitches\":%" PRIu32 ",\"hall_overflows\":%" PRIu32 ","
             "\"hall_spur_rpm\":%.1f,\"hall_pulses_per_rev\":%" PRIu32 ",\"hall_gear_ratio\":%.4f,"
             "\"hall_settings_saved\":%s",
             ride.measurements, ride.invalid, ride.read_errors, ride.window_measurements, ride.window_us,
             ride.window_max_read_us, height, ride_info.avg_window, (double)ride_info.offset_mm,
             ride_info.offset_saved ? "true" : "false", spur.pulses, spur.glitches, spur.overflows,
             (double)(spur.have_latest ? spur.latest.spur_rpm : 0.0f), spur_info.pulses_per_rev,
             (double)spur_info.gear_ratio, spur_info.settings_saved ? "true" : "false");
}

static esp_err_t send_status(const ws_target_t *target, const session_counters_t *session)
{
    motion_logger_stats_t stats;
    motion_logger_get_stats(&stats);
    int stations = 0;
    int rssi = 0;
    motion_wifi_get_link(&stations, &rssi);
    char imu[512];
    format_imu_status(imu, sizeof(imu), session);
    char nav[512];
    format_nav_status(nav, sizeof(nav), session);
    char aux[IMU_BUILD ? 600 : 1];
    format_aux_status(aux, sizeof(aux));

    char json[IMU_BUILD ? 2400 : 1800];
    const int length = snprintf(
        json, sizeof(json),
        "{\"type\":\"status\",\"boot_id\":\"%08" PRIx32 "\",\"uptime_ms\":%" PRIu64 ","
        "\"next_seq\":%" PRIu32 ",\"window_samples\":%" PRIu32 ",\"window_us\":%" PRIu32 ","
        "\"motion_samples\":%" PRIu32 ",\"min_period_us\":%" PRIu32 ",\"max_period_us\":%" PRIu32 ","
        "\"max_read_us\":%" PRIu32 ",\"late_reads\":%" PRIu32 ",\"read_errors\":%" PRIu32 ","
        "\"backlog\":%" PRIu32 ",\"ring_lost\":%" PRIu32 ",\"packets\":%" PRIu32 ","
        "\"send_failures\":%" PRIu32 ",\"stations\":%d,\"rssi_dbm\":%d,"
        "\"free_heap\":%u,\"min_free_heap\":%u%s%s%s}",
        s_boot_id, (uint64_t)esp_timer_get_time() / 1000U, stats.next_sequence,
        stats.window_samples, stats.window_us, stats.window_motion_samples,
        stats.window_min_period_us, stats.window_max_period_us, stats.window_max_read_us,
        stats.late_reads, stats.read_errors, session->backlog, session->ring_lost,
        session->packets, session->send_failures, stations, rssi,
        (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
        (unsigned int)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), imu, nav, aux);
    if (length < 0 || length >= (int)sizeof(json)) {
        return ESP_ERR_INVALID_SIZE;
    }
    return send_ws(target, HTTPD_WS_TYPE_TEXT, json, (size_t)length);
}

static void drop_client(const ws_target_t *target, const char *reason, esp_err_t err)
{
    ESP_LOGW(TAG, "closing WebSocket fd=%d: %s (%s)", target->fd, reason, esp_err_to_name(err));
    run_ws_job(target, true, HTTPD_WS_TYPE_CLOSE, NULL, 0);
}

static void sender_task(void *arg)
{
    (void)arg;
    static uint8_t packet[IMU_BUILD ? MOTION_PROTOCOL_MAX_IMU_PACKET_SIZE : MOTION_PROTOCOL_MAX_PACKET_SIZE];
    static motion_sample_t samples[MOTION_PROTOCOL_MAX_SAMPLES];
    static imu_frame_t imu_frames[IMU_BUILD ? MOTION_PROTOCOL_MAX_IMU_FRAMES : 1];
    static nav_sample_t nav_records[IMU_BUILD ? MOTION_PROTOCOL_MAX_NAV_RECORDS : 1];
    const uint32_t period_us = s_config.sample_period_ms * 1000U;
    const TickType_t interval = pdMS_TO_TICKS(s_config.sample_period_ms * s_config.samples_per_packet);

    /* Run half a sample period after the sampler so a packet does not race its last sample. */
    vTaskDelay(pdMS_TO_TICKS(s_config.sample_period_ms / 2U));
    TickType_t last_wake = xTaskGetTickCount();

    uint32_t active_generation = 0;
    ws_target_t target = {.fd = -1};
    bool streaming = false;
    bool failed = false;
    uint32_t cursor = 0;
    uint32_t imu_cursor = 0;
    uint32_t nav_cursor = 0;
    uint32_t packet_sequence = 0;
    session_counters_t session = {0};
    int64_t next_status_us = 0;

    for (;;) {
        if (xTaskDelayUntil(&last_wake, interval) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }

        portENTER_CRITICAL(&s_client_lock);
        const ws_client_t client = s_client;
        s_client.request = STREAM_REQUEST_NONE;
        portEXIT_CRITICAL(&s_client_lock);

        if (client.fd < 0) {
            target.fd = -1;
            streaming = false;
            continue;
        }
        if (client.generation != active_generation || client.fd != target.fd) {
            active_generation = client.generation;
            target = (ws_target_t){.fd = client.fd, .generation = client.generation};
            streaming = false;
            failed = false;
            packet_sequence = 0;
            session = (session_counters_t){0};
            const esp_err_t err = send_hello(&target);
            if (err != ESP_OK) {
                failed = true;
                drop_client(&target, "hello failed", err);
                continue;
            }
            next_status_us = esp_timer_get_time();
        }
        if (failed) {
            continue;
        }

        if (client.request == STREAM_REQUEST_LIVE) {
            cursor = motion_logger_next_sequence();
            imu_cursor = imu_enabled() ? imu_logger_next_sequence() : 0;
            nav_cursor = imu_enabled() ? nav_logger_next_sequence() : 0;
            streaming = true;
        } else if (client.request == STREAM_REQUEST_FROM) {
            /* motion_logger_read() clamps a stale or future cursor and reports skipped samples. */
            cursor = client.request_from;
            imu_cursor = !imu_enabled()                ? 0
                         : client.request_imu_from_valid ? client.request_imu_from
                                                         : imu_logger_next_sequence();
            /* Navigation records share the PAW3395 sequence numbers. */
            nav_cursor = client.request_nav_from_valid ? client.request_nav_from : client.request_from;
            streaming = true;
        }

        if (streaming) {
            for (int burst = 0; burst < MAX_PACKETS_PER_WAKE; ++burst) {
                uint32_t lost = 0;
                const size_t count = motion_logger_read(&cursor, samples, MOTION_PROTOCOL_MAX_SAMPLES, &lost);
                session.ring_lost += lost;
                size_t imu_count = 0;
                size_t nav_count = 0;
                if (imu_enabled()) {
                    imu_count = imu_logger_read(&imu_cursor, imu_frames, MOTION_PROTOCOL_MAX_IMU_FRAMES, &lost);
                    session.imu_ring_lost += lost;
                    nav_count = nav_logger_read(&nav_cursor, nav_records, MOTION_PROTOCOL_MAX_NAV_RECORDS, &lost);
                    session.nav_ring_lost += lost;
                }
                if (count == 0 && imu_count == 0 && nav_count == 0) {
                    break;
                }
                const size_t length = imu_enabled()
                    ? motion_protocol_encode_imu(packet, sizeof(packet), packet_sequence, period_us,
                                                 samples, count, imu_frames, imu_count, nav_records, nav_count)
                    : motion_protocol_encode(packet, sizeof(packet), packet_sequence, period_us, samples, count);
                const esp_err_t err = send_ws(&target, HTTPD_WS_TYPE_BINARY, packet, length);
                if (err != ESP_OK) {
                    ++session.send_failures;
                    failed = true;
                    drop_client(&target, "send failed", err);
                    break;
                }
                ++packet_sequence;
                ++session.packets;
                if (count < MOTION_PROTOCOL_MAX_SAMPLES && imu_count < MOTION_PROTOCOL_MAX_IMU_FRAMES &&
                    nav_count < MOTION_PROTOCOL_MAX_NAV_RECORDS) {
                    break;
                }
            }
            session.backlog = motion_logger_next_sequence() - cursor;
            if (imu_enabled()) {
                session.imu_backlog = imu_logger_next_sequence() - imu_cursor;
                session.nav_backlog = nav_logger_next_sequence() - nav_cursor;
            }
        }

        const int64_t now_us = esp_timer_get_time();
        if (!failed && now_us >= next_status_us) {
            next_status_us = now_us + STATUS_INTERVAL_US;
            const esp_err_t err = send_status(&target, &session);
            if (err != ESP_OK) {
                failed = true;
                drop_client(&target, "status failed", err);
            }
        }
    }
}

esp_err_t motion_webserver_start(const motion_webserver_config_t *config)
{
    if (config == NULL || config->sample_period_ms == 0 || config->samples_per_packet == 0 ||
        config->samples_per_packet > MOTION_PROTOCOL_MAX_SAMPLES) {
        return ESP_ERR_INVALID_ARG;
    }
    s_config = *config;
    s_boot_id = esp_random();
    json_escape(motion_wifi_ssid(), s_ssid_json, sizeof(s_ssid_json));
    s_job_done = xSemaphoreCreateBinary();
    if (s_job_done == NULL) {
        return ESP_ERR_NO_MEM;
    }

    httpd_config_t http_config = HTTPD_DEFAULT_CONFIG();
    http_config.lru_purge_enable = true;
    http_config.max_uri_handlers = 8;
    http_config.close_fn = session_closed;
    esp_err_t err = httpd_start(&s_server, &http_config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t handlers[] = {
        {.uri = "/", .method = HTTP_GET, .handler = static_file_handler, .user_ctx = (void *)&k_index_file},
        {.uri = "/index.html", .method = HTTP_GET, .handler = static_file_handler, .user_ctx = (void *)&k_index_file},
        {.uri = "/style.css", .method = HTTP_GET, .handler = static_file_handler, .user_ctx = (void *)&k_style_file},
        {.uri = "/app.js", .method = HTTP_GET, .handler = static_file_handler, .user_ctx = (void *)&k_app_file},
        {.uri = "/api/info", .method = HTTP_GET, .handler = info_handler},
        {.uri = "/favicon.ico", .method = HTTP_GET, .handler = no_content_handler},
        {.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true},
    };
    for (size_t i = 0; i < sizeof(handlers) / sizeof(handlers[0]); ++i) {
        err = httpd_register_uri_handler(s_server, &handlers[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "could not register %s: %s", handlers[i].uri, esp_err_to_name(err));
            return err;
        }
    }

    if (xTaskCreate(sender_task, "paw_ws_sender", IMU_BUILD ? SENDER_TASK_STACK_IMU : SENDER_TASK_STACK, NULL,
                    SENDER_TASK_PRIORITY,
                    NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "HTTP/WebSocket server ready (boot_id=%08" PRIx32 ", %u samples per packet)",
             s_boot_id, (unsigned int)s_config.samples_per_packet);
    return ESP_OK;
}

#else

esp_err_t motion_webserver_start(const motion_webserver_config_t *config)
{
    (void)config;
    return ESP_ERR_NOT_SUPPORTED;
}

#endif /* CONFIG_HTTPD_WS_SUPPORT */
