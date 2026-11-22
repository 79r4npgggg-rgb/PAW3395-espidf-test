#include <inttypes.h>
#include <stdio.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "imu_logger.h"
#include "motion_ble.h"
#include "motion_logger.h"
#include "motion_webserver.h"
#include "motion_wifi.h"
#include "nav_logger.h"
#include "nvs_flash.h"
#include "paw3395.h"
#include "raw_web.h"
#include "sd_logger.h"

static const char *TAG = "paw3395_test";

#if CONFIG_PAW3395_TEST_PHASE_IMU_MONITOR
/* Runs in the PAW3395 sampling task right after each PAW3395 read. */
static void imu_monitor_tick(const motion_sample_t *sample)
{
    const imu_frame_t *frames = NULL;
    const size_t count = imu_logger_poll(sample->sequence, &frames);
    nav_logger_update(sample, frames, count);
}
#endif

static void wait_forever(void)
{
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}

void app_main(void)
{
    paw3395_t sensor;
    ESP_ERROR_CHECK(paw3395_init_bus(&sensor));

    /* Datasheet 6.1 requires >=50 ms after stable power before a reset/init. */
    vTaskDelay(pdMS_TO_TICKS(60));

    uint8_t product_id = 0;
    uint8_t inverse_product_id = 0;
    ESP_ERROR_CHECK(paw3395_read_identity(&sensor, &product_id, &inverse_product_id));

    ESP_LOGI(TAG, "Product_ID=0x%02X (expected 0x%02X), Inv_Product_ID=0x%02X (expected 0x%02X)",
             product_id, PAW3395_PRODUCT_ID, inverse_product_id, PAW3395_INV_PRODUCT_ID);

    if (product_id != PAW3395_PRODUCT_ID || inverse_product_id != PAW3395_INV_PRODUCT_ID) {
        ESP_LOGE(TAG, "SPI probe failed: do not enable full initialization yet.");
        wait_forever();
    }

#if CONFIG_PAW3395_TEST_PHASE_SPI_PROBE
    ESP_LOGI(TAG, "SPI probe passed. Select phase 2 in menuconfig before the next flash.");
    wait_forever();
#elif CONFIG_PAW3395_TEST_PHASE_FULL_INIT
    ESP_LOGI(TAG, "SPI probe passed; performing the PAW3395 datasheet power-up sequence.");
    ESP_ERROR_CHECK(paw3395_power_up(&sensor));
    ESP_LOGI(TAG, "Initialization passed. The following rows are: SQUAL,Delta_X,Delta_Y");
    ESP_LOGI(TAG, "Open a serial plotter now; all subsequent rows are numeric CSV.");

    for (;;) {
        paw3395_motion_t sample;
        esp_err_t err = paw3395_read_motion(&sensor, &sample);
        if (err == ESP_OK) {
            /* Numeric-only CSV: suitable for Arduino Serial Plotter and similar tools. */
            printf("%u,%d,%d\n", sample.squal, sample.delta_x, sample.delta_y);
            fflush(stdout);
        } else {
            ESP_LOGE(TAG, "sample read failed: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(CONFIG_PAW3395_SAMPLE_PERIOD_MS));
    }
#elif CONFIG_PAW3395_TEST_PHASE_RAW_WEB
    ESP_LOGI(TAG, "SPI probe passed; initializing the PAW3395 RAW image viewer.");
    ESP_ERROR_CHECK(paw3395_power_up(&sensor));
    ESP_ERROR_CHECK(raw_web_start(&sensor));
    wait_forever();
#elif CONFIG_PAW3395_TEST_PHASE_LOGGER
    ESP_LOGI(TAG, "SPI probe passed; starting microSD + BLE motion logger.");
    ESP_ERROR_CHECK(paw3395_power_up(&sensor));

    sd_logger_t logger;
    sd_logger_init(&logger);
    esp_err_t err = sd_logger_start(&logger);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "microSD unavailable (%s); BLE monitoring continues and SD mounting will retry",
                 esp_err_to_name(err));
    }

    err = motion_ble_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BLE did not start: %s; microSD logging continues", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "Logger samples: elapsed_ms,delta_x,delta_y,squal,motion");
    for (;;) {
        paw3395_motion_t sample;
        const uint64_t elapsed_us = (uint64_t)esp_timer_get_time();
        const uint32_t elapsed_ms = (uint32_t)(elapsed_us / 1000U);

        err = paw3395_read_motion(&sensor, &sample);
        if (err == ESP_OK) {
            sd_logger_record(&logger, elapsed_ms, elapsed_us, &sample);
            motion_ble_publish(elapsed_ms, &sample);
        } else {
            ESP_LOGE(TAG, "sample read failed: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(CONFIG_PAW3395_SAMPLE_PERIOD_MS));
    }
#elif CONFIG_PAW3395_TEST_PHASE_WIFI_MONITOR
    ESP_LOGI(TAG, "SPI probe passed; starting the PAW3395 Wi-Fi real-time monitor.");
    ESP_ERROR_CHECK(paw3395_power_up(&sensor));

    /* Only the sampling task touches the PAW3395 from here on; Wi-Fi and
     * WebSocket work happens in other tasks and reads from its ring buffer. */
    const motion_logger_config_t logger_config = {
        .period_ms = CONFIG_PAW3395_MONITOR_SAMPLE_PERIOD_MS,
        .ring_samples = CONFIG_PAW3395_MONITOR_RING_SAMPLES,
#if CONFIG_PAW3395_MONITOR_SYNTHETIC_DATA
        .synthetic = true,
#else
        .synthetic = false,
#endif
    };
    ESP_ERROR_CHECK(motion_logger_start(&sensor, &logger_config));
    ESP_ERROR_CHECK(motion_wifi_start());
    const motion_webserver_config_t web_config = {
        .sample_period_ms = logger_config.period_ms,
        .samples_per_packet = CONFIG_PAW3395_MONITOR_SAMPLES_PER_PACKET,
        .synthetic = logger_config.synthetic,
    };
    ESP_ERROR_CHECK(motion_webserver_start(&web_config));
    wait_forever();
#elif CONFIG_PAW3395_TEST_PHASE_IMU_MONITOR
    ESP_LOGI(TAG, "SPI probe passed; starting the PAW3395 + BMI270 IMU monitor.");
    ESP_ERROR_CHECK(paw3395_power_up(&sensor));

    const imu_logger_config_t imu_config = {
        .bmi270 = {
            .sda_gpio = CONFIG_PAW3395_IMU_SDA_GPIO,
            .scl_gpio = CONFIG_PAW3395_IMU_SCL_GPIO,
            .address = CONFIG_PAW3395_IMU_I2C_ADDRESS,
            .scl_hz = CONFIG_PAW3395_IMU_I2C_HZ,
#if CONFIG_PAW3395_IMU_ODR_200HZ
            .odr = BMI270_ODR_200HZ,
#else
            .odr = BMI270_ODR_100HZ,
#endif
#if CONFIG_PAW3395_IMU_ACC_RANGE_2G
            .acc_range = BMI270_ACC_RANGE_2G,
#elif CONFIG_PAW3395_IMU_ACC_RANGE_4G
            .acc_range = BMI270_ACC_RANGE_4G,
#elif CONFIG_PAW3395_IMU_ACC_RANGE_16G
            .acc_range = BMI270_ACC_RANGE_16G,
#else
            .acc_range = BMI270_ACC_RANGE_8G,
#endif
#if CONFIG_PAW3395_IMU_GYR_RANGE_125
            .gyr_range = BMI270_GYR_RANGE_125,
#elif CONFIG_PAW3395_IMU_GYR_RANGE_250
            .gyr_range = BMI270_GYR_RANGE_250,
#elif CONFIG_PAW3395_IMU_GYR_RANGE_500
            .gyr_range = BMI270_GYR_RANGE_500,
#elif CONFIG_PAW3395_IMU_GYR_RANGE_1000
            .gyr_range = BMI270_GYR_RANGE_1000,
#else
            .gyr_range = BMI270_GYR_RANGE_2000,
#endif
        },
        .body_axes = {CONFIG_PAW3395_IMU_BODY_X, CONFIG_PAW3395_IMU_BODY_Y, CONFIG_PAW3395_IMU_BODY_Z},
        .ring_samples = CONFIG_PAW3395_IMU_RING_SAMPLES,
#if CONFIG_PAW3395_MONITOR_SYNTHETIC_DATA
        .synthetic = true,
#else
        .synthetic = false,
#endif
    };
    const int paw3395_pins[] = {
        PAW3395_PIN_SCLK, PAW3395_PIN_MOSI, PAW3395_PIN_MISO, PAW3395_PIN_NCS, PAW3395_PIN_NRESET,
    };
    bool imu_pins_free = imu_config.bmi270.sda_gpio != imu_config.bmi270.scl_gpio;
    for (size_t i = 0; i < sizeof(paw3395_pins) / sizeof(paw3395_pins[0]); ++i) {
        if (paw3395_pins[i] == imu_config.bmi270.sda_gpio || paw3395_pins[i] == imu_config.bmi270.scl_gpio) {
            imu_pins_free = false;
        }
    }
    bool imu_ok = false;
    if (!imu_pins_free) {
        ESP_LOGE(TAG, "IMU I2C pins SDA=GPIO%d SCL=GPIO%d conflict with the PAW3395 wiring; IMU disabled",
                 imu_config.bmi270.sda_gpio, imu_config.bmi270.scl_gpio);
    } else {
        imu_ok = imu_logger_init(&imu_config) == ESP_OK;
    }

    imu_logger_info_t imu_info;
    imu_logger_get_info(&imu_info);
    traj_config_t traj_config = {
        .counts_per_m = (float)CONFIG_PAW3395_TRAJ_COUNTS_PER_M,
        .paw_axis = {0, 1},
        .paw_sign = {1, 1},
        .mount_x_mm = (float)CONFIG_PAW3395_TRAJ_MOUNT_X_MM,
        .mount_y_mm = (float)CONFIG_PAW3395_TRAJ_MOUNT_Y_MM,
#if CONFIG_PAW3395_TRAJ_OFFSET_CORRECTION
        .offset_correction = true,
#else
        .offset_correction = false,
#endif
    };
    uint8_t paw_axis[2];
    int8_t paw_sign[2];
    if (traj_parse_axis(CONFIG_PAW3395_TRAJ_PAW_X, &paw_axis[0], &paw_sign[0]) &&
        traj_parse_axis(CONFIG_PAW3395_TRAJ_PAW_Y, &paw_axis[1], &paw_sign[1]) && paw_axis[0] != paw_axis[1]) {
        for (int i = 0; i < 2; ++i) {
            traj_config.paw_axis[i] = paw_axis[i];
            traj_config.paw_sign[i] = paw_sign[i];
        }
    } else {
        ESP_LOGE(TAG, "invalid PAW3395 axis mapping \"%s\" \"%s\": use one of X and Y each, e.g. +X +Y; "
                 "using +X +Y", CONFIG_PAW3395_TRAJ_PAW_X, CONFIG_PAW3395_TRAJ_PAW_Y);
    }
    const nav_logger_config_t nav_config = {
        .yaw = {
            .still_gyro_dps = (float)CONFIG_PAW3395_YAW_STILL_GYRO_MDPS / 1000.0f,
            .still_acc_g = (float)CONFIG_PAW3395_YAW_STILL_ACC_MG / 1000.0f,
            .still_paw_counts = CONFIG_PAW3395_YAW_STILL_PAW_COUNTS,
            .still_min_squal = CONFIG_PAW3395_YAW_STILL_MIN_SQUAL,
            .still_hold_us = CONFIG_PAW3395_YAW_STILL_HOLD_MS * 1000U,
#if CONFIG_PAW3395_YAW_STILL_CORRECTION
            .still_correction = true,
#else
            .still_correction = false,
#endif
            .bias_tau_s = (float)CONFIG_PAW3395_YAW_BIAS_TAU_MS / 1000.0f,
            .tilt_tau_s = (float)CONFIG_PAW3395_YAW_TILT_TAU_MS / 1000.0f,
            .tilt_acc_gate_g = (float)CONFIG_PAW3395_YAW_TILT_GATE_MG / 1000.0f,
            .imu_period_us = imu_ok && imu_info.odr_hz > 0 ? 1000000U / imu_info.odr_hz : 10000U,
        },
        .traj = traj_config,
        .ring_samples = CONFIG_PAW3395_NAV_RING_SAMPLES,
    };
    esp_err_t err = nav_logger_init(&nav_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "yaw/trajectory unavailable (%s); raw data streaming continues", esp_err_to_name(err));
    } else {
        /* Load the saved PAW3395 scale before the first read so no motion uses the default.
         * motion_wifi_start() initialises NVS again later, which is harmless. */
        esp_err_t nvs_err = nvs_flash_init();
        if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            nvs_err = nvs_flash_erase();
            if (nvs_err == ESP_OK) {
                nvs_err = nvs_flash_init();
            }
        }
        if (nvs_err == ESP_OK) {
            nav_logger_load_settings();
        } else {
            ESP_LOGE(TAG, "NVS unavailable (%s): the saved PAW3395 scale cannot be loaded", esp_err_to_name(nvs_err));
        }
    }

    /* The sampling task reads the PAW3395, drains the BMI270 FIFO and updates yaw and trajectory every period. */
    const motion_logger_config_t logger_config = {
        .period_ms = CONFIG_PAW3395_MONITOR_SAMPLE_PERIOD_MS,
        .ring_samples = CONFIG_PAW3395_MONITOR_RING_SAMPLES,
#if CONFIG_PAW3395_MONITOR_SYNTHETIC_DATA
        .synthetic = true,
#else
        .synthetic = false,
#endif
        .tick_hook = imu_monitor_tick,
    };
    ESP_ERROR_CHECK(motion_logger_start(&sensor, &logger_config));
    ESP_ERROR_CHECK(motion_wifi_start());
    const motion_webserver_config_t web_config = {
        .sample_period_ms = logger_config.period_ms,
        .samples_per_packet = CONFIG_PAW3395_MONITOR_SAMPLES_PER_PACKET,
        .synthetic = logger_config.synthetic,
        .imu = true,
    };
    ESP_ERROR_CHECK(motion_webserver_start(&web_config));
    ESP_LOGI(TAG, "free internal RAM after start-up: %u bytes",
             (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    /* Serial check of the IMU, the yaw and the trajectory: summary lines once per second. */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        imu_logger_log_summary();
        nav_logger_log_summary();
    }
#else
#error "Select a PAW3395 test phase in menuconfig"
#endif
}
