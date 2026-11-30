#include "bmi270.h"

#include <string.h>

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Register addresses, BMI270 datasheet section 5.2. */
#define REG_CHIP_ID          0x00
#define REG_ERR_REG          0x02
#define REG_INTERNAL_STATUS  0x21
#define REG_FIFO_LENGTH_0    0x24
#define REG_FIFO_DATA        0x26
#define REG_ACC_CONF         0x40
#define REG_ACC_RANGE        0x41
#define REG_GYR_CONF         0x42
#define REG_GYR_RANGE        0x43
#define REG_FIFO_DOWNS       0x45
#define REG_FIFO_CONFIG_0    0x48
#define REG_FIFO_CONFIG_1    0x49
#define REG_INIT_CTRL        0x59
#define REG_INIT_ADDR_0      0x5B
#define REG_INIT_ADDR_1      0x5C
#define REG_INIT_DATA        0x5E
#define REG_PWR_CONF         0x7C
#define REG_PWR_CTRL         0x7D
#define REG_CMD              0x7E

#define CMD_FIFO_FLUSH       0xB0
#define CMD_SOFTRESET        0xB6

/* ACC_CONF: acc_filter_perf=1 (performance), acc_bwp=0b010 (normal). */
#define ACC_CONF_BASE        0xA0
/* GYR_CONF: gyr_filter_perf=1, gyr_noise_perf=1, gyr_bwp=0b10 (normal). */
#define GYR_CONF_BASE        0xE0
/* FIFO_CONFIG_0: fifo_time_en=1 (sensortime frame), fifo_stop_on_full=0. */
#define FIFO_CONFIG_0_VALUE  0x02
/* FIFO_CONFIG_1: fifo_gyr_en=1, fifo_acc_en=1, fifo_header_en=1, no tags. */
#define FIFO_CONFIG_1_VALUE  0xD0
/* FIFO_DOWNS: filtered data, no downsampling, for both sensors (reset value). */
#define FIFO_DOWNS_VALUE     0x88
/* PWR_CTRL: acc_en=1, gyr_en=1, temp_en=1. */
#define PWR_CTRL_VALUE       0x0E
/* PWR_CONF: adv_power_save=0, fifo_self_wakeup=1 (reset value of that bit). */
#define PWR_CONF_NORMAL      0x02

/* FIFO headers in header mode (section 4.7.1). */
#define FIFO_HEADER_MODE_MASK    0xC0
#define FIFO_HEADER_REGULAR      0x80
#define FIFO_HEADER_CONTROL      0x40
#define FIFO_PARM_ACC            0x01
#define FIFO_PARM_GYR            0x02
#define FIFO_PARM_AUX            0x04
#define FIFO_CONTROL_SKIP        0x0
#define FIFO_CONTROL_SENSORTIME  0x1
#define FIFO_CONTROL_INPUT_CFG   0x2

#define INIT_CHUNK_SIZE          256
#define I2C_TIMEOUT_MS           50

static const char *TAG = "bmi270";

static esp_err_t read_registers(bmi270_t *imu, uint8_t reg, uint8_t *data, size_t length,
                                int timeout_ms)
{
    return i2c_master_transmit_receive(imu->dev, &reg, 1, data, length, timeout_ms);
}

static esp_err_t write_register(bmi270_t *imu, uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    return i2c_master_transmit(imu->dev, data, sizeof(data), I2C_TIMEOUT_MS);
}

static esp_err_t write_and_verify(bmi270_t *imu, uint8_t reg, uint8_t value, const char *name)
{
    esp_err_t err = write_register(imu, reg, value);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t readback = 0;
    err = read_registers(imu, reg, &readback, 1, I2C_TIMEOUT_MS);
    if (err == ESP_OK && readback != value) {
        ESP_LOGE(TAG, "%s readback 0x%02X, expected 0x%02X", name, readback, value);
        return ESP_ERR_INVALID_RESPONSE;
    }
    return err;
}

static esp_err_t upload_config_file(bmi270_t *imu)
{
    /* Section 4.4 footnote 4: chunked writes advance INIT_ADDR by bytes/2. */
    static uint8_t chunk[1 + INIT_CHUNK_SIZE];
    for (size_t offset = 0; offset < BMI270_CONFIG_FILE_SIZE; offset += INIT_CHUNK_SIZE) {
        const uint16_t word_address = (uint16_t)(offset / 2);
        esp_err_t err = write_register(imu, REG_INIT_ADDR_0, (uint8_t)(word_address & 0x0F));
        if (err == ESP_OK) {
            err = write_register(imu, REG_INIT_ADDR_1, (uint8_t)(word_address >> 4));
        }
        if (err != ESP_OK) {
            return err;
        }
        chunk[0] = REG_INIT_DATA;
        memcpy(&chunk[1], &bmi270_config_file[offset], INIT_CHUNK_SIZE);
        err = i2c_master_transmit(imu->dev, chunk, sizeof(chunk), I2C_TIMEOUT_MS);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t init_device(bmi270_t *imu, const bmi270_config_t *config)
{
    imu->config = *config;

    esp_err_t err = ESP_OK;
    if (config->bus != NULL) {
        imu->bus = config->bus;
    } else {
        const i2c_master_bus_config_t bus_config = {
            .i2c_port = -1,
            .sda_io_num = config->sda_gpio,
            .scl_io_num = config->scl_gpio,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            /* The SparkFun board has its own pull-ups; the internal ones only add margin. */
            .flags.enable_internal_pullup = true,
        };
        err = i2c_new_master_bus(&bus_config, &imu->bus);
        if (err != ESP_OK) {
            return err;
        }
        imu->owns_bus = true;
    }

    err = i2c_master_probe(imu->bus, config->address, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no device acknowledges address 0x%02X on SDA=GPIO%d SCL=GPIO%d (%s)",
                 config->address, config->sda_gpio, config->scl_gpio, esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->address,
        .scl_speed_hz = config->scl_hz,
    };
    err = i2c_master_bus_add_device(imu->bus, &device_config, &imu->dev);
    if (err != ESP_OK) {
        return err;
    }

    /* A soft reset makes the config load valid even if the ESP32 restarted without a power cycle. */
    err = write_register(imu, REG_CMD, CMD_SOFTRESET);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    err = read_registers(imu, REG_CHIP_ID, &imu->chip_id, 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    if (imu->chip_id != BMI270_CHIP_ID) {
        ESP_LOGE(TAG, "CHIP_ID=0x%02X, expected 0x%02X", imu->chip_id, BMI270_CHIP_ID);
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* Section 4.4: disable advanced power save, wait >= 450 us, load the config file. */
    err = write_register(imu, REG_PWR_CONF, 0x00);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(1000);
    err = write_register(imu, REG_INIT_CTRL, 0x00);
    if (err == ESP_OK) {
        err = upload_config_file(imu);
    }
    if (err == ESP_OK) {
        err = write_register(imu, REG_INIT_CTRL, 0x01);
    }
    if (err != ESP_OK) {
        return err;
    }

    uint8_t status = 0;
    for (int attempt = 0; attempt < 30; ++attempt) {
        vTaskDelay(pdMS_TO_TICKS(5));
        err = read_registers(imu, REG_INTERNAL_STATUS, &status, 1, I2C_TIMEOUT_MS);
        if (err != ESP_OK) {
            return err;
        }
        if ((status & 0x0F) == 0x01) {
            break;
        }
    }
    if ((status & 0x0F) != 0x01) {
        ESP_LOGE(TAG, "config load failed: INTERNAL_STATUS=0x%02X", status);
        return ESP_ERR_INVALID_STATE;
    }

    err = write_and_verify(imu, REG_ACC_CONF, (uint8_t)(ACC_CONF_BASE | config->odr), "ACC_CONF");
    if (err == ESP_OK) err = write_and_verify(imu, REG_ACC_RANGE, config->acc_range, "ACC_RANGE");
    if (err == ESP_OK) err = write_and_verify(imu, REG_GYR_CONF, (uint8_t)(GYR_CONF_BASE | config->odr), "GYR_CONF");
    if (err == ESP_OK) err = write_and_verify(imu, REG_GYR_RANGE, config->gyr_range, "GYR_RANGE");
    if (err == ESP_OK) err = write_and_verify(imu, REG_FIFO_DOWNS, FIFO_DOWNS_VALUE, "FIFO_DOWNS");
    if (err == ESP_OK) err = write_and_verify(imu, REG_FIFO_CONFIG_0, FIFO_CONFIG_0_VALUE, "FIFO_CONFIG_0");
    if (err == ESP_OK) err = write_and_verify(imu, REG_FIFO_CONFIG_1, FIFO_CONFIG_1_VALUE, "FIFO_CONFIG_1");
    if (err == ESP_OK) err = write_and_verify(imu, REG_PWR_CTRL, PWR_CTRL_VALUE, "PWR_CTRL");
    if (err == ESP_OK) err = write_register(imu, REG_PWR_CONF, PWR_CONF_NORMAL);
    if (err != ESP_OK) {
        return err;
    }

    /* Let the gyroscope start (about 45 ms) and drop the start-up frames, which
     * may contain only one of the two sensors. */
    vTaskDelay(pdMS_TO_TICKS(80));
    err = write_register(imu, REG_CMD, CMD_FIFO_FLUSH);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t error_register = 0;
    if (read_registers(imu, REG_ERR_REG, &error_register, 1, I2C_TIMEOUT_MS) == ESP_OK &&
        error_register != 0) {
        ESP_LOGW(TAG, "ERR_REG=0x%02X after configuration", error_register);
    }
    ESP_LOGI(TAG, "BMI270 ready at 0x%02X: %u Hz, +/-%d g, +/-%d dps, FIFO header mode",
             config->address, (unsigned int)bmi270_odr_hz(config->odr),
             2 << config->acc_range, 2000 >> config->gyr_range);
    return ESP_OK;
}

esp_err_t bmi270_init(bmi270_t *imu, const bmi270_config_t *config)
{
    if (imu == NULL || config == NULL || config->scl_hz == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(imu, 0, sizeof(*imu));
    const esp_err_t err = init_device(imu, config);
    if (err != ESP_OK) {
        /* Release what was set up so that a missing IMU leaves the pins and the I2C port free
         * (a shared bus stays for the other devices). */
        if (imu->dev != NULL) {
            i2c_master_bus_rm_device(imu->dev);
            imu->dev = NULL;
        }
        if (imu->bus != NULL && imu->owns_bus) {
            i2c_del_master_bus(imu->bus);
        }
        imu->bus = NULL;
        imu->owns_bus = false;
    }
    return err;
}

esp_err_t bmi270_fifo_length(bmi270_t *imu, uint16_t *length)
{
    uint8_t data[2];
    esp_err_t err = read_registers(imu, REG_FIFO_LENGTH_0, data, sizeof(data), I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        *length = (uint16_t)(data[0] | ((data[1] & 0x3F) << 8));
    }
    return err;
}

esp_err_t bmi270_fifo_read(bmi270_t *imu, uint8_t *buffer, size_t length)
{
    /* About 23 us per byte at 400 kHz, plus margin. */
    const int timeout_ms = 10 + (int)(length * 9U * 2000U / imu->config.scl_hz);
    return read_registers(imu, REG_FIFO_DATA, buffer, length, timeout_ms);
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

size_t bmi270_fifo_parse(const uint8_t *buffer, size_t length, bmi270_frame_t *frames,
                         size_t max_frames, bmi270_fifo_info_t *info)
{
    memset(info, 0, sizeof(*info));
    uint8_t pending_flags = 0;
    size_t i = 0;
    while (i < length) {
        const uint8_t header = buffer[i];
        const uint8_t parm = (header >> 2) & 0x0F;

        if ((header & FIFO_HEADER_MODE_MASK) == FIFO_HEADER_REGULAR) {
            if (parm == 0) {
                break; /* 0x80: read beyond the FIFO content */
            }
            if (parm & FIFO_PARM_AUX) {
                info->parse_error = true; /* auxiliary data is never enabled */
                break;
            }
            const size_t payload = ((parm & FIFO_PARM_GYR) ? 6U : 0U) + ((parm & FIFO_PARM_ACC) ? 6U : 0U);
            if (i + 1 + payload > length) {
                break; /* incomplete: the device repeats this frame on the next read */
            }
            if ((parm & (FIFO_PARM_ACC | FIFO_PARM_GYR)) == (FIFO_PARM_ACC | FIFO_PARM_GYR)) {
                if (info->frames < max_frames) {
                    /* Section 4.7.1: gyroscope data precedes accelerometer data. */
                    const uint8_t *p = &buffer[i + 1];
                    bmi270_frame_t *frame = &frames[info->frames];
                    frame->gyr[0] = le16(p + 0);
                    frame->gyr[1] = le16(p + 2);
                    frame->gyr[2] = le16(p + 4);
                    frame->acc[0] = le16(p + 6);
                    frame->acc[1] = le16(p + 8);
                    frame->acc[2] = le16(p + 10);
                    frame->flags = pending_flags;
                    pending_flags = 0;
                    ++info->frames;
                } else {
                    /* The caller's array is smaller than the burst; frames already read
                     * cannot be returned to the FIFO. */
                    info->parse_error = true;
                    break;
                }
            } else {
                ++info->partial;
            }
            i += 1 + payload;
        } else if ((header & FIFO_HEADER_MODE_MASK) == FIFO_HEADER_CONTROL && (header & 0x03) == 0) {
            size_t payload;
            switch (parm) {
            case FIFO_CONTROL_SKIP: payload = 1; break;
            case FIFO_CONTROL_SENSORTIME: payload = 3; break;
            case FIFO_CONTROL_INPUT_CFG: payload = 4; break;
            default:
                info->parse_error = true;
                return info->frames;
            }
            if (i + 1 + payload > length) {
                break;
            }
            const uint8_t *p = &buffer[i + 1];
            if (parm == FIFO_CONTROL_SKIP) {
                info->skipped += p[0];
                pending_flags |= BMI270_FRAME_FLAG_AFTER_SKIP;
            } else if (parm == FIFO_CONTROL_SENSORTIME) {
                info->has_sensortime = true;
                info->sensortime = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
            } else {
                pending_flags |= BMI270_FRAME_FLAG_CONFIG_CHANGE;
            }
            i += 1 + payload;
        } else {
            info->parse_error = true;
            break;
        }
    }
    return info->frames;
}

float bmi270_acc_lsb_per_g(bmi270_acc_range_t range)
{
    /* 16-bit full scale: 2 g -> 16384 LSB/g, 4 g -> 8192, 8 g -> 4096, 16 g -> 2048. */
    return 16384.0f / (float)(1 << range);
}

float bmi270_gyr_lsb_per_dps(bmi270_gyr_range_t range)
{
    /* GYR_RANGE: 2000 dps -> 16.4 LSB/dps, each step halves the range. */
    return 16.4f * (float)(1 << range);
}

uint32_t bmi270_odr_hz(bmi270_odr_t odr)
{
    return odr == BMI270_ODR_200HZ ? 200U : 100U;
}

uint32_t bmi270_odr_period_ticks(bmi270_odr_t odr)
{
    /* Section 4.6.15: 100 Hz updates toggle sensortime bit 8, 200 Hz bit 7. */
    return odr == BMI270_ODR_200HZ ? 128U : 256U;
}
