#include "gyro.h"
#include "config.h"

#include <string.h>
#include <math.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/spi_master.h>

static const char *TAG = "GYRO";

/*
 * BMI323 6-axis IMU over SPI (carrier PCB: SCK GPIO4, SDI GPIO5, SDO GPIO6,
 * CSB GPIO7; INT1 is wired to GPIO3 but unused - the 100 Hz mixer loop polls
 * the data registers directly, same cadence the MPU-6050 driver used).
 *
 * Wire format (datasheet 7.2.3): registers are 16-bit little-endian words.
 * A read transaction is [0x80 | reg][one dummy byte][payload words]; a write
 * is [reg][payload words] with no dummy byte.
 */

#define BMI323_SPI_HOST   SPI2_HOST
#define BMI323_SPI_HZ     1000000   /* 1 MHz: far under the 10 MHz spec ceiling,
                                     * and safe for the mode-confirmation reads */

/* Register addresses (16-bit register file) */
#define BMI323_REG_CHIP_ID   0x00
#define BMI323_REG_DATA      0x03   /* acc x/y/z, gyr x/y/z, temp - 7 words  */
#define BMI323_REG_ACC_CONF  0x20
#define BMI323_REG_GYR_CONF  0x21
#define BMI323_REG_CMD       0x7E   /* write-only - always reads back 0      */

#define BMI323_CHIP_ID_VAL     0x43   /* low byte of the CHIP_ID word       */
#define BMI323_CMD_SOFT_RESET  0xDEAF /* written to CMD (0x7E)              */
#define BMI323_RESET_DELAY_MS  2      /* datasheet wants >= 1.5 ms          */

/* ACC_CONF / GYRO_CONF share one field layout: */
#define BMI323_CONF_ODR_MSK    0x000F  /* [3:0]  output data rate code          */
#define BMI323_CONF_RANGE_MSK  0x0070  /* [6:4]  accel g / gyro dps range code  */
#define BMI323_CONF_BWP_MSK    0x0080  /* [7]    bandwidth: 0 = ODR/2, 1 = ODR/4 */
#define BMI323_MODE_NORMAL     0x4     /* [14:12] continuous conversions        */

/* ODR codes: 1 = 0.78125 Hz, doubling each step ... 6 = 25, 7 = 50, 8 = 100 */
#define BMI323_ODR_25HZ   6
#define BMI323_ODR_50HZ   7
#define BMI323_ODR_100HZ  8

/* Range codes (bits [6:4]).
 * Accel: 0..3 = +/-2/4/8/16 g; 16 g -> 2048 LSB/g, the same full scale the
 * MPU ran, so hard-landing spikes still don't clip the max-G capture.
 * Gyro:  0..4 = +/-125/250/500/1000/2000 dps - the same ladder the MPU
 * offered from 250 up, so the web-UI full-scale values map 1:1. */
#define BMI323_ACC_RANGE_16G  3

/* +/- 16 g -> 2048 LSB per g (see ACC_RANGE above). */
#define ACCEL_LSB_PER_G 2048.0f

/* Register encodings for the user-selectable advanced sensor settings.
 * The BMI323's first-order filter parks its bandwidth at ODR/2 or ODR/4, so
 * the four DLPF choices map onto (ODR, bandwidth) pairs approximating the
 * MPU-6050 bandwidths the UI advertises (5/10/21/44 Hz). Gyro data then
 * arrives at or below the 100 Hz control-loop rate; repeated samples between
 * updates zero-order-hold, which is fine because heading integration runs
 * off the timer dt. */
static const struct { int hz; uint16_t odr; bool quarter; } s_dlpf_map[] = {
    {  5, BMI323_ODR_25HZ,  true  },   /* ~ 6.25 Hz noise bandwidth */
    { 10, BMI323_ODR_50HZ,  true  },   /* ~12.5  Hz                 */
    { 21, BMI323_ODR_100HZ, true  },   /* ~25    Hz                 */
    { 44, BMI323_ODR_100HZ, false },   /* ~50    Hz                 */
};
static const struct { int fs; uint16_t code; } s_fs_map[] = {
    { 250, 1 }, { 500, 2 }, { 1000, 3 }, { 2000, 4 },
};

static uint16_t dlpf_conf(int hz)
{
    for (size_t i = 0; i < sizeof(s_dlpf_map) / sizeof(s_dlpf_map[0]); i++) {
        if (s_dlpf_map[i].hz == hz) {
            return s_dlpf_map[i].odr | (s_dlpf_map[i].quarter ? BMI323_CONF_BWP_MSK : 0);
        }
    }
    return BMI323_ODR_100HZ | BMI323_CONF_BWP_MSK;
}

static uint16_t fs_code(int fs)
{
    for (size_t i = 0; i < sizeof(s_fs_map) / sizeof(s_fs_map[0]); i++) {
        if (s_fs_map[i].fs == fs) return s_fs_map[i].code;
    }
    return 3;
}

static spi_device_handle_t s_spi = NULL;
static bool s_gyro_present = false;
static float s_lsb_per_deg = 32.768f;   /* recomputed from s_cfg.gyro_fs at init */
static float s_gx_off = 0.0f, s_gy_off = 0.0f, s_gz_off = 0.0f;
static float s_heading = 0.0f;
static float s_accel_g = 0.0f;          /* |a| magnitude from the latest read */
static float s_accel_xyz[3] = {0, 0, 0};/* axis accelerations in g, latest read */
static int64_t s_last_read_us = 0;

/* ------------------------- SPI transport ------------------------- */

/* Read n consecutive 16-bit registers (n <= 16). Wire: [0x80|reg][dummy]
 * then the little-endian payload words. The received frame is
 * [addr-phase garbage][dummy][payload...] - the first two bytes are dropped.
 *
 * ESP-IDF full-duplex transactions reject rx_length > tx_length, so the TX
 * buffer carries the address, the dummy byte, and zero padding through the
 * data phase (the BMI323 ignores MOSI while clocking a read out). CS stays
 * low for the whole padded frame - the same single burst the datasheet
 * describes. */
static esp_err_t bmi_read_words(uint8_t reg, uint16_t *words, size_t n)
{
    if (n == 0 || n > 16) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t tx[2 + 16 * 2] = { (uint8_t)(0x80u | (reg & 0x7Fu)), 0x00 };
    uint8_t rx[2 + 16 * 2];
    spi_transaction_t t = {
        .tx_buffer = tx,
        .length = (2 + n * 2) * 8,     /* address + dummy + zero padding */
        .rxlength = (2 + n * 2) * 8,   /* clock the whole frame back */
        .rx_buffer = rx,
    };
    esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    if (err != ESP_OK) {
        return err;
    }
    for (size_t i = 0; i < n; i++) {
        words[i] = (uint16_t)(rx[2 + i * 2] | (rx[3 + i * 2] << 8));
    }
    return ESP_OK;
}

static esp_err_t bmi_write_reg(uint8_t reg, uint16_t value)
{
    uint8_t tx[3] = { (uint8_t)(reg & 0x7Fu),
                      (uint8_t)(value & 0xFF), (uint8_t)(value >> 8) };
    spi_transaction_t t = {
        .tx_buffer = tx,
        .length = sizeof(tx) * 8,
    };
    return spi_device_polling_transmit(s_spi, &t);
}

static esp_err_t bmi_bus_init(void)
{
    spi_bus_config_t bus = {
        .mosi_io_num = GPIO_GYRO_MOSI,
        .miso_io_num = GPIO_GYRO_MISO,
        .sclk_io_num = GPIO_GYRO_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    /* Transfers are tiny (<= 16 words), so DMA stays off - no alignment
     * constraints on the stack buffers. */
    ESP_ERROR_CHECK(spi_bus_initialize(BMI323_SPI_HOST, &bus, SPI_DMA_DISABLED));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = BMI323_SPI_HZ,
        .mode = 0,                  /* CPOL=0 CPHA=0 (BMI323 also allows mode 3) */
        .spics_io_num = GPIO_GYRO_CS,
        .queue_size = 1,
    };
    return spi_bus_add_device(BMI323_SPI_HOST, &dev, &s_spi);
}

/* Burst-read the 7 data words (acc xyz, gyr xyz, temp). A data word reads
 * 0x8000 while no valid sample exists (sensor disabled / first conversion
 * pending) - callers treat that as "no data", never as a value. */
static esp_err_t bmi_read_data(uint16_t w[7])
{
    return bmi_read_words(BMI323_REG_DATA, w, 7);
}

esp_err_t gyro_init(void)
{
    ESP_ERROR_CHECK(bmi_bus_init());

    /* The BMI323 wakes up listening for I2C. Per the datasheet, SPI mode is
     * confirmed by performing one (dummy) SPI read, and after a soft reset
     * the interface must be re-confirmed the same way - Bosch's own driver
     * does exactly this pair of dummy reads. The reset also puts every
     * register into its default state, so config always starts fresh. */
    uint16_t w = 0;
    bool found = false;
    for (int attempt = 0; attempt < 5 && !found; attempt++) {
        (void)bmi_read_words(BMI323_REG_CHIP_ID, &w, 1);   /* SPI mode confirm */
        vTaskDelay(pdMS_TO_TICKS(2));
        if (bmi_write_reg(BMI323_REG_CMD, BMI323_CMD_SOFT_RESET) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(BMI323_RESET_DELAY_MS));  /* >= 1.5 ms reset */
        (void)bmi_read_words(BMI323_REG_CHIP_ID, &w, 1);   /* post-reset re-confirm */
        for (int probe = 0; probe < 5 && !found; probe++) {
            if (bmi_read_words(BMI323_REG_CHIP_ID, &w, 1) == ESP_OK &&
                (w & 0xFF) == BMI323_CHIP_ID_VAL) {
                found = true;
            } else {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
        }
        if (!found) {
            vTaskDelay(pdMS_TO_TICKS(100));   /* let a slow power-up settle, retry */
        }
    }

    if (!found) {
        ESP_LOGE(TAG, "BMI323 not found on SPI (last chip id word 0x%04X)", (unsigned)w);
        ESP_LOGE(TAG, "Check wiring: SCK=GPIO%d SDI=GPIO%d SDO=GPIO%d CSB=GPIO%d, VCC, GND",
                 (int)GPIO_GYRO_SCK, (int)GPIO_GYRO_MOSI,
                 (int)GPIO_GYRO_MISO, (int)GPIO_GYRO_CS);
        return ESP_ERR_NOT_FOUND;
    }

    /* Marks every later call as live: without this the sensor-config
     * writes, gyro_read(), and calibration all no-op behind their gates
     * while init still reports success. */
    s_gyro_present = true;

    gyro_apply_sensor_config();                    /* bandwidth + ranges from s_cfg */
    vTaskDelay(pdMS_TO_TICKS(20));

    /* Restore the zero-rate offset saved in NVS (config_load() already ran).
     * Without this the offset was only ever live in the session that
     * calibrated it - every reboot ran with uncorrected gyro bias. */
    s_gz_off = s_cfg.gyro_z_offset;

    s_last_read_us = esp_timer_get_time();
    ESP_LOGI(TAG, "BMI323 found (restored offset z=%.3f deg/s)", s_gz_off);
    return ESP_OK;
}

void gyro_apply_sensor_config(void)
{
    if (!s_gyro_present) {
        return;
    }
    uint16_t acc = (BMI323_MODE_NORMAL << 12) |
                   (BMI323_ACC_RANGE_16G << 4) |
                   BMI323_ODR_100HZ;                    /* 100 Hz, ODR/2 bw */
    uint16_t gyr = (BMI323_MODE_NORMAL << 12) |
                   (fs_code((int)s_cfg.gyro_fs) << 4) |
                   dlpf_conf((int)s_cfg.gyro_dlpf);
    if (bmi_write_reg(BMI323_REG_ACC_CONF, acc) != ESP_OK ||
        bmi_write_reg(BMI323_REG_GYR_CONF, gyr) != ESP_OK) {
        ESP_LOGW(TAG, "Sensor config write failed");
        return;
    }
    s_lsb_per_deg = 32768.0f / (float)s_cfg.gyro_fs;
    ESP_LOGI(TAG, "Sensor config: DLPF %d Hz, range +/-%d deg/s (%.1f LSB/deg/s)",
             (int)s_cfg.gyro_dlpf, (int)s_cfg.gyro_fs, s_lsb_per_deg);
}

esp_err_t gyro_read(gyro_reading_t *out)
{
    if (!s_gyro_present) {
        memset(out, 0, sizeof(*out));
        out->ready = false;
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t w[7];
    if (bmi_read_data(w) != ESP_OK ||
        w[0] == 0x8000 || w[1] == 0x8000 || w[2] == 0x8000 ||
        w[3] == 0x8000 || w[4] == 0x8000 || w[5] == 0x8000) {
        /* Bus error or a not-yet-valid sample (0x8000) - report no data
         * rather than injecting a huge spike into the mixer. */
        out->ready = false;
        return ESP_FAIL;
    }

    int64_t now = esp_timer_get_time();
    float dt = (now - s_last_read_us) / 1e6f;
    if (dt <= 0.0f || dt > 0.5f) dt = 0.01f;
    s_last_read_us = now;

    out->ax = (int16_t)w[0] / ACCEL_LSB_PER_G;
    out->ay = (int16_t)w[1] / ACCEL_LSB_PER_G;
    out->az = (int16_t)w[2] / ACCEL_LSB_PER_G;
    s_accel_g = sqrtf(out->ax * out->ax + out->ay * out->ay + out->az * out->az);
    s_accel_xyz[0] = out->ax;
    s_accel_xyz[1] = out->ay;
    s_accel_xyz[2] = out->az;
    out->temp_c = (int16_t)w[6] / 512.0f + 23.0f;   /* datasheet: raw/512 + 23 C */

    out->gx = (int16_t)w[3] / s_lsb_per_deg - s_gx_off;
    out->gy = (int16_t)w[4] / s_lsb_per_deg - s_gy_off;
    out->gz = (int16_t)w[5] / s_lsb_per_deg - s_gz_off;
    out->rate_z = out->gz;

    /* Integrate yaw heading from gyro z (car is assumed flat on the ground) */
    s_heading += out->gz * dt;
    while (s_heading > 180.0f) s_heading -= 360.0f;
    while (s_heading < -180.0f) s_heading += 360.0f;
    out->heading = s_heading;
    out->ready = true;
    return ESP_OK;
}

esp_err_t gyro_calibrate(int samples)
{
    if (!s_gyro_present) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "Gyro calibration: keep the car still (%d samples)", samples);

    double gx = 0, gy = 0, gz = 0;
    int ok = 0;
    for (int i = 0; i < samples; i++) {
        uint16_t w[7];
        if (bmi_read_data(w) == ESP_OK &&
            w[3] != 0x8000 && w[4] != 0x8000 && w[5] != 0x8000) {
            gx += (int16_t)w[3] / s_lsb_per_deg;
            gy += (int16_t)w[4] / s_lsb_per_deg;
            gz += (int16_t)w[5] / s_lsb_per_deg;
            ok++;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    /* Average over the samples that actually produced data - a dead data
     * path must not be averaged into a believable-looking zero offset. */
    if (ok > 0) {
        s_gx_off = (float)(gx / ok);
        s_gy_off = (float)(gy / ok);
        s_gz_off = (float)(gz / ok);
    } else {
        s_gx_off = 0.0f;
        s_gy_off = 0.0f;
        s_gz_off = 0.0f;
    }
    s_cfg.gyro_z_offset = s_gz_off;

    ESP_LOGI(TAG, "Gyro calibrated: off x=%.3f y=%.3f z=%.3f deg/s (%d/%d live samples)",
             s_gx_off, s_gy_off, s_gz_off, ok, samples);
    return config_save();
}

void gyro_reset_heading(float heading)
{
    s_heading = heading;
}

float gyro_get_heading(void) { return s_heading; }
float gyro_get_rate_z(void)
{
    gyro_reading_t r;
    if (gyro_read(&r) == ESP_OK) {
        return r.rate_z;
    }
    return 0.0f;
}

/* Total acceleration magnitude in g from the most recent sensor read. The
 * 100 Hz mixer loop refreshes it as a side effect of gyro_read(), so callers
 * (gps.c max-G capture) just sample this for free. 0.0 when no IMU present. */
float gyro_accel_g(void)
{
    return s_accel_g;
}

/* Axis accelerations in g from the most recent sensor read (X/Y/Z, same
 * mounting frame as the gyro axes). Consumers: lights brake detector. */
void gyro_accel_snapshot(float xyz[3])
{
    xyz[0] = s_accel_xyz[0];
    xyz[1] = s_accel_xyz[1];
    xyz[2] = s_accel_xyz[2];
}

