/* lap_detector - I2C master to ESP32 #2 (Base Station).
 *
 * Sends lap detection events over I2C to the base station.
 */

#include "i2c_master.h"

#include <string.h>
#include <esp_log.h>
#include <esp_err.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "I2C_MASTER";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static bool s_ready = false;

/* After a failed transaction the bus can stay wedged (a stretched slave
 * holds the lines); the IDF docs call for i2c_master_bus_reset() before
 * the next attempt. Called on any transmit/receive failure. */
static void bus_recover(void)
{
    i2c_master_bus_reset(s_bus_handle);
}

esp_err_t i2c_master_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_config = {
        .i2c_port = 0,
        .sda_io_num = GPIO_NUM_1,   /* XIAO ESP32-S3 D0 */
        .scl_io_num = GPIO_NUM_2,   /* XIAO ESP32-S3 D1 */
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_config, &s_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(ret));
        return ret;
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = LAP_I2C_SLAVE_ADDR,
        .scl_speed_hz = 100000,
        /* The S3 slave clock-stretches at the start of a READ until the
         * base's main loop answers with the settings register (~<=50 ms).
         * The driver default SCL wait is only 2 ms - far shorter - so
         * every read force-released the stretch and NAK'd. 100 ms gives
         * the answer 2x headroom. Writes never stretch and are unaffected. */
        .scl_wait_us = 100000,
    };

    ret = i2c_master_bus_add_device(s_bus_handle, &dev_config, &s_dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(ret));
        i2c_del_master_bus(s_bus_handle);
        s_bus_handle = NULL;
        return ret;
    }

    s_ready = true;
    ESP_LOGI(TAG, "I2C master initialized, slave addr 0x%02X", LAP_I2C_SLAVE_ADDR);
    return ESP_OK;
}

esp_err_t i2c_master_send_lap_detected(const uint8_t *mac,
                                       const char *name,
                                       uint32_t lap_time_ms)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    lap_detected_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.cmd = LAP_I2C_CMD_LAP_DETECTED;
    if (mac) memcpy(msg.mac, mac, 6);
    if (name) {
        strncpy(msg.name, name, LAP_CAR_NAME_MAX - 1);
        msg.name[LAP_CAR_NAME_MAX - 1] = '\0';
    }
    msg.lap_time_ms = lap_time_ms;

    esp_err_t ret = i2c_master_transmit(s_dev_handle, (uint8_t *)&msg,
                                        sizeof(msg), 100);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C transmit LAP_DETECTED failed: %s", esp_err_to_name(ret));
        bus_recover();
    }
    return ret;
}

esp_err_t i2c_master_send_presence(const uint8_t *mac, const char *name, int8_t rssi)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    /* [0x06][mac(6)][rssi(1)][name(21, NUL-padded)] */
    uint8_t msg[29];
    msg[0] = LAP_I2C_CMD_PRESENCE;
    memcpy(&msg[1], mac, 6);
    msg[7] = (uint8_t)rssi;
    memset(&msg[8], 0, 21);
    if (name) {
        size_t nlen = strlen(name);
        if (nlen > 20) nlen = 20;
        memcpy(&msg[8], name, nlen);
    }
    esp_err_t ret = i2c_master_transmit(s_dev_handle, msg, sizeof(msg), 100);
    if (ret != ESP_OK) {
        bus_recover();
    }
    return ret;
}
esp_err_t i2c_master_send_heartbeat(const char *version, uint8_t ota_state)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    /* v2 payload: [0x03][ver_len][version bytes][ota_state] */
    uint8_t msg[3 + 20];
    uint8_t vlen = 0;
    if (version) {
        vlen = (uint8_t)strlen(version);
        if (vlen > 20) vlen = 20;
    }
    msg[0] = LAP_I2C_CMD_HEARTBEAT;
    msg[1] = vlen;
    if (vlen) memcpy(&msg[2], version, vlen);
    msg[2 + vlen] = ota_state;

    esp_err_t ret = i2c_master_transmit(s_dev_handle, msg, (size_t)(3 + vlen), 100);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "I2C transmit HEARTBEAT failed: %s", esp_err_to_name(ret));
        bus_recover();
    }
    return ret;
}

esp_err_t i2c_master_ota_start(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t cmd = LAP_I2C_CMD_OTA_START;
    esp_err_t ret = i2c_master_transmit(s_dev_handle, &cmd, 1, 100);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "I2C transmit OTA_START failed: %s", esp_err_to_name(ret));
        bus_recover();
    }
    return ret;
}

esp_err_t i2c_master_ota_done(uint8_t status)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t msg[2] = { LAP_I2C_CMD_OTA_DONE, status };
    esp_err_t ret = i2c_master_transmit(s_dev_handle, msg, sizeof(msg), 100);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "I2C transmit OTA_DONE failed: %s", esp_err_to_name(ret));
        bus_recover();
    }
    return ret;
}

esp_err_t i2c_master_send_clear(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t cmd = LAP_I2C_CMD_LAP_CLEAR;
    esp_err_t ret = i2c_master_transmit(s_dev_handle, &cmd, 1, 100);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C transmit LAP_CLEAR failed: %s", esp_err_to_name(ret));
        bus_recover();
    }
    return ret;
}

bool i2c_master_is_ready(void)
{
    return s_ready;
}

esp_err_t i2c_master_read_settings(uint8_t *buf, int len)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    /* No logging here: a miss is normal whenever the base is powered
     * down, and the caller decides what matters. The generous timeout
     * covers the slave clock-stretching while its register re-arms. */
    esp_err_t ret = i2c_master_receive(s_dev_handle, buf, len, 1000);
    if (ret != ESP_OK) {
        bus_recover();
    }
    return ret;
}