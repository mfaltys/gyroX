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
    }
    return ret;
}

esp_err_t i2c_master_send_heartbeat(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t cmd = LAP_I2C_CMD_HEARTBEAT;
    esp_err_t ret = i2c_master_transmit(s_dev_handle, &cmd, 1, 100);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C transmit HEARTBEAT failed: %s", esp_err_to_name(ret));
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
    }
    return ret;
}

bool i2c_master_is_ready(void)
{
    return s_ready;
}