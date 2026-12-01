/* lap_base - I2C slave for ESP32 #2 (Base Station).
 *
 * Listens at I2C address 0x08 for commands from ESP32 #1 (Lap Detector).
 * Commands: LAP_DETECTED (0x01), LAP_CLEAR (0x02), HEARTBEAT (0x03), ERROR (0xFF)
 */

#include "i2c_slave.h"

#include <string.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_attr.h>
#include <driver/i2c_slave.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

static const char *TAG = "I2C_SLAVE";

static i2c_slave_dev_handle_t s_slave_handle = NULL;
static bool s_ready = false;

static i2c_slave_lap_cb_t s_lap_cb = NULL;
static i2c_slave_clear_cb_t s_clear_cb = NULL;

/* Queue for received I2C commands */
static QueueHandle_t s_cmd_queue = NULL;

typedef struct {
    uint8_t cmd;
    uint8_t data[32];  /* Max payload: MAC(6) + name(21) + lap_time(4) = 31 + cmd */
    uint8_t data_len;
} i2c_cmd_t;

/* I2C slave receive callback (ISR context).
 * evt_data->buffer points into the driver's receive ringbuffer
 * (sized by receive_buf_depth) and holds everything the master
 * wrote in this transaction. */
static bool IRAM_ATTR s_i2c_slave_rx_cb(i2c_slave_dev_handle_t handle,
                                        const i2c_slave_rx_done_event_data_t *edata,
                                        void *user_arg)
{
    (void)handle;
    (void)user_arg;
    BaseType_t must_yield = pdFALSE;
    i2c_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    uint32_t copy_len = edata->length;
    if (copy_len > sizeof(cmd.data)) copy_len = sizeof(cmd.data);

    if (copy_len > 0) {
        memcpy(cmd.data, edata->buffer, copy_len);
        /* First byte is the command; shift the payload after it */
        cmd.cmd = cmd.data[0];
        memmove(cmd.data, cmd.data + 1, copy_len - 1);
        cmd.data_len = (uint8_t)(copy_len - 1);
    }

    /* Non-blocking: a full queue drops the command rather than stalling
     * the ISR. Lap events are seconds apart, so this never happens. */
    if (xQueueSendFromISR(s_cmd_queue, &cmd, &must_yield) != pdTRUE) {
        ESP_DRAM_LOGW(TAG, "I2C cmd queue full - dropped");
    }
    return must_yield == pdTRUE;
}

esp_err_t i2c_slave_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    /* Create command queue */
    s_cmd_queue = xQueueCreate(10, sizeof(i2c_cmd_t));
    if (s_cmd_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create I2C command queue");
        return ESP_ERR_NO_MEM;
    }

    /* Initialize I2C slave */
    i2c_slave_config_t slave_config = {
        .i2c_port = 0,
        .sda_io_num = GPIO_NUM_1,   /* XIAO ESP32-S3 D0 */
        .scl_io_num = GPIO_NUM_2,   /* XIAO ESP32-S3 D1 */
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .slave_addr = LAP_I2C_SLAVE_ADDR,
        .addr_bit_len = I2C_ADDR_BIT_LEN_7,
        .send_buf_depth = 64,    /* driver requires a TX ringbuffer even if we never send */
        .receive_buf_depth = 64, /* RX buffer for the callback; 32-byte lap msg fits */
        .flags = {
            .enable_internal_pullup = 1,
        },
    };

    esp_err_t ret = i2c_new_slave_device(&slave_config, &s_slave_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_slave_device failed: %s", esp_err_to_name(ret));
        vQueueDelete(s_cmd_queue);
        s_cmd_queue = NULL;
        return ret;
    }

    /* Register receive callback */
    i2c_slave_event_callbacks_t cbs = {
        .on_receive = s_i2c_slave_rx_cb,
    };
    ret = i2c_slave_register_event_callbacks(s_slave_handle, &cbs, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_slave_register_event_callbacks failed: %s", esp_err_to_name(ret));
        i2c_del_slave_device(s_slave_handle);
        s_slave_handle = NULL;
        vQueueDelete(s_cmd_queue);
        s_cmd_queue = NULL;
        return ret;
    }

    s_ready = true;
    ESP_LOGI(TAG, "I2C slave initialized, addr 0x%02X", LAP_I2C_SLAVE_ADDR);
    return ESP_OK;
}

esp_err_t i2c_slave_process(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_cmd_t cmd;
    if (xQueueReceive(s_cmd_queue, &cmd, 0) != pdTRUE) {
        return ESP_ERR_NOT_FOUND;  /* No commands pending */
    }

    ESP_LOGD(TAG, "Received I2C cmd 0x%02X, len %d", cmd.cmd, cmd.data_len);

    switch (cmd.cmd) {
    case LAP_I2C_CMD_LAP_DETECTED: {
        /* Data: MAC(6 bytes) + Name(21 bytes) + LapTime(4 bytes) */
        if (cmd.data_len < 6 + 21 + 4) {
            ESP_LOGW(TAG, "LAP_DETECTED payload too short: %d", cmd.data_len);
            return ESP_ERR_INVALID_ARG;
        }

        const uint8_t *mac = cmd.data;
        const char *name = (const char *)(cmd.data + 6);
        uint32_t lap_time_ms;
        memcpy(&lap_time_ms, cmd.data + 6 + 21, 4);

        if (s_lap_cb) {
            s_lap_cb(mac, name, lap_time_ms);
        }
        break;
    }

    case LAP_I2C_CMD_LAP_CLEAR:
        if (s_clear_cb) {
            s_clear_cb();
        }
        break;

    case LAP_I2C_CMD_HEARTBEAT:
        /* Detector is alive - nothing to do */
        break;

    case LAP_I2C_CMD_ERROR:
        ESP_LOGW(TAG, "Received ERROR command from detector");
        break;

    default:
        ESP_LOGW(TAG, "Unknown I2C command: 0x%02X", cmd.cmd);
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

bool i2c_slave_is_ready(void)
{
    return s_ready;
}

void i2c_slave_set_lap_cb(i2c_slave_lap_cb_t cb)
{
    s_lap_cb = cb;
}

void i2c_slave_set_clear_cb(i2c_slave_clear_cb_t cb)
{
    s_clear_cb = cb;
}