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
#include <nvs.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

static const char *TAG = "I2C_SLAVE";

static i2c_slave_dev_handle_t s_slave_handle = NULL;
static bool s_ready = false;

static i2c_slave_lap_cb_t s_lap_cb = NULL;
static i2c_slave_clear_cb_t s_clear_cb = NULL;

/* ---- Settings register (served to the detector's master read) ----
 * The detector polls this register once a second; it carries the lap
 * detection sensitivity set from the web UI over BLE. Format:
 * [0xA5][version][level][xor of 0..2] - the magic lets an old detector
 * firmware (which never reads) coexist, and lets a new detector talking
 * to an old base detect the missing register and keep its own value.
 *
 * Serving model (matches the IDF i2c_slave_network_sensor example): on
 * the S3 the slave CLOCK-STRETCHES at every transaction start (address
 * match) and the driver only releases the stretch after the app's
 * on_request callback has had its chance to respond. So on_request sets
 * a flag, and the main loop answers by writing the register bytes via
 * i2c_slave_write() - which is what actually clears the stretch. The
 * detector's read timeout (200 ms) covers the up-to-50 ms loop period. */
#define LAP_REG_MAGIC     0xA5
#define LAP_REG_VERSION   0x01
#define LAP_REG_LEN       4
#define LAP_SENS_MIN      1
#define LAP_SENS_MAX      5
#define LAP_SENS_DEFAULT  4

static uint8_t s_reg[LAP_REG_LEN];
static int s_sensitivity = LAP_SENS_DEFAULT;
static volatile bool s_reg_refill = false;

/* Debug counters - surfaced in the periodic loop log so a dead loop, a
 * missed request, or a failing fifo write are distinguishable at a glance. */
static volatile uint32_t s_req_count = 0;
static uint32_t s_rx_count = 0;
static uint32_t s_refill_ok = 0;
static uint32_t s_refill_bad = 0;

static void settings_refill(void)
{
    if (!s_slave_handle) return;
    s_reg[0] = LAP_REG_MAGIC;
    s_reg[1] = LAP_REG_VERSION;
    s_reg[2] = (uint8_t)s_sensitivity;
    s_reg[3] = (uint8_t)(s_reg[0] ^ s_reg[1] ^ s_reg[2]);
    uint32_t written = 0;
    esp_err_t wret = i2c_slave_write(s_slave_handle, s_reg, LAP_REG_LEN, &written, 20);
    if (wret == ESP_OK && written == LAP_REG_LEN) {
        s_refill_ok++;
    } else {
        s_refill_bad++;
    }
}

static bool IRAM_ATTR s_i2c_slave_request_cb(i2c_slave_dev_handle_t handle,
                                             const i2c_slave_request_event_data_t *evt_data,
                                             void *user_arg)
{
    (void)handle;
    (void)evt_data;
    (void)user_arg;
    /* Address-match stretch: the transaction is waiting for us. Flag the
     * main loop to write the register bytes (which releases the stretch).
     * Setting a flag is ISR-safe; i2c_slave_write is not. */
    s_req_count++;
    s_reg_refill = true;
    return false;
}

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

    /* Register receive + request callbacks - on_request is REQUIRED on
     * the S3: without it the address-match stretch is never serviced
     * and every master read times out. */
    i2c_slave_event_callbacks_t cbs = {
        .on_request = s_i2c_slave_request_cb,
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
    /* Restore the persisted sensitivity, then preload the register so
     * the detector's very first poll (right after its own boot) sees
     * the current value. */
    nvs_handle_t h;
    if (nvs_open("lapcfg", NVS_READWRITE, &h) == ESP_OK) {
        int32_t saved = 0;
        if (nvs_get_i32(h, "sens", &saved) == ESP_OK &&
            saved >= LAP_SENS_MIN && saved <= LAP_SENS_MAX) {
            s_sensitivity = (int)saved;
        }
        nvs_close(h);
    }
    settings_refill();
    ESP_LOGI(TAG, "I2C slave initialized, addr 0x%02X, sensitivity level %d",
             LAP_I2C_SLAVE_ADDR, s_sensitivity);
    return ESP_OK;
}

esp_err_t i2c_slave_process(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Periodic debug telemetry: 100 process calls ~= 5 s. Proves the
     * loop is alive and distinguishes "reads never reach the slave"
     * (req stuck) from "fifo write failing" (refill_bad climbing). */
    {
        static uint32_t s_proc_count = 0;
        if (++s_proc_count % 100 == 0) {
            ESP_LOGI(TAG, "I2C loop: req=%u rx=%u refill_ok=%u refill_bad=%u level=%d",
                     (unsigned)s_req_count, (unsigned)s_rx_count,
                     (unsigned)s_refill_ok, (unsigned)s_refill_bad, s_sensitivity);
        }
    }

    /* Answer the detector's request flag: writing the register bytes is
     * what releases its address-match stretch. Only on the flag - a
     * blind refill here would push duplicate bytes into the TX fifo. */
    if (s_reg_refill) {
        s_reg_refill = false;
        settings_refill();
    }

    i2c_cmd_t cmd;
    if (xQueueReceive(s_cmd_queue, &cmd, 0) != pdTRUE) {
        return ESP_ERR_NOT_FOUND;  /* No commands pending */
    }
    s_rx_count++;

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

void i2c_slave_set_sensitivity(int level)
{
    if (level < LAP_SENS_MIN) level = LAP_SENS_MIN;
    if (level > LAP_SENS_MAX) level = LAP_SENS_MAX;
    if (level == s_sensitivity) return;
    s_sensitivity = level;
    /* Persist: NVS is the truth across base power cycles; the register
     * re-serves it to the detector within a second of the change. */
    nvs_handle_t h;
    if (nvs_open("lapcfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "sens", level);
        nvs_commit(h);
        nvs_close(h);
    }
    /* Push the new level now (don't wait for the next request flag) so
     * the detector's very next poll tends to see it. Worst case the fifo
     * serves one earlier refill's bytes first - identical unless the
     * level JUST changed - and the 1 Hz re-poll absorbs that instantly. */
    s_reg_refill = false;
    settings_refill();
    ESP_LOGI(TAG, "Lap sensitivity level %d - detector applies it on its next poll", level);
}

int i2c_slave_get_sensitivity(void)
{
    return s_sensitivity;
}

void i2c_slave_set_lap_cb(i2c_slave_lap_cb_t cb)
{
    s_lap_cb = cb;
}

void i2c_slave_set_clear_cb(i2c_slave_clear_cb_t cb)
{
    s_clear_cb = cb;
}