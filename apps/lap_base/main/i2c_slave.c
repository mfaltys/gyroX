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
#include <esp_partition.h>
#include <esp_rom_crc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

static const char *TAG = "I2C_SLAVE";

static i2c_slave_dev_handle_t s_slave_handle = NULL;
static bool s_ready = false;

static i2c_slave_lap_cb_t s_lap_cb = NULL;
static i2c_slave_clear_cb_t s_clear_cb = NULL;
static i2c_slave_presence_cb_t s_presence_cb = NULL;

/* ---- Settings register + detector-update channel ----
 * Served to the detector's master read. Frame v2 (13 bytes):
 *   [0]=0xA5 magic, [1]=0x02 format, [2]=sensitivity level,
 *   [3]=detector-update flag, [4..7]=image size LE,
 *   [8..11]=image crc32 LE, [12]=xor(bytes 0..11).
 * The magic+format pair makes mismatched firmware fail gracefully: an
 * old detector validates only fmt 0x01 frames and ignores v2, and a new
 * detector talking to an old base keeps its own values.
 *
 * Detector-update flow: the phone relays lap_detector.bin into the
 * det_stage partition over BLE; the register's upd flag tells the
 * detector to pull the image chunk by chunk (stream mode below). While
 * a pull runs, the detector stops polling the register, so the TX fifo
 * serves pure image bytes - no interleaving ambiguity.
 *
 * Serving model (matches the IDF i2c_slave_network_sensor example): on
 * the S3 the slave CLOCK-STRETCHES at every transaction start (address
 * match) and the driver releases the stretch after the app's on_request
 * callback has answered via i2c_slave_write(). The detector's read
 * timeout covers the up-to-50 ms loop period. */
#define LAP_REG_MAGIC     0xA5
#define LAP_REG_VERSION   0x02
#define LAP_REG_LEN       13
#define LAP_SENS_MIN      1
#define LAP_SENS_MAX      5
#define LAP_SENS_DEFAULT  4

static uint8_t s_reg[LAP_REG_LEN];
static int s_sensitivity = LAP_SENS_DEFAULT;
static volatile bool s_reg_refill = false;

/* Detector-update staging + streaming state */
static const esp_partition_t *s_stage_part;
static uint32_t s_stage_size;    /* staged image bytes (0 = nothing armed) */
static uint32_t s_stage_crc;     /* crc32 over the staged image */
static uint32_t s_stage_woffs;   /* write offset while the phone relays */
static uint32_t s_stage_erased;  /* det_stage bytes erased so far */
static uint32_t s_stage_erased;  /* det_stage bytes erased so far */
static uint32_t s_stream_off;    /* read offset while the detector pulls */
static bool s_streaming;         /* detector pull in progress */
static uint32_t s_stream_ticks;   /* 20 Hz ticks while streaming - watchdog */
static uint8_t s_stream_buf[512]; /* per-transaction stream serve buffer */
static char s_det_version[24] = "unknown";
static uint8_t s_det_ota_state = 0;
static volatile uint8_t s_det_upd_state = 0;   /* I2C pull: 0 idle 1 pulling 2 applied 3 failed */

static void reg_rebuild(void)
{
    s_reg[0] = LAP_REG_MAGIC;
    s_reg[1] = LAP_REG_VERSION;
    s_reg[2] = (uint8_t)s_sensitivity;
    s_reg[3] = (s_stage_size > 0) ? 1 : 0;
    s_reg[4] = (uint8_t)(s_stage_size & 0xFF);
    s_reg[5] = (uint8_t)((s_stage_size >> 8) & 0xFF);
    s_reg[6] = (uint8_t)((s_stage_size >> 16) & 0xFF);
    s_reg[7] = (uint8_t)((s_stage_size >> 24) & 0xFF);
    s_reg[8] = (uint8_t)(s_stage_crc & 0xFF);
    s_reg[9] = (uint8_t)((s_stage_crc >> 8) & 0xFF);
    s_reg[10] = (uint8_t)((s_stage_crc >> 16) & 0xFF);
    s_reg[11] = (uint8_t)((s_stage_crc >> 24) & 0xFF);
    uint8_t x = 0;
    for (int i = 0; i < 12; i++) x ^= s_reg[i];
    s_reg[12] = x;
}

static void settings_refill(void)
{
    if (!s_slave_handle) return;
    reg_rebuild();
    uint32_t written = 0;
    esp_err_t wret = i2c_slave_write(s_slave_handle, s_reg, LAP_REG_LEN, &written, 20);
    if (wret != ESP_OK || written != LAP_REG_LEN) {
        /* Quiet by design: the detector re-polls every second, so a
         * single miss is invisible. Log only actual failures. */
        ESP_LOGW(TAG, "Settings register write failed: %s (%u/%u bytes)",
                 esp_err_to_name(wret), (unsigned)written, (unsigned)LAP_REG_LEN);
    }
}

/* ---- Detector firmware staging (written by the phone over BLE) ---- */
#define DET_STAGE_SUBTYPE 0x40

static const esp_partition_t *det_stage_find(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, DET_STAGE_SUBTYPE, "det_stage");
}

/* det_begin: arm a fresh relay - erase the staging partition and reset
 * the write pointer. The update flag stays DOWN until commit. */
esp_err_t i2c_slave_det_stage_begin(uint32_t size)
{
    const esp_partition_t *p = det_stage_find();
    if (!p || size == 0 || size > p->size) return ESP_ERR_INVALID_SIZE;
    if (s_streaming) {
        ESP_LOGW(TAG, "det_begin refused - the detector is still pulling");
        return ESP_ERR_INVALID_STATE;
    }
    s_det_upd_state = 0;
    s_stage_part = p;
    s_stage_size = 0;
    s_stage_crc = 0;
    s_stage_woffs = 0;
    s_stream_off = 0;
    s_streaming = false;
    reg_rebuild();
    s_stage_erased = 0;
    ESP_LOGI(TAG, "Detector staging started: %u bytes", (unsigned)size);
    return ESP_OK;
}

/* det_data: append one relayed chunk. */
esp_err_t i2c_slave_det_stage_write(const uint8_t *data, uint16_t len)
{
    if (!s_stage_part) return ESP_ERR_INVALID_STATE;
    if (s_stage_woffs + len > s_stage_part->size) return ESP_ERR_INVALID_SIZE;
    uint32_t end_off = s_stage_woffs + (uint32_t)len;
    if (end_off > s_stage_erased) {
        uint32_t erase_to = (end_off + 4095u) & ~4095u;
        if (erase_to > s_stage_part->size) erase_to = s_stage_part->size;
        esp_err_t eerr = esp_partition_erase_range(s_stage_part, s_stage_erased, erase_to - s_stage_erased);
        if (eerr != ESP_OK) return eerr;
        s_stage_erased = erase_to;
    }
    esp_err_t err = esp_partition_write(s_stage_part, s_stage_woffs, data, len);
    if (err != ESP_OK) return err;
    s_stage_woffs += len;
    return ESP_OK;
}

/* det_complete: compute crc32 over the staged image, arm the update
 * flag, and the detector picks it up on its next 1 Hz poll. */
esp_err_t i2c_slave_det_stage_commit(void)
{
    if (!s_stage_part || s_stage_woffs == 0) {
        ESP_LOGE(TAG, "det commit invalid: part=%p woffs=%u",
                 (void *)s_stage_part, (unsigned)s_stage_woffs);
        return ESP_ERR_INVALID_STATE;
    }
    static uint8_t buf[1024];
    uint32_t crc = 0;
    for (uint32_t off = 0; off < s_stage_woffs; off += sizeof(buf)) {
        uint32_t n = sizeof(buf);
        if (off + n > s_stage_woffs) n = s_stage_woffs - off;
        esp_err_t err = esp_partition_read(s_stage_part, off, buf, n);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "det commit read failed @%u: %s", (unsigned)off, esp_err_to_name(err));
            return err;
        }
        crc = esp_rom_crc32_le(crc, buf, n);
    }
    s_stage_size = s_stage_woffs;
    s_stage_crc = crc;
    reg_rebuild();
    ESP_LOGI(TAG, "Detector image staged: %u bytes, crc 0x%08X - update flag armed",
             (unsigned)s_stage_size, (unsigned)s_stage_crc);
    return ESP_OK;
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
        .send_buf_depth = 4096,  /* detector-update streaming: holds ~4 KB of image */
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

    /* Streaming watchdog: if the detector never reports OTA_DONE (a
     * hung pull or a dead bus), resume register serving after 5 min
     * so a rebooted detector can see the flag and try again. */
    if (s_streaming && ++s_stream_ticks > 6000) {
        s_streaming = false;
        s_stream_ticks = 0;
        ESP_LOGW(TAG, "Streaming watchdog expired - register serves resumed");
    }

    /* Answer the detector request flag: writing bytes is what
     * releases the address-match stretch. While a detector update pull
     * is streaming, each read transaction is served EXACTLY: the next
     * up-to-512 bytes of the staged image (the pull reads fixed
     * 512-byte chunks, so the served length always matches the
     * master request and no ringbuffer backlog ever shifts the
     * stream or leaves a transaction unreleased). */
    if (s_reg_refill) {
        s_reg_refill = false;
        if (s_streaming && s_stage_part) {
            uint32_t n = (s_stream_off < s_stage_size) ? (s_stage_size - s_stream_off) : 0;
            if (n > 512) n = 512;
            uint32_t written = 0;
            if (n == 0) {
                /* Stream fully served - release the stretch so the
                 * master cannot hang (unreachable with exact-size
                 * reads; pure safety net). */
                static const uint8_t dummy = 0x00;
                i2c_slave_write(s_slave_handle, &dummy, 1, &written, 20);
            } else {
                esp_err_t rerr = esp_partition_read(s_stage_part, s_stream_off, s_stream_buf, n);
                if (rerr == ESP_OK) {
                    i2c_slave_write(s_slave_handle, s_stream_buf, n, &written, 20);
                    s_stream_off += written;
                } else {
                    ESP_LOGE(TAG, "Stage read failed @%u: %s",
                             (unsigned)s_stream_off, esp_err_to_name(rerr));
                }
            }
        } else {
            settings_refill();
        }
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
        /* v2 heartbeat: [ver_len][version bytes][ota_state]. Older
         * detectors send a bare 0x03 - their last known version stays. */
        if (cmd.data_len >= 2) {
            uint8_t vlen = cmd.data[0];
            if (vlen > 20) vlen = 20;
            if (vlen > (uint8_t)(cmd.data_len - 1)) vlen = cmd.data_len - 1;
            memcpy(s_det_version, &cmd.data[1], vlen);
            s_det_version[vlen] = '\0';
            if (cmd.data_len >= (int)(2 + vlen)) {
                s_det_ota_state = cmd.data[1 + vlen];
            }
        }
        ESP_LOGD(TAG, "Detector heartbeat: ver=%s ota_state=%u", s_det_version, s_det_ota_state);
        break;

    case LAP_I2C_CMD_PRESENCE:
        /* Race staging: [mac(6)][rssi(1)][name(21 NUL-padded)] */
        if (s_presence_cb && cmd.data_len >= 7) {
            int nlen = cmd.data_len - 7;
            if (nlen > 20) nlen = 20;
            char nm[21];
            memcpy(nm, &cmd.data[7], nlen);
            nm[nlen] = 0;
            s_presence_cb(cmd.data, nm, (int8_t)cmd.data[6]);
        }
        break;
    case LAP_I2C_CMD_OTA_START:
        /* Detector begins pulling the staged image - stream from 0. */
        s_stream_ticks = 0;
        s_stream_off = 0;
        s_streaming = (s_stage_size > 0);
        s_det_upd_state = 1;
        s_reg_refill = false;   /* a racing register serve must not pollute the stream */
        ESP_LOGI(TAG, "Detector pulling update: %u bytes", (unsigned)s_stage_size);
        break;

    case LAP_I2C_CMD_OTA_DONE:
        /* Payload [status]: 1 = applied, 0 = failed. The flag clears
         * either way - a retry is a fresh phone-initiated relay. */
        s_stage_size = 0;
        s_det_upd_state = (cmd.data_len && cmd.data[0]) ? 2 : 3;
        s_streaming = false;
        reg_rebuild();
        ESP_LOGI(TAG, "Detector update finished (status %d)",
                 cmd.data_len ? cmd.data[0] : -1);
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

const char *i2c_slave_get_det_version(void)
{
    return s_det_version;
}

uint8_t i2c_slave_get_det_upd_state(void)
{
    return s_det_upd_state;
}

uint8_t i2c_slave_get_det_ota_state(void)
{
    return s_det_ota_state;
}

void i2c_slave_set_lap_cb(i2c_slave_lap_cb_t cb)
{
    s_lap_cb = cb;
}

void i2c_slave_set_clear_cb(i2c_slave_clear_cb_t cb)
{
    s_clear_cb = cb;
}

void i2c_slave_set_presence_cb(i2c_slave_presence_cb_t cb)
{
    s_presence_cb = cb;
}