/* lap_detector - ESP32 #1 (Lap Detector)
 *
 * Scans for gyroX car BLE advertisements, detects lap events via RSSI,
 * and sends lap events to ESP32 #2 (Base Station) over I2C.
 *
 * Wire to ESP32 #2:
 *   D0 (GPIO 2/SDA) -> D0 (GPIO 2/SDA)
 *   D1 (GPIO 3/SCL) -> D1 (GPIO 3/SCL)
 *   GND             -> GND
 */

#include "ble_detect.h"
#include "i2c_master.h"
#include "lap_detection.h"

#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <esp_ota_ops.h>
#include <esp_app_desc.h>
#include <esp_rom_crc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>

static const char *TAG = "LAP_DETECTOR";

/* NimBLE expects NVS to be up before the host starts. */
static void nvs_safe_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

/* GPIO for car-detected LED */
#define GPIO_LED_DETECT GPIO_NUM_4   /* XIAO ESP32-S3 D3 (GPIO3/D2 is a strapping pin - avoided) */

/* Heartbeat interval (ms) */
#define HEARTBEAT_INTERVAL_MS 5000

/* How often to read the base station's settings register (ms). The base
 * is the source of truth for detection sensitivity - set from the web
 * UI, persisted there, and served over I2C. */
#define SETTINGS_POLL_MS 1000

static SemaphoreHandle_t s_lap_semaphore = NULL;
static uint8_t s_lap_mac[6];
static char s_lap_name[21] = {0};
static uint32_t s_lap_time_ms = 0;
static bool s_lap_pending = false;

/* Detector-update pull state */
static volatile bool s_pulling = false;
static volatile uint8_t s_ota_state = 0;   /* 0 idle, 1 updating */
static bool s_upd_pending = false;
static uint32_t s_upd_size = 0;
static uint32_t s_upd_crc = 0;
static const char *s_fw_version = "unknown";

/* Lap detection callback: called when a lap is complete */
static void on_lap_detected(const uint8_t *mac,
                            const char *name,
                            uint32_t lap_time_ms,
                            void *arg)
{
    (void)arg;
    if (s_lap_pending) {
        /* Drop if previous lap not yet sent - shouldn't happen at racing speeds */
        ESP_LOGW(TAG, "Dropping lap - previous not yet sent");
        return;
    }

    if (mac) memcpy(s_lap_mac, mac, 6);
    if (name) {
        strncpy(s_lap_name, name, sizeof(s_lap_name) - 1);
        s_lap_name[sizeof(s_lap_name) - 1] = '\0';
    }
    s_lap_time_ms = lap_time_ms;
    s_lap_pending = true;

    /* Signal the main task to send over I2C */
    xSemaphoreGive(s_lap_semaphore);
}

/* BLE scan callback: called for each car advertisement */
static void on_scan_result(const uint8_t *mac, int8_t rssi,
                           const char *name, void *arg)
{
    (void)arg;
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    lap_detection_update(mac, rssi, name, now_ms);
}

/* Deliver a pending lap event over I2C (LED blink + send). Used by the
 * main loop and by the update-pull loop, which services laps between
 * chunks so a race in progress is never lost during an update. */
static void service_pending_lap(void)
{
    if (!s_lap_pending || xSemaphoreTake(s_lap_semaphore, 0) != pdTRUE) return;
    s_lap_pending = false;

    gpio_set_level(GPIO_LED_DETECT, 1);
    esp_err_t ret = i2c_master_send_lap_detected(s_lap_mac, s_lap_name,
                                                 s_lap_time_ms);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Sent I2C lap: %s, %d ms",
                 s_lap_name[0] ? s_lap_name : "unknown", s_lap_time_ms);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(GPIO_LED_DETECT, 0);
}

/* Pull the staged detector image from the base over I2C into the
 * inactive slot, verify the crc, and reboot into it. The stream is
 * strictly sequential (the base serves its staging partition in
 * order), so a failed attempt restarts from offset 0. Lap events are
 * serviced between chunks - the only other I2C traffic during a pull
 * is lap writes, which cannot disturb the stream. */
static void detector_pull_update(uint32_t size, uint32_t crc)
{
    const esp_partition_t *upd = esp_ota_get_next_update_partition(NULL);
    if (!upd || (int32_t)upd->size < (int32_t)size) {
        ESP_LOGE(TAG, "No OTA slot fits a %u byte image", (unsigned)size);
        i2c_master_ota_done(0);
        return;
    }

    for (int attempt = 1; attempt <= 3; attempt++) {
        ESP_LOGI(TAG, "Detector update pull: attempt %d/3 (%u bytes)",
                 attempt, (unsigned)size);

        esp_ota_handle_t ota = 0;
        esp_err_t err = esp_ota_begin(upd, OTA_WITH_SEQUENTIAL_WRITES, &ota);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
            i2c_master_ota_done(0);
            return;   /* flash trouble won't fix itself - stop here */
        }

        err = i2c_master_ota_start();   /* base rewinds its stream to 0 */
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "OTA_START failed: %s", esp_err_to_name(err));
            esp_ota_abort(ota);
            continue;
        }

        /* The base processes OTA_START from its 20 Hz main loop - wait
         * it out so the first chunk read hits the image stream, not
         * one last settings-register serve. */
        vTaskDelay(pdMS_TO_TICKS(300));

        uint32_t crc_run = 0;
        uint32_t got = 0;
        bool streamed = true;
        static uint8_t chunk[512];
        while (got < size) {
            service_pending_lap();   /* a race mid-update is still delivered */
            uint32_t want = size - got;
            if (want > sizeof(chunk)) want = sizeof(chunk);
            esp_err_t rret = i2c_master_read_settings(chunk, (int)want);
            if (rret != ESP_OK) {
                ESP_LOGE(TAG, "Chunk read failed at %u/%u: %s",
                         (unsigned)got, (unsigned)size, esp_err_to_name(rret));
                streamed = false;
                break;
            }
            /* The first chunk must open with the ESP image magic -
             * anything else means the stream was not up yet. */
            if (got == 0 && chunk[0] != 0xE9) {
                ESP_LOGE(TAG, "First chunk is not the image (0x%02X...) - stream was not up, retrying",
                         chunk[0]);
                streamed = false;
                break;
            }
            err = esp_ota_write(ota, chunk, want);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
                streamed = false;
                break;
            }
            crc_run = esp_rom_crc32_le(crc_run, chunk, want);
            got += want;
            if ((got & 0xFFFF) < 512) {   /* ~every 64 KB */
                ESP_LOGI(TAG, "Pull %u/%u bytes (%u%%)",
                         (unsigned)got, (unsigned)size,
                         (unsigned)((got * 100) / size));
            }
        }

        bool applied = false;
        if (!streamed) {
            esp_ota_abort(ota);
        } else {
            err = esp_ota_end(ota);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
            } else if (crc_run != crc) {
                ESP_LOGE(TAG, "Image crc mismatch: got 0x%08X, expected 0x%08X",
                         (unsigned)crc_run, (unsigned)crc);
            } else {
                err = esp_ota_set_boot_partition(upd);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "set_boot_partition failed: %s", esp_err_to_name(err));
                } else {
                    applied = true;
                }
            }
        }

        if (applied) {
            i2c_master_ota_done(1);
            ESP_LOGI(TAG, "Detector update applied - rebooting into %s", upd->label);
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();   /* unreachable */
        }
        /* Failed attempt: discard the partial write; the next attempt
         * restarts the base's stream from offset 0. */
        esp_ota_abort(ota);
    }

    i2c_master_ota_done(0);
    ESP_LOGE(TAG, "Detector update failed after 3 attempts");
}

/* Main task: processes lap events and sends I2C messages */
/* Race staging: forward one visible car to the base (2 s cadence). */
static void presence_send_cb(const uint8_t *mac, const char *name, int8_t rssi, void *arg)
{
    (void)arg;
    i2c_master_send_presence(mac, name ? name : "", rssi);
}
static void detector_task(void *arg)
{
    (void)arg;
    uint32_t last_heartbeat = 0;
    uint32_t last_presence = 0;
    uint32_t last_settings_poll = 0;

    /* Set up LED */
    gpio_set_direction(GPIO_LED_DETECT, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_LED_DETECT, 0);

    /* Initialize BLE scanning */
    esp_err_t ret = ble_detect_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ble_detect_start failed: %s", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }
    ble_detect_set_scan_cb(on_scan_result, NULL);

    /* Firmware version for the v2 heartbeat (base's web UI shows it). */
    s_fw_version = esp_app_get_description()->version;

    /* Initialize lap detection */
    lap_detection_init(on_lap_detected, NULL);

    /* Initialize I2C master */
    ret = i2c_master_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_init failed: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Lap detector running");

    /* Full init succeeded - this image is alive. New OTA images boot in
     * the pending-verify state; confirm now so the bootloader doesn't
     * roll back on the next power cycle (mirrors the gyroX car). */
    esp_ota_mark_app_valid_cancel_rollback();

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

        /* Process pending lap event */
        service_pending_lap();

        /* Send heartbeat every 5 seconds - v2 carries the firmware
         * version and OTA state so the base's web UI can show them. */
        if (now_ms - last_heartbeat >= HEARTBEAT_INTERVAL_MS) {
            last_heartbeat = now_ms;
            ret = i2c_master_send_heartbeat(s_fw_version, s_ota_state);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Heartbeat send failed: %s", esp_err_to_name(ret));
            }
        }
        /* Race staging: report visible cars to the base every 2 s. */
        if (now_ms - last_presence >= 2000) {
            last_presence = now_ms;
            lap_detection_for_visible(presence_send_cb, NULL);
        }

        /* Poll the base station's settings register (1 Hz). v2 frame:
         * sensitivity level + detector-update flag/size/crc. The frame
         * parse is rotation-tolerant (the fifo's byte alignment across
         * transactions is not guaranteed). While an update pull is
         * running this poll is skipped - the fifo serves image bytes. */
        if (!s_pulling && now_ms - last_settings_poll >= SETTINGS_POLL_MS) {
            last_settings_poll = now_ms;
            uint8_t reg[LAP_I2C_REG_LEN] = {0};
            esp_err_t rret = i2c_master_read_settings(reg, sizeof(reg));
            if (rret == ESP_OK) {
                                                static uint32_t s_parse_fail = 0;
                bool found = false;
                /* Rotation-tolerant v2 parse: find the magic, then check
                 * the frame's xor over the following 12 bytes. The
                 * magic+format adjacency only occurs in the true
                 * alignment, so no false positives are possible. */
                for (int o = 0; o < LAP_I2C_REG_LEN; o++) {
                    uint8_t magic = reg[o];
                    uint8_t fmt = reg[(o + 1) % LAP_I2C_REG_LEN];
                    if (magic != LAP_I2C_REG_MAGIC || fmt != LAP_I2C_REG_FMT) continue;
                    uint8_t x = 0;
                    for (int k = 0; k < 12; k++) x ^= reg[(o + k) % LAP_I2C_REG_LEN];
                    if (x != reg[(o + 12) % LAP_I2C_REG_LEN]) continue;
                    found = true;

                    uint8_t lvl = reg[(o + 2) % LAP_I2C_REG_LEN];
                    uint8_t upd = reg[(o + 3) % LAP_I2C_REG_LEN];
                    uint32_t usize = (uint32_t)reg[(o + 4) % LAP_I2C_REG_LEN] |
                                     ((uint32_t)reg[(o + 5) % LAP_I2C_REG_LEN] << 8) |
                                     ((uint32_t)reg[(o + 6) % LAP_I2C_REG_LEN] << 16) |
                                     ((uint32_t)reg[(o + 7) % LAP_I2C_REG_LEN] << 24);
                    uint32_t ucrc = (uint32_t)reg[(o + 8) % LAP_I2C_REG_LEN] |
                                    ((uint32_t)reg[(o + 9) % LAP_I2C_REG_LEN] << 8) |
                                    ((uint32_t)reg[(o + 10) % LAP_I2C_REG_LEN] << 16) |
                                    ((uint32_t)reg[(o + 11) % LAP_I2C_REG_LEN] << 24);
                    if (lvl >= LAP_SENS_MIN && lvl <= LAP_SENS_MAX) {
                        lap_detection_set_sensitivity(lvl);   /* no-op if unchanged */
                    }
                    if (upd && usize > 0) {
                        s_upd_pending = true;
                        s_upd_size = usize;
                        s_upd_crc = ucrc;
                    }
                    break;
                }
                if (!found) {
                    s_parse_fail++;
                    if (s_parse_fail == 1 || (s_parse_fail % 300) == 0) {
                        ESP_LOGW(TAG, "no valid reg frame: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                                 reg[0], reg[1], reg[2], reg[3], reg[4], reg[5],
                                 reg[6], reg[7], reg[8], reg[9], reg[10], reg[11], reg[12]);
                    }
                }
            } else {
                static uint32_t s_poll_fails = 0;
                s_poll_fails++;
                if (s_poll_fails % 5 == 0) {
                    ESP_LOGW(TAG, "Settings poll failed x%u: %s",
                             (unsigned)s_poll_fails, esp_err_to_name(rret));
                }
            }
        }

        /* Detector-update pull: the base has staged a new image for us.
         * Runs to completion inline (laps are serviced between chunks);
         * the register poll above is gated off while it runs. */
        if (s_upd_pending && !s_pulling) {
            s_upd_pending = false;
            s_ota_state = 1;
            s_pulling = true;
            detector_pull_update(s_upd_size, s_upd_crc);
            s_pulling = false;
            s_ota_state = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(20));  /* 50 Hz main loop */
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Lap Detector starting (ESP32-S3)");

    nvs_safe_init();

    /* Create semaphore for lap event signaling */
    s_lap_semaphore = xSemaphoreCreateBinary();
    if (s_lap_semaphore == NULL) {
        ESP_LOGE(TAG, "Failed to create lap semaphore");
        return;
    }

    /* Start the detector task */
    xTaskCreate(detector_task, "detector", 4096, NULL, 5, NULL);
}