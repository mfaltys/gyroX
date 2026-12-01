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

static SemaphoreHandle_t s_lap_semaphore = NULL;
static uint8_t s_lap_mac[6];
static char s_lap_name[21] = {0};
static uint32_t s_lap_time_ms = 0;
static bool s_lap_pending = false;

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

/* Main task: processes lap events and sends I2C messages */
static void detector_task(void *arg)
{
    (void)arg;
    uint32_t last_heartbeat = 0;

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

    /* Initialize lap detection */
    lap_detection_init(on_lap_detected, NULL);

    /* Initialize I2C master */
    ret = i2c_master_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_init failed: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Lap detector running");

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

        /* Process pending lap event */
        if (s_lap_pending && xSemaphoreTake(s_lap_semaphore, 0) == pdTRUE) {
            s_lap_pending = false;

            /* Flash LED */
            gpio_set_level(GPIO_LED_DETECT, 1);

            /* Send I2C LAP_DETECTED */
            ret = i2c_master_send_lap_detected(s_lap_mac, s_lap_name,
                                               s_lap_time_ms);
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Sent I2C lap: %s, %d ms",
                         s_lap_name[0] ? s_lap_name : "unknown",
                         s_lap_time_ms);
            }

            /* Turn off LED after brief flash */
            vTaskDelay(pdMS_TO_TICKS(100));
            gpio_set_level(GPIO_LED_DETECT, 0);
        }

        /* Send heartbeat every 5 seconds */
        if (now_ms - last_heartbeat >= HEARTBEAT_INTERVAL_MS) {
            last_heartbeat = now_ms;
            ret = i2c_master_send_heartbeat();
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Heartbeat send failed: %s", esp_err_to_name(ret));
            }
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