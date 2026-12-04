/* lap_base - ESP32 #2 (Base Station / Phone Handler)
 *
 * Receives lap events from ESP32 #1 (Lap Detector) over I2C,
 * stores them per-car, and serves them to phones via BLE GATT.
 *
 * Wire from ESP32 #1:
 *   D0 (GPIO 2/SDA) <- D0 (GPIO 2/SDA)
 *   D1 (GPIO 3/SCL) <- D1 (GPIO 3/SCL)
 *   GND             <- GND
 */

#include "ble_lap.h"
#include "i2c_slave.h"
#include "lap_store.h"
#include "race.h"
#include "battery.h"
#include "status_led.h"

#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <esp_ota_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>

static const char *TAG = "LAP_BASE";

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

/* GPIO for phone-connected LED */
#define GPIO_LED_CONNECTED GPIO_NUM_4   /* XIAO ESP32-S3 D3 (GPIO3/D2 is a strapping pin - avoided) */

/* I2C slave callback: called when a lap is detected from ESP32 #1 */
static void on_i2c_lap(const uint8_t *mac,
                       const char *name,
                       uint32_t lap_time_ms)
{
    /* Staging produces arrival passes, not laps - during ARMING and
     * COUNTDOWN suppress the practice pipeline (LED, store, notify,
     * callout) so a parked car never reads as a lap. */
    if (race_suppress_laps()) {
        race_on_lap((const uint8_t *)mac, name, lap_time_ms);
        return;
    }
    /* Lap confirmed: one quick green flash on the status LED (~300 ms,
     * crossfaded in and out of the steady blue - soft edges, still snappy). */
    status_led_pulse(0, 255, 0, 300);

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    /* Proper hex mac for the store key and the page - matches the race
     * standings mac format (raw bytes as a string never line up). */
    char mac_str[13];
    for (int k = 0; k < 6; k++) snprintf(&mac_str[k * 2], 3, "%02X", mac[k]);
    mac_str[12] = 0;
    /* Store the lap in the per-car rolling buffer */
    lap_store_add(mac_str, name, now_ms, lap_time_ms);

    /* Race mode: update standings if a race is running. */
    race_on_lap((const uint8_t *)mac, name, lap_time_ms);

    /* Get the car's lap number for notification */
    int race_lap = race_lap_for(mac);
    uint32_t race_time = race_time_for(mac);
    const car_lap_store_t *car = lap_store_get_car(mac_str);
    uint32_t lap_number = car ? car->total_laps : 0;

    /* Notify connected phone via BLE GATT */
    esp_err_t ret = ble_lap_notify_lap(name, mac_str,
                                       lap_number, lap_time_ms, race_lap, race_time);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "ble_lap_notify_lap failed: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Lap: %s lap #%d = %d ms",
             name ? name : "unknown", lap_number, lap_time_ms);
}

/* I2C slave callback: called when clear is requested */
static void on_i2c_clear(void)
{
    lap_store_clear();
    ESP_LOGI(TAG, "All lap data cleared via I2C");
}

/* Main task: processes I2C commands */
static void base_task(void *arg)
{
    (void)arg;

    /* Set up LED */
    gpio_set_direction(GPIO_LED_CONNECTED, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_LED_CONNECTED, 0);

    /* Initialize I2C slave */
    esp_err_t ret = i2c_slave_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_slave_init failed: %s", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }
    i2c_slave_set_lap_cb(on_i2c_lap);
    i2c_slave_set_presence_cb(race_on_presence);
    i2c_slave_set_clear_cb(on_i2c_clear);

    /* Initialize lap store */
    lap_store_init();

    /* Initialize BLE GATT server */
    race_init();
    race_set_notify(ble_lap_notify_data);
    ret = ble_lap_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ble_lap_start failed: %s", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Lap base station running");

    /* Full init succeeded - this image is alive. New OTA images boot in
     * the pending-verify state; confirm now so the bootloader doesn't
     * roll back on the next power cycle (mirrors the gyroX car). */
    esp_ota_mark_app_valid_cancel_rollback();

    while (1) {
        /* Process any pending I2C commands */
        esp_err_t iret = i2c_slave_process();
        race_process();
        if (iret == ESP_OK) {
            /* Command was processed - could blink LED here */
        }

        /* Update LED based on BLE connection state */
        gpio_set_level(GPIO_LED_CONNECTED, ble_lap_is_running() ? 1 : 0);

        /* Advance the status-LED pulse (if one is running) */
        status_led_service();

        /* Idle-listener watchdog: free slots held by zombie connections */
        ble_lap_service();

        vTaskDelay(pdMS_TO_TICKS(50));  /* 20 Hz main loop */
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Lap Base Station starting (ESP32-S3)");

    nvs_safe_init();

    /* Status LED: blue = device is on; laps pulse it green for ~300 ms */
    status_led_init();
    status_led_set(0, 0, 255);

    /* Battery monitor: 220k/220k divider on D8, refreshed every 30 s */
    battery_init();

    /* Start the base station task */
    xTaskCreate(base_task, "base", 4096, NULL, 5, NULL);
}