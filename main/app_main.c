/* gyroX - RC car gyro for Seeed XIAO ESP32C3 + MPU-6050
 *
 * Sits between an ELRS PWM receiver and the steering servo:
 *   RX PWM -> gyro correction -> servo PWM
 *
 * Boot button (GPIO 9 on XIAO ESP32C3) while driving:
 *   Short tap -> toggle gyro correction off/on (it always starts ON)
 *   Hold ~3 s -> Wi-Fi AP + web UI for configuring gyro settings (one-shot;
 *                gone again after a power cycle unless held again)
 * A quick servo tweak plays as a physical cue when the AP comes up ("you can
 * release the button") and when the gyro is switched back on.
 *
 * GPIO 9 is a strapping pin: holding it AT power-up/reset puts the chip into
 * ROM download mode (that is the flash gesture), so the button can only be
 * sampled once the app is running.
 */

#include "config.h"
#include "gyro.h"
#include "pwm_in.h"
#include "servo.h"
#include "mixing.h"
#include "web.h"
#include "ble.h"
#include "port.h"
#include "gps.h"
#include "leds.h"

#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "GYROX";
static volatile bool s_web_started = false;

/* Boot button: the XIAO boot button pulls GPIO 9 to GND. GPIO 9 is a
 * strapping pin (low at reset = ROM download mode), so it is only sampled
 * AFTER the app is running:
 *   - a press shorter than WEB_BTN_HOLD_MS (and at least WEB_BTN_TAP_MIN_MS,
 *     bounce filtering) toggles gyro correction on/off;
 *   - a continuous hold of WEB_BTN_HOLD_MS starts the AP + web UI and plays
 *     the confirmation tweak so the user knows they can release.
 * Drive mode is never delayed - the mixer keeps running while the button is
 * watched, and the hold may happen at any time after boot. */
static void button_task(void *arg)
{
    (void)arg;
    uint32_t held_ms = 0;
    bool was_down = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(WEB_BTN_POLL_MS));
        bool down = (gpio_get_level(GPIO_BOOT_BTN) == 0);

        if (down) {
            held_ms += WEB_BTN_POLL_MS;
            if (held_ms >= WEB_BTN_HOLD_MS && !s_web_started) {
                s_web_started = true;
                ESP_LOGI(TAG, "Boot button held %d ms - starting web UI", (int)WEB_BTN_HOLD_MS);
                web_start();
                /* Physical cue: AP is up, the button can be released. */
                mixing_tweak(false);
                ESP_LOGI(TAG, "Web UI mode active - you can release the button");
                vTaskDelete(NULL);   /* one-shot: AP stays up until power cycle */
            }
            was_down = true;
        } else if (was_down) {
            was_down = false;
            if (held_ms >= WEB_BTN_TAP_MIN_MS && held_ms < WEB_BTN_HOLD_MS) {
                bool on = !mixing_get_state()->gyro_on;
                mixing_set_gyro(on);
            }
            held_ms = 0;
        }
    }
}

static void mixing_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10)); /* 100 Hz control loop */
        mixing_update();
        /* GPS max-G capture runs off the same 100 Hz cadence: the newest
         * |a| sample is already fresh from mixing_update()'s gyro_read(). */
        if (port_get_mode() == PORT_GPS) {
            gps_feed_accel(gyro_accel_g());
        }
        /* Lights: brake detection + zone composer at 100 Hz. The composer
         * only transmits when the composed image changes, so this is cheap
         * while cruising. */
        if (port_get_mode() == PORT_LIGHTS) {
            float xyz[3];
            gyro_accel_snapshot(xyz);
            leds_feed_accel(xyz[0], xyz[1], xyz[2]);
            leds_service();
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "gyroX starting (ESP-IDF target: esp32c3)");

    config_load();

    /* Gyro: init + calibrate if we have no saved offset (car must be still).
     * If the MPU-6050 is missing/unwired we keep running without gyro
     * correction instead of crashing - servo still follows the receiver. */
    if (gyro_init() == ESP_OK) {
        if (s_cfg.gyro_z_offset == 0.0f) {
            ESP_LOGW(TAG, "No gyro offset in NVS - calibrating now, keep the car still!");
            gyro_calibrate(GYRO_CAL_SAMPLES);
        }
    } else {
        ESP_LOGE(TAG, "MPU-6050 not found - running WITHOUT gyro correction");
        ESP_LOGE(TAG, "Check wiring: SDA=XIAO D5 (GPIO%d), SCL=XIAO D4 (GPIO%d), AD0->GND, VCC, GND",
                 (int)GPIO_I2C_SDA, (int)GPIO_I2C_SCL);
    }

    pwm_in_init(GPIO_PWM_IN);
    servo_init();
    mixing_init();

    port_init();   /* expansion port: WS2812B rail and/or GPS per saved mode */

    xTaskCreate(mixing_task, "mixing", 3072, NULL, 6, NULL);
    /* (mixing_task also feeds the GPS max-G capture at 100 Hz) */

    /* BLE: always-on config + OTA channel. Stopped when the AP comes up,
     * restarted on next power cycle. */
    ble_start();

    /* Web UI: hold the boot button ~3 s AFTER power-up. GPIO 9 is a strapping
     * pin (low at reset = ROM download mode), so it cannot be sampled at
     * reset; the button task watches it from here on. Drive mode is never
     * delayed, and the hold may happen at any time after boot. */
    gpio_set_direction(GPIO_BOOT_BTN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_BOOT_BTN, GPIO_PULLUP_ONLY);
    xTaskCreate(button_task, "btn", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "Hold boot button %d s after power-up for the web UI",
             (int)(WEB_BTN_HOLD_MS / 1000));

    /* Bootloader rollback support: a freshly OTA'd image boots as
     * "pending verify" and must be confirmed healthy, or the next reboot
     * falls back to the previous slot. All core init above succeeded
     * (config, gyro, PWM, servo, mixer, LEDs, BLE), so this image is
     * good - confirm it now. Deliberately NOT delayed: a quick battery
     * swap inside a grace window would otherwise trigger a spurious
     * rollback (pending-verify state survives power loss in otadata). */
    esp_ota_mark_app_valid_cancel_rollback();

    while (1) {
        /* Flush throttled config commits - a burst of UI changes collapses
         * to at most one NVS flash write per interval (see config.c). */
        config_save_pending_service();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
