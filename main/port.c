/* gyroX - expansion port manager (see port_implementation.md)
 *
 * Owns the XTRA CH pad and swaps drivers on it live:
 *   Off    - pad parked as input with pull-down
 *   Lights - WS2812B rail on RMT (leds.c)
 *   GPS    - UART1 NMEA input + telemetry (gps.c)
 *
 * Mode and pin come from s_cfg (NVS) and are applied through the same
 * config -> save -> apply-hook flow as every other setting. A rejected
 * pin/mode combination leaves the previously running driver in place. */

#include "port.h"
#include "leds.h"
#include "gps.h"
#include "config.h"

#include <stdio.h>
#include <stdarg.h>
#include <esp_log.h>
#include <esp_err.h>
#include <driver/gpio.h>

static const char *TAG = "PORT";

static port_mode_t s_mode = PORT_OFF;
static int32_t s_pin = -1;
static char s_err[96] = "ok";

static void set_err(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_err, sizeof(s_err), fmt, ap);
    va_end(ap);
}

bool port_pin_valid(int32_t gpio, port_mode_t mode)
{
    if (gpio < 0 || gpio > 45) {
        set_err("GPIO %d is out of range", (int)gpio);
        return false;
    }

#if defined(CONFIG_IDF_TARGET_ESP32C6)
    /* ESP32-C6 rules (refine per-PCB when the carrier lands): */
    if (gpio == 12 || gpio == 13) { set_err("GPIO%d is the USB-Serial-JTAG pins", (int)gpio); return false; }
    if (gpio == 16 || gpio == 17) { set_err("GPIO%d is the flashing UART (UART0)", (int)gpio); return false; }
    if (gpio == 8 || gpio == 9 || gpio == 15) { set_err("GPIO%d is a strapping pin on C6", (int)gpio); return false; }
    if (gpio >= 24) { set_err("GPIO%d belongs to the in-package flash", (int)gpio); return false; }
    /* GPIO4-7 are the wired JTAG pins - usable but discouraged. */
#else
    /* XIAO ESP32-C3: pins that are in use, strapped, or not on the header */
    if (gpio == GPIO_I2C_SDA || gpio == GPIO_I2C_SCL) { set_err("GPIO%d is the MPU-6050 I2C bus", (int)gpio); return false; }
    if (gpio == GPIO_SERVO_OUT) { set_err("GPIO%d is the servo output", (int)gpio); return false; }
    if (gpio == GPIO_PWM_IN) { set_err("GPIO%d is the receiver input", (int)gpio); return false; }
    if (gpio == GPIO_BOOT_BTN) { set_err("GPIO%d is the boot button", (int)gpio); return false; }
    if (gpio >= 11 && gpio <= 17) { set_err("GPIO%d belongs to the SPI flash", (int)gpio); return false; }
    if (gpio == 18 || gpio == 19) { set_err("GPIO%d is the USB data pin", (int)gpio); return false; }
    if (gpio == 20) { set_err("GPIO%d is the console RX", (int)gpio); return false; }
    if (gpio == 2) { set_err("GPIO%d is a strapping pin - pick another", (int)gpio); return false; }
    if (gpio == 21 && mode == PORT_GPS) {
        /* GPIO21 is UART0 console TX (and the factory LED pin): driving NMEA
         * next to log output corrupts both directions. Lights is fine. */
        set_err("GPIO21 cannot run GPS (console TX) - set the Port pin to 3/4/5 in Advanced first");
        return false;
    }
#endif
    return true;
}

/* Park a released pad as a safe input. The console UART pads are skipped:
 * resetting them would kill the serial log. */
static void park_pad(int32_t pin)
{
#if defined(CONFIG_IDF_TARGET_ESP32C6)
    const int console_tx = 16, console_rx = 17;
#else
    const int console_tx = 21, console_rx = 20;
#endif
    if (pin < 0 || pin == console_tx || pin == console_rx) {
        return;
    }
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLDOWN_ONLY);
}

/* Tear down whatever is running and leave the pad parked. */
static void port_teardown(void)
{
    switch (s_mode) {
    case PORT_LIGHTS:
        leds_deinit();
        break;
    case PORT_GPS:
        gps_stop();
        break;
    default:
        break;
    }
    park_pad(s_pin);
    s_mode = PORT_OFF;
    s_pin = -1;
}

/* Start the requested driver on the requested pin (no state change on
 * failure - the caller keeps the running state as OFF). */
static esp_err_t port_start(port_mode_t mode, int32_t pin)
{
    switch (mode) {
    case PORT_LIGHTS:
        leds_init((gpio_num_t)pin);
        if (!leds_ready()) {
            set_err("LED RMT channel alloc failed");
            return ESP_FAIL;
        }
        return ESP_OK;
    case PORT_GPS: {
        esp_err_t e = gps_start((gpio_num_t)pin);
        if (e != ESP_OK) {
            set_err("GPS start failed (UART1 driver)");
        }
        return e;
    }
    case PORT_OFF:
        return ESP_OK;
    default:
        set_err("Port mode %d is not implemented", (int)mode);
        return ESP_ERR_NOT_SUPPORTED;
    }
}

void port_init(void)
{
    port_mode_t want = (port_mode_t)s_cfg.xtra_mode;
    int32_t pin = s_cfg.xtra_pin;

    if (want != PORT_OFF && want != PORT_LIGHTS && want != PORT_GPS) {
        ESP_LOGW(TAG, "Saved port mode %d not implemented - using Lights", (int)want);
        want = PORT_LIGHTS;
        pin = DEF_XTRA_PIN;
    }
    if (!port_pin_valid(pin, want)) {
        ESP_LOGW(TAG, "Saved port pin %d rejected (%s) - using Lights on GPIO%d",
                 (int)pin, port_last_error(), (int)DEF_XTRA_PIN);
        want = PORT_LIGHTS;
        pin = DEF_XTRA_PIN;
        s_cfg.xtra_mode = (int32_t)want;
        s_cfg.xtra_pin = pin;
        config_save();
    }

    snprintf(s_err, sizeof(s_err), "ok");
    if (port_start(want, pin) == ESP_OK) {
        s_mode = want;
        s_pin = pin;
        ESP_LOGI(TAG, "Port: mode=%d pin=GPIO%d", (int)s_mode, (int)s_pin);
    } else {
        ESP_LOGE(TAG, "Port start failed (%s) - port disabled", port_last_error());
        s_mode = PORT_OFF;
        s_pin = -1;
    }
}

esp_err_t port_apply(void)
{
    port_mode_t want = (port_mode_t)s_cfg.xtra_mode;
    int32_t want_pin = s_cfg.xtra_pin;

    if (want == s_mode && want_pin == s_pin) {
        /* Nothing to switch. A Lights-mode color/brightness change reaches
         * the rail through the mixing task's 100 Hz leds_service() within
         * one control tick - deliberately NOT pushed from here: this runs
         * in the BLE/HTTP task, and touching the RMT channel from there is
         * what wedged the host task mid-ATT-write. */
        return ESP_OK;
    }

    if (want != PORT_OFF && want != PORT_LIGHTS && want != PORT_GPS) {
        set_err("Port mode %d is not implemented", (int)want);
        return ESP_ERR_INVALID_ARG;
    }
    if (!port_pin_valid(want_pin, want)) {
        return ESP_ERR_INVALID_ARG;   /* reason already set */
    }

    port_teardown();
    esp_err_t err = port_start(want, want_pin);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Port switch to mode %d on GPIO%d failed: %s",
                 (int)want, (int)want_pin, port_last_error());
        return err;
    }
    s_mode = want;
    s_pin = want_pin;
    ESP_LOGI(TAG, "Port: mode=%d pin=GPIO%d", (int)s_mode, (int)s_pin);
    return ESP_OK;
}

port_mode_t port_get_mode(void) { return s_mode; }
int32_t port_get_pin(void) { return s_pin; }
const char *port_last_error(void) { return s_err; }