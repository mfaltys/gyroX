/* gyroX - expansion port manager (see port_implementation.md)
 *
 * Owns the XTRA CH pad and swaps drivers on it live:
 *   Off    - pad parked as input with pull-down
 *   Lights - WS2812B rail on RMT (leds.c)
 *   GPS    - UART1 NMEA input + telemetry (gps.c)
 *
 * Mode comes from s_cfg (NVS) and is applied through the same config ->
 * save -> apply-hook flow as every other setting. A rejected mode leaves
 * the previously running driver in place. The pad itself is compile-time:
 * every carrier PCB routes XTRA CH to GPIO_PORT_SIG, so there is no
 * runtime pin setting anymore. */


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
    (void)mode;   /* the only routed port pin (GPIO18) suits every mode */
    if (gpio < 0 || gpio > 45) {
        set_err("GPIO %d is out of range", (int)gpio);
        return false;
    }

    /* ESP32-C6 carrier PCB: pins that are strapped, reserved, or already
     * routed to something else on this board. Only checked defensively -
     * the port pin is compile-time, so this sees exactly one value. */
    if (gpio == 12 || gpio == 13) { set_err("GPIO%d is the USB-Serial-JTAG pins", (int)gpio); return false; }
    if (gpio == 16 || gpio == 17) { set_err("GPIO%d is the flashing UART (UART0)", (int)gpio); return false; }
    if (gpio == 8 || gpio == 9 || gpio == 15) { set_err("GPIO%d is a strapping pin on C6", (int)gpio); return false; }
    if (gpio >= 24) { set_err("GPIO%d belongs to the in-package flash", (int)gpio); return false; }
    if (gpio == GPIO_PWM_IN) { set_err("GPIO%d is the receiver input", (int)gpio); return false; }
    if (gpio == GPIO_SERVO_OUT) { set_err("GPIO%d is the servo output", (int)gpio); return false; }
    if (gpio == GPIO_BOOT_BTN) { set_err("GPIO%d is the button", (int)gpio); return false; }
    if (gpio >= GPIO_GYRO_INT1 && gpio <= GPIO_GYRO_CS) {
        set_err("GPIO%d is the BMI323 SPI bus / interrupt", (int)gpio);
        return false;
    }
    return true;
}

/* Park a released pad as a safe input. The console UART pads are skipped:
 * resetting them would kill the serial log (UART0 on GPIO16/17, shared with
 * the external auto-reset flasher). */
static void park_pad(int32_t pin)
{
    const int console_tx = 16, console_rx = 17;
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

    if (want != PORT_OFF && want != PORT_LIGHTS && want != PORT_GPS) {
        ESP_LOGW(TAG, "Saved port mode %d not implemented - using Lights", (int)want);
        want = PORT_LIGHTS;
        s_cfg.xtra_mode = (int32_t)want;
        config_save();
    }

    /* The carrier PCB routes exactly one spare IO to the XTRA CH header, so
     * the pad is compile-time (GPIO_PORT_SIG) - only the mode is a setting. */
    snprintf(s_err, sizeof(s_err), "ok");
    if (port_start(want, GPIO_PORT_SIG) == ESP_OK) {
        s_mode = want;
        s_pin = GPIO_PORT_SIG;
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

    if (want == s_mode) {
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

    port_teardown();
    esp_err_t err = port_start(want, GPIO_PORT_SIG);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Port switch to mode %d on GPIO%d failed: %s",
                 (int)want, (int)GPIO_PORT_SIG, port_last_error());
        return err;
    }
    s_mode = want;
    s_pin = GPIO_PORT_SIG;
    ESP_LOGI(TAG, "Port: mode=%d pin=GPIO%d", (int)s_mode, (int)s_pin);
    return ESP_OK;
}

port_mode_t port_get_mode(void) { return s_mode; }
int32_t port_get_pin(void) { return s_pin; }
const char *port_last_error(void) { return s_err; }