#ifndef GYROX_PORT_H
#define GYROX_PORT_H

#include <driver/gpio.h>
#include <stdbool.h>
#include <stdint.h>

/*
 * gyroX expansion port ("XTRA CH") - one shared IO, user-selected function.
 *
 * The carrier board routes a single spare pin to a servo-style 3-pin header
 * (GND / 5V / SIG). The three candidate functions are mutually exclusive
 * users of the pad, so the user picks ONE per board (persisted in NVS) and
 * the port manager swaps drivers live: WS2812B lights (RMT) or GPS NMEA
 * input (UART1). Mode 3 (throttle) is reserved, not implemented.
 *
 * See port_implementation.md for the full design.
 */
typedef enum {
    PORT_OFF = 0,
    PORT_LIGHTS = 1,
    PORT_GPS = 2,
    PORT_THROTTLE = 3,   /* reserved - rejected until implemented */
} port_mode_t;

/* Boot: apply s_cfg.xtra_mode + s_cfg.xtra_pin. An invalid saved combination
 * falls back to Lights on the default pin (and rewrites NVS so the UI stays
 * consistent with what actually runs). */
void port_init(void);

/* Live-apply s_cfg -> running port (diffs against the running state; no-op
 * when nothing changed). Returns ESP_ERR_INVALID_ARG with a human-readable
 * reason in port_last_error() when the pin/mode combination is rejected -
 * the running configuration keeps working in that case. Also re-pushes the
 * LED state when Lights mode is already active (color/brightness changes). */
esp_err_t port_apply(void);

port_mode_t port_get_mode(void);   /* what is actually running right now */
int32_t port_get_pin(void);        /* running pin, -1 while OFF          */
bool port_pin_valid(int32_t gpio, port_mode_t mode);
const char *port_last_error(void); /* reason for the last rejection      */

#endif /* GYROX_PORT_H */