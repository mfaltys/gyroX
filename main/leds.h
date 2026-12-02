#ifndef GYROX_LEDS_H
#define GYROX_LEDS_H

#include <driver/gpio.h>
#include <stdbool.h>

/* WS2812B rail (LED_COUNT LEDs), driven with the RMT peripheral - no external
 * components needed. The rail lives on the expansion port in Lights mode, so
 * the pin is a parameter. State (on/off + color) comes from s_cfg.leds_*:
 * leds_init() sets up RMT and applies the saved state, leds_apply() re-pushes
 * it after config changes, leds_deinit() releases the channel for a port
 * mode/pin switch. */
void leds_init(gpio_num_t pin);
void leds_apply(void);
void leds_deinit(void);
bool leds_ready(void);

#endif /* GYROX_LEDS_H */