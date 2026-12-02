#ifndef LAP_BASE_STATUS_LED_H
#define LAP_BASE_STATUS_LED_H

#include <stdint.h>

/* Single WS2812B status LED on GPIO6 (XIAO ESP32-S3 D5), driven with the
 * same RMT + copy-encoder scheme as the gyroX LED rail (proven timing:
 * 8 MHz ticks, GRB order, ~300 us latch). Blue = device is on; use
 * status_led_set() for future status colors. */

void status_led_init(void);
void status_led_set(uint8_t r, uint8_t g, uint8_t b);

#endif /* LAP_BASE_STATUS_LED_H */