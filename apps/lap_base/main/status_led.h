#ifndef LAP_BASE_STATUS_LED_H
#define LAP_BASE_STATUS_LED_H

#include <stdint.h>

/* Single WS2812B status LED on GPIO6 (XIAO ESP32-S3 D5), driven with the
 * same RMT + copy-encoder scheme as the gyroX LED rail (proven timing:
 * 8 MHz ticks, GRB order, ~300 us latch).
 *
 * Blue (status_led_set(0, 0, 255)) = device is on. One-shot pulses
 * crossfade from the steady color to the pulse color and back - call
 * status_led_pulse() on an event and status_led_service() from a
 * periodic loop (~20 Hz). */

void status_led_init(void);
void status_led_set(uint8_t r, uint8_t g, uint8_t b);

/* Start a non-blocking pulse: over duration_ms the LED crossfades from
 * the steady color to (r, g, b) and back (sin^2 eased - no hard edges).
 * Fire-and-forget; a new pulse preempts a running one. */
void status_led_pulse(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms);

/* Advance any running pulse; call from a periodic loop (~20 Hz). Also
 * restores the steady color when a pulse window ends. */
void status_led_service(void);

#endif /* LAP_BASE_STATUS_LED_H */