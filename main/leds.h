#ifndef GYROX_LEDS_H
#define GYROX_LEDS_H

#include <driver/gpio.h>
#include <stdbool.h>
#include <stdint.h>

/* WS2812B rail driven with the RMT peripheral - no external components
 * needed. The rail lives on the expansion port in Lights mode, so the pin
 * is a parameter.
 *
 * Zone model: one strip, fixed roles in wire order
 *   [underglow x light_ug_n][headlights x light_head_n][taillights x light_tail_n]
 * A count of 0 disables its zone; the defaults (3/0/0) reproduce the original
 * underglow-only rail exactly.
 *
 * leds_service() composes the whole strip every call from the master
 * power/color/brightness config plus the runtime brake state, and pushes the
 * frame ONLY when it changed - at rest there is zero RMT traffic. The
 * single-unbroken-frame rule (clone LEDs desync on per-LED reset gaps, see
 * leds.c) is preserved regardless of zone count.
 *
 * Brake detection: leds_feed_accel() consumes the 100 Hz IMU axes, filters
 * the configured forward axis and latches "braking" while hard decel
 * persists. leds_test_brake() forces the tail zone bright for wiring
 * checks, master power notwithstanding. */

void leds_init(gpio_num_t pin);
void leds_apply(void);       /* recompute + push now (config changed) */
void leds_service(void);     /* per-tick composer (100 Hz loop) */
void leds_feed_accel(float ax, float ay, float az);  /* 100 Hz IMU axes, g */
void leds_test_brake(uint32_t duration_ms);  /* force brake lights (ms) */
void leds_deinit(void);
bool leds_ready(void);

/* Live brake-detector state, for the web UI setup readout. */
float leds_brake_g(void);        /* decel signal: forward accel minus the
                                  * tracked gravity projection, in g      */
bool leds_brake_active(void);    /* brake lights currently lit */

/* Forward-axis calibration: call, then push the car forward ~1 m and let
 * it roll to a stop within the 3 s window. Stores light_brake_axis. */
void leds_calibrate_fwd_start(void);
int leds_cal_state(void);   /* 0 idle, 1 capturing, 2 calibrated, 3 no push */

#endif /* GYROX_LEDS_H */