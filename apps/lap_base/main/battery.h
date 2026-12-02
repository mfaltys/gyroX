#ifndef LAP_BASE_BATTERY_H
#define LAP_BASE_BATTERY_H

#include <stdint.h>

/* Battery voltage monitor on GPIO7 (XIAO ESP32-S3 D8).
 *
 * Hardware: 220k/220k divider from battery+ to the pin (ratio 1:2), so the
 * pin sees Vbat/2 (1.5-2.1 V for a 1S Li-ion - safe for the ADC). The
 * firmware multiplies the calibrated reading back up.
 *
 * Sampling: averaged oneshot reads (the 110k Thevenin source impedance is
 * high for the ADC's sample cap, so inter-sample gaps let it recharge),
 * cached and refreshed every 30 s by a low-priority task - battery voltage
 * moves slowly and GATT read callbacks should stay snappy.
 *
 * Hardware tip: a 100 nF cap from the divider tap to GND firms up the
 * readings; the firmware averaging works without it. */

void battery_init(void);
uint32_t battery_get_mv(void);   /* cached battery millivolts (0 = not read yet) */

#endif /* LAP_BASE_BATTERY_H */