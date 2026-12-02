#ifndef LAP_DETECTION_H
#define LAP_DETECTION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RSSI-based lap detection state machine.
 *
 * Tracks multiple cars independently by BLE MAC address.
 * Each car has its own state machine: IDLE -> APPROACHING -> AT_LINE -> DEPARTING
 * When a car departs (RSSI falls below THRESHOLD_CLOSE), a lap is complete.
 */

/* RSSI thresholds (dBm) - a hysteresis PAIR, not a single tripwire.
 * A pass STARTS when the filtered RSSI rises above LAP_RSSI_ENTER and
 * ENDS when it falls below LAP_RSSI_EXIT. The wide gap prevents the
 * boundary chatter you get when RSSI noise (+/-3-5 dB) sits on one hard
 * threshold (the car flapping IDLE->APPROACHING->complete every ~2 s).
 *
 * Tuned for FIELD use (open track): passes at moderate distance from the
 * detector must still cross ENTER. In the workshop peaks hit -40s; on a
 * track the peak depends on how far the car passes from the antenna -
 * if detector logs show real passes with NO "approaching" line, lower
 * ENTER by a few dB. EXIT must stay well below ENTER (hysteresis gap)
 * and below the "car parked at the other end of the track" level. */
#define LAP_RSSI_ENTER   -72   /* car is arriving at the line */
#define LAP_RSSI_EXIT    -82   /* car has cleared the line */

/* Timing */
#define LAP_MIN_LAP_MS   2000  /* Minimum lap time to ignore double-triggers */
#define LAP_SAMPLE_HZ    50    /* RSSI sample rate */
#define LAP_CAR_EXPIRE_MS 5000 /* Car expires from tracking after this long without RSSI */

/* Lap detection event callback */
typedef void (*lap_event_cb_t)(const uint8_t *mac,
                               const char *name,
                               uint32_t lap_time_ms,
                               void *arg);

/* Initialize the lap detection module. */
void lap_detection_init(lap_event_cb_t cb, void *arg);

/* Process a new RSSI reading for a car. Call from the BLE scan callback.
 * mac: 6-byte BLE MAC address
 * rssi: current RSSI in dBm
 * name: car device name (up to 20 chars, null-padded)
 * now_ms: current system uptime in milliseconds */
void lap_detection_update(const uint8_t *mac, int8_t rssi,
                          const char *name, uint32_t now_ms);

/* Get the number of cars currently being tracked. */
int lap_detection_get_car_count(void);

/* Get the latest lap time for a specific car (milliseconds). */
uint32_t lap_detection_get_last_lap(const uint8_t *mac);

#ifdef __cplusplus
}
#endif

#endif /* LAP_DETECTION_H */