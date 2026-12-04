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

/* Detection sensitivity: 5 levels, settable from the base station's web
 * UI (relayed over I2C - the base serves a settings register that the
 * detector polls). Each step is 3 dB; EXIT always stays 10 dB below
 * ENTER so the hysteresis gap that prevents boundary chatter is
 * preserved at every level:
 *
 *   level 1   enter -63   exit -73   close passes only - ignores neighbors
 *   level 2   enter -66   exit -76
 *   level 3   enter -69   exit -79
 *   level 4   enter -72   exit -82   the original field-tuned default
 *   level 5   enter -75   exit -85   most sensitive - wide/far passes
 */
#define LAP_SENS_MIN      1
#define LAP_SENS_MAX      5
#define LAP_SENS_DEFAULT  4

/* Level-4 thresholds - the field-tuned default pair the runtime levels
 * are built around (init default + NVS fallback). */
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

/* Set the detection sensitivity level (clamped to 1..5). Applies on the
 * next RSSI sample - no restart needed. Persists to NVS. Returns the
 * applied level. */
int lap_detection_set_sensitivity(int level);

/* Current sensitivity level (1..5). */
int lap_detection_get_sensitivity(void);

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

/* Race staging: iterate the cars currently inside the detection
 * window (RSSI at or above the exit threshold) and invoke cb for each. */
#define LAP_PRESENCE_FRESH_MS 1500  /* presence requires a sample this fresh */
typedef void (*lap_presence_cb_t)(const uint8_t *mac, const char *name, int8_t rssi, void *arg);
void lap_detection_for_visible(lap_presence_cb_t cb, void *arg);

#ifdef __cplusplus
}
#endif

#endif /* LAP_DETECTION_H */