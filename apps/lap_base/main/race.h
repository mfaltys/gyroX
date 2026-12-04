#ifndef LAP_RACE_H
#define LAP_RACE_H

#include <stdint.h>
#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Race mode state machine for the lap base station.
 *
 * IDLE -> ARMING -> COUNTDOWN -> RUNNING -> FINISHING -> FINISHED
 *
 * ARMING: the field auto-builds from the Timer's presence reports (cars
 *         inside the detection window, seen within the last few seconds).
 * COUNTDOWN: three staged beeps then GO, broadcast as race events (the
 *         phone plays the tones); GO is Hub-authoritative.
 * RUNNING: crossings after each racer's launch pass count as laps. Lap 1
 *         is measured from GO; later laps crossing-to-crossing.
 * FINISHING: after the leader completes the goal (or the horn in a timed
 *         race), a window of max(60 s, 2x the leader average lap) lets
 *         the rest finish the lap they are on; then results.
 * race_finalize() ranks as-is; race_abort() discards. Non-finishers rank
 * below finishers by laps completed.
 *
 * All race events go out as JSON through the notify callback (set by
 * ble_lap at init); the callback takes ownership of the malloc'd string. */

typedef void (*race_notify_fn)(const char *json);

void race_init(void);
void race_set_notify(race_notify_fn fn);

/* From the Timer's presence reports (race staging). */
void race_on_presence(const uint8_t *mac, const char *name, int8_t rssi);

/* From the lap feed. Ignored outside COUNTDOWN/RUNNING/FINISHING. */
void race_on_lap(const uint8_t *mac, const char *name, uint32_t lap_ms);

/* Call from the main loop (~20 Hz) - drives countdown/horn/windows. */
void race_process(void);

/* Control (from the BLE ctrl handler). Return 0 on success. */
int race_setup(int laps);
int race_arm(void);
int race_start(void);
int race_remove(const uint8_t *mac);
int race_finalize(void);
int race_abort(void);
/* True while ARMING or COUNTDOWN - staging passes are not laps, so the
 * caller suppresses the practice pipeline (store, notify, callout).
 */
bool race_suppress_laps(void);

/* The racer completed race laps (or -1 when not racing) - annotates the
 * lap notifications so the page never derives lap numbers. */
int race_lap_for(const uint8_t *mac);
uint32_t race_time_for(const uint8_t *mac);

/* For the INFO read: builds the race state + staged list for the web UI.
 * Caller cJSON Delete's the returned object. */
cJSON *race_info_json(void);

#ifdef __cplusplus
}
#endif

#endif /* LAP_RACE_H */
