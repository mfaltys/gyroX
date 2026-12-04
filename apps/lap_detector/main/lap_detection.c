/* lap_detector - RSSI-based lap detection algorithm.
 *
 * Tracks multiple cars independently by BLE MAC address.
 * State machine per car: IDLE -> APPROACHING -> AT_LINE -> DEPARTING
 */

#include "lap_detection.h"

#include <string.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>

static const char *TAG = "LAP_DETECT";

static lap_event_cb_t s_event_cb = NULL;
static void *s_event_cb_arg = NULL;

#define MAX_TRACKED_CARS 8

typedef enum {
    CAR_STATE_IDLE,
    CAR_STATE_APPROACHING,
    CAR_STATE_AT_LINE,
    CAR_STATE_DEPARTING,
} car_state_t;

typedef struct {
    uint8_t  mac[6];
    char     name[21];
    car_state_t state;
    int8_t   last_rssi;
    int8_t   filt_rssi;           /* EWMA-smoothed RSSI */
    bool     filt_valid;
    int8_t   peak_rssi;
    uint32_t peak_ms;             /* When the closest approach happened */
    uint32_t last_cross_ms;       /* Pass-event time of the previous lap */
    uint32_t last_seen_ms;
    uint32_t last_lap_time_ms;
    uint32_t lap_count;
    bool     has_crossed;         /* At least one pass recorded */
    bool     active;
} car_track_t;

static car_track_t s_cars[MAX_TRACKED_CARS];

/* Runtime detection thresholds - moved from compile-time #defines so the
 * sensitivity level can be adjusted at runtime (web UI -> base -> I2C ->
 * here). Initialized to the field-tuned level-4 pair; NVS may override
 * in lap_detection_init(). */
static int8_t s_enter_rssi = LAP_RSSI_ENTER;
static int8_t s_exit_rssi  = LAP_RSSI_EXIT;
static int    s_sensitivity = LAP_SENS_DEFAULT;

/* Sensitivity table: index 0 unused so level N indexes directly. Each
 * step is 3 dB; EXIT stays 10 dB below ENTER at every level. */
static const int8_t LAP_SENS_ENTER[LAP_SENS_MAX + 1] = { 0, -63, -66, -69, -72, -75 };

static int find_car(const uint8_t *mac)
{
    for (int i = 0; i < MAX_TRACKED_CARS; i++) {
        if (s_cars[i].active && memcmp(s_cars[i].mac, mac, 6) == 0) {
            return i;
        }
    }
    return -1;
}

static int find_free_car(void)
{
    for (int i = 0; i < MAX_TRACKED_CARS; i++) {
        if (!s_cars[i].active) {
            return i;
        }
    }
    /* Evict the car not seen for the longest time */
    int oldest = 0;
    uint32_t oldest_time = s_cars[0].last_seen_ms;
    for (int i = 1; i < MAX_TRACKED_CARS; i++) {
        if (s_cars[i].last_seen_ms < oldest_time) {
            oldest_time = s_cars[i].last_seen_ms;
            oldest = i;
        }
    }
    return oldest;
}

static void car_init(car_track_t *c, const uint8_t *mac, const char *name)
{
    memset(c, 0, sizeof(*c));
    memcpy(c->mac, mac, 6);
    if (name) {
        strncpy(c->name, name, sizeof(c->name) - 1);
        c->name[sizeof(c->name) - 1] = '\0';
    }
    c->state = CAR_STATE_IDLE;
    c->last_rssi = -127;
    c->peak_rssi = -127;
    c->active = true;
}

/* A pass completes when RSSI falls back below THRESHOLD_CLOSE. The lap
 * time is measured between PASS EVENTS (crossing-to-crossing), not the
 * dwell time near the line - peak_ms marks the closest-approach moment,
 * which best approximates the actual line crossing. The first pass for
 * a car has no predecessor, so it reports lap_time_ms = 0. */
static void complete_lap(car_track_t *c, uint32_t now_ms)
{
    uint32_t cross_ms = c->peak_ms ? c->peak_ms : now_ms;
    uint32_t lap_time = 0;

    if (c->has_crossed) {
        lap_time = cross_ms - c->last_cross_ms;
        if (lap_time < LAP_MIN_LAP_MS) {
            ESP_LOGW(TAG, "Lap too short (%d ms), ignoring double-trigger", lap_time);
            c->state = CAR_STATE_IDLE;
            c->peak_rssi = -127;
            c->peak_ms = 0;
            return;
        }
    }

    c->last_cross_ms = cross_ms;
    c->has_crossed = true;
    c->last_lap_time_ms = lap_time;
    c->lap_count++;
    c->state = CAR_STATE_IDLE;
    c->peak_rssi = -127;
    c->peak_ms = 0;

    ESP_LOGI(TAG, "LAP COMPLETE for %s: %d ms",
             c->name[0] ? c->name : "unknown", lap_time);

    if (s_event_cb) {
        s_event_cb(c->mac, c->name[0] ? c->name : NULL,
                   c->last_lap_time_ms, s_event_cb_arg);
    }
}

void lap_detection_init(lap_event_cb_t cb, void *arg)
{
    s_event_cb = cb;
    s_event_cb_arg = arg;
    memset(s_cars, 0, sizeof(s_cars));
    /* Restore the persisted sensitivity (written when the base relays a
     * change). A missing key keeps the level-4 default. */
    nvs_handle_t h;
    if (nvs_open("lapdet", NVS_READONLY, &h) == ESP_OK) {
        int32_t saved = 0;
        if (nvs_get_i32(h, "sens", &saved) == ESP_OK &&
            saved >= LAP_SENS_MIN && saved <= LAP_SENS_MAX) {
            s_sensitivity = (int)saved;
        }
        nvs_close(h);
    }
    s_enter_rssi = LAP_SENS_ENTER[s_sensitivity];
    s_exit_rssi = s_enter_rssi - 10;   /* hysteresis gap stays 10 dB */
    ESP_LOGI(TAG, "Lap detection initialized (sensitivity %d: enter %d / exit %d dBm)",
             s_sensitivity, s_enter_rssi, s_exit_rssi);
}

int lap_detection_set_sensitivity(int level)
{
    if (level < LAP_SENS_MIN) level = LAP_SENS_MIN;
    if (level > LAP_SENS_MAX) level = LAP_SENS_MAX;
    if (level == s_sensitivity) return s_sensitivity;
    s_sensitivity = level;
    s_enter_rssi = LAP_SENS_ENTER[level];
    s_exit_rssi = s_enter_rssi - 10;   /* hysteresis gap stays 10 dB */
    ESP_LOGI(TAG, "Sensitivity level %d: enter %d dBm, exit %d dBm",
             s_sensitivity, s_enter_rssi, s_exit_rssi);
    /* Persist so a detector power cycle keeps the chosen level even
     * without the base attached; the base re-serves its own stored
     * value on the next poll, so the two sides always converge. */
    nvs_handle_t h;
    if (nvs_open("lapdet", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "sens", level);
        nvs_commit(h);
        nvs_close(h);
    }
    return s_sensitivity;
}

int lap_detection_get_sensitivity(void)
{
    return s_sensitivity;
}

void lap_detection_update(const uint8_t *mac, int8_t rssi,
                          const char *name, uint32_t now_ms)
{
    /* Sanity: NimBLE reports 127 when RSSI is unavailable - never let
     * that poison the filter or create a car entry. */
    if (rssi >= 0 || rssi < -120) {
        return;
    }

    int idx = find_car(mac);
    if (idx < 0) {
        idx = find_free_car();
        if (idx < 0) {
            ESP_LOGW(TAG, "Max cars reached, ignoring %02X:%02X:%02X:%02X:%02X:%02X",
                     mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            return;
        }
        car_init(&s_cars[idx], mac, name);
    }

    car_track_t *c = &s_cars[idx];

    /* EWMA smoothing (alpha = 1/4, floor division via >>). At 50 Hz this
     * settles in ~100 ms: enough to eat per-sample noise without lagging
     * a fast car. All state transitions run on the FILTERED value. */
    if (!c->filt_valid) {
        c->filt_rssi = rssi;
        c->filt_valid = true;
    } else {
        c->filt_rssi += (rssi - c->filt_rssi) >> 2;
    }
    int8_t frssi = c->filt_rssi;

    c->last_seen_ms = now_ms;
    c->last_rssi = rssi;

    /* Update cached name if we have a new one */
    if (name && name[0] != '\0') {
        strncpy(c->name, name, sizeof(c->name) - 1);
        c->name[sizeof(c->name) - 1] = '\0';
    }

    /* State machine - hysteresis: ENTER starts timing, EXIT finishes */
    switch (c->state) {
    case CAR_STATE_IDLE:
        if (frssi > s_enter_rssi) {
            c->state = CAR_STATE_APPROACHING;
            c->peak_rssi = frssi;
            c->peak_ms = now_ms;
            ESP_LOGI(TAG, "Car %02X:%02X:%02X:%02X:%02X:%02X approaching (RSSI %d)",
                     mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], frssi);
        }
        break;

    case CAR_STATE_APPROACHING:
    case CAR_STATE_AT_LINE:
        if (frssi > c->peak_rssi) {
            c->peak_rssi = frssi;
            c->peak_ms = now_ms;
        }
        if (frssi < s_exit_rssi) {
            complete_lap(c, now_ms);
        }
        break;

    case CAR_STATE_DEPARTING:
        /* Reserved for future use */
        c->state = CAR_STATE_IDLE;
        break;
    }

    /* Expire cars not seen for a while */
    if (now_ms - c->last_seen_ms > LAP_CAR_EXPIRE_MS) {
        if (c->state != CAR_STATE_IDLE) {
            ESP_LOGI(TAG, "Car %s expired from tracking", c->name);
        }
        c->active = false;
        c->state = CAR_STATE_IDLE;
        c->peak_rssi = -127;
    }
}

int lap_detection_get_car_count(void)
{
    int count = 0;
    for (int i = 0; i < MAX_TRACKED_CARS; i++) {
        if (s_cars[i].active) count++;
    }
    return count;
}

uint32_t lap_detection_get_last_lap(const uint8_t *mac)
{
    int idx = find_car(mac);
    return idx >= 0 ? s_cars[idx].last_lap_time_ms : 0;
}
void lap_detection_for_visible(lap_presence_cb_t cb, void *arg)
{
    if (!cb) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
    for (int i = 0; i < MAX_TRACKED_CARS; i++) {
        car_track_t *c = &s_cars[i];
        if (!c->active || !c->filt_valid) continue;
        if (c->filt_rssi < s_exit_rssi) continue;   /* outside the window */
        /* A powered-off car leaves its last strong RSSI behind - require
         * a FRESH sample so stale table entries never read as staged. */
        if (now - c->last_seen_ms > LAP_PRESENCE_FRESH_MS) continue;
        cb(c->mac, c->name[0] ? c->name : NULL, c->filt_rssi, arg);
    }
}