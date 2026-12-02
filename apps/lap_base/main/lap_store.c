/* lap_base - Rolling 10 laps per car storage.
 *
 * Each tracked car gets its own rolling buffer of 10 laps.
 * Supports up to 8 cars simultaneously tracked.
 */

#include "lap_store.h"

#include <string.h>
#include <esp_log.h>

static const char *TAG = "LAP_STORE";

static lap_store_t s_store;

static int find_car_index(const char *car_mac)
{
    for (int i = 0; i < LAP_STORE_MAX_CARS; i++) {
        if (s_store.cars[i].active &&
            strcmp(s_store.cars[i].car_mac, car_mac) == 0) {
            return i;
        }
    }
    return -1;
}

static int find_free_car_index(void)
{
    for (int i = 0; i < LAP_STORE_MAX_CARS; i++) {
        if (!s_store.cars[i].active) {
            return i;
        }
    }
    /* Evict the car with the oldest last_lap_timestamp_ms */
    int oldest = 0;
    uint32_t oldest_time = s_store.cars[0].last_lap_timestamp_ms;
    for (int i = 1; i < LAP_STORE_MAX_CARS; i++) {
        if (s_store.cars[i].last_lap_timestamp_ms < oldest_time) {
            oldest_time = s_store.cars[i].last_lap_timestamp_ms;
            oldest = i;
        }
    }
    return oldest;
}

static void car_init(car_lap_store_t *c, const char *car_mac,
                     const char *car_name)
{
    memset(c, 0, sizeof(*c));
    strncpy(c->car_mac, car_mac, sizeof(c->car_mac) - 1);
    c->car_mac[sizeof(c->car_mac) - 1] = '\0';
    if (car_name) {
        strncpy(c->car_name, car_name, sizeof(c->car_name) - 1);
        c->car_name[sizeof(c->car_name) - 1] = '\0';
    }
    c->write_index = 0;
    c->count = 0;
    c->total_laps = 0;
    c->last_lap_timestamp_ms = 0;
    c->active = true;
}

void lap_store_init(void)
{
    memset(&s_store, 0, sizeof(s_store));
    s_store.car_count = 0;
    ESP_LOGI(TAG, "Lap store initialized (max %d cars, %d laps/car)",
             LAP_STORE_MAX_CARS, LAP_STORE_MAX_LAPS);
}

void lap_store_add(const char *car_mac,
                   const char *car_name,
                   uint32_t timestamp_ms,
                   uint32_t lap_time_ms)
{
    int idx = find_car_index(car_mac);
    if (idx < 0) {
        idx = find_free_car_index();
        if (idx < 0) {
            ESP_LOGW(TAG, "Max cars reached, cannot add lap for %s", car_mac);
            return;
        }
        car_init(&s_store.cars[idx], car_mac, car_name);
        s_store.car_count++;
    }

    car_lap_store_t *c = &s_store.cars[idx];

    /* Update car name if we have a new/different one */
    if (car_name && car_name[0] != '\0') {
        strncpy(c->car_name, car_name, sizeof(c->car_name) - 1);
        c->car_name[sizeof(c->car_name) - 1] = '\0';
    }

    /* Calculate lap number */
    c->total_laps++;
    uint32_t lap_number = c->total_laps;

    /* Write lap entry (circular buffer) */
    int write_idx = c->write_index;
    c->laps[write_idx].lap_number = lap_number;
    c->laps[write_idx].timestamp_ms = timestamp_ms;
    c->laps[write_idx].lap_time_ms = lap_time_ms;

    c->write_index = (write_idx + 1) % LAP_STORE_MAX_LAPS;
    if (c->count < LAP_STORE_MAX_LAPS) {
        c->count++;
    }
    c->last_lap_timestamp_ms = timestamp_ms;

    ESP_LOGI(TAG, "Lap stored: %s lap #%d = %d ms (total %d/%d stored)",
             c->car_name, lap_number, lap_time_ms, c->count, LAP_STORE_MAX_LAPS);
}

const car_lap_store_t *lap_store_get_car(const char *car_mac)
{
    int idx = find_car_index(car_mac);
    return idx >= 0 ? &s_store.cars[idx] : NULL;
}

const lap_store_t *lap_store_get_all(void)
{
    return &s_store;
}

const lap_entry_t *lap_store_get_latest(const char *car_mac)
{
    const car_lap_store_t *c = lap_store_get_car(car_mac);
    if (!c || c->count == 0) {
        return NULL;
    }
    /* Latest lap is at write_index - 1 (wrapping) */
    int latest_idx = (c->write_index + LAP_STORE_MAX_LAPS - 1) % LAP_STORE_MAX_LAPS;
    return &c->laps[latest_idx];
}

void lap_store_clear(void)
{
    memset(&s_store, 0, sizeof(s_store));
    s_store.car_count = 0;
    ESP_LOGI(TAG, "Lap store cleared");
}

void lap_store_clear_car(const char *car_mac)
{
    int idx = find_car_index(car_mac);
    if (idx < 0) return;

    memset(&s_store.cars[idx], 0, sizeof(car_lap_store_t));
    s_store.cars[idx].active = false;

    /* Re-count active cars */
    uint8_t count = 0;
    for (int i = 0; i < LAP_STORE_MAX_CARS; i++) {
        if (s_store.cars[i].active) count++;
    }
    s_store.car_count = count;

    ESP_LOGI(TAG, "Cleared laps for car %s", car_mac);
}

uint8_t lap_store_get_car_count(void)
{
    return s_store.car_count;
}

/* Live count: cars whose last crossing happened within window_ms of
 * now_ms. A car that merely registered (the 0 ms first pass) counts while
 * it is recent - it *is* on the track at that moment - and drops off once
 * it stops coming around. Timestamps are uint32 ms since boot; if now
 * appears older than last (the ~49 day wrap), treat the car as active. */
uint8_t lap_store_count_active(uint32_t now_ms, uint32_t window_ms)
{
    uint8_t count = 0;
    for (int i = 0; i < LAP_STORE_MAX_CARS; i++) {
        const car_lap_store_t *c = &s_store.cars[i];
        if (!c->active) continue;
        if (now_ms >= c->last_lap_timestamp_ms &&
            now_ms - c->last_lap_timestamp_ms > window_ms) {
            continue;
        }
        count++;
    }
    return count;
}