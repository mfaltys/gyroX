#ifndef LAP_STORE_H
#define LAP_STORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Rolling 10 laps per car storage.
 *
 * Each tracked car gets its own rolling buffer of 10 laps.
 * When an 11th lap is recorded for a car, the oldest lap for that car is dropped.
 * Supports up to 8 cars simultaneously.
 */

#define LAP_STORE_MAX_CARS   8   /* Max cars tracked simultaneously */
#define LAP_STORE_MAX_LAPS   10  /* Rolling laps per car */
#define LAP_CAR_NAME_MAX     21  /* Null-padded gyroX device name */
/* A car counts as "on the track" if it crossed the line within this
 * window; used for the live car count in the BLE info snapshot. */
#define LAP_STORE_ACTIVE_WINDOW_MS  300000  /* 5 minutes */

/* Single lap entry */
typedef struct {
    uint32_t lap_number;     /* Sequential lap counter for this car */
    uint32_t timestamp_ms;   /* System uptime when detected */
    uint32_t lap_time_ms;    /* Time since previous lap for this car (0 for first) */
} lap_entry_t;

/* Per-car lap storage */
typedef struct {
    char     car_mac[18];          /* "AA:BB:CC:DD:EE:FF" */
    char     car_name[LAP_CAR_NAME_MAX];  /* gyroX device name, e.g. "Losi Micro B" */
    lap_entry_t laps[LAP_STORE_MAX_LAPS];
    uint8_t  write_index;          /* Next slot to write (circular, 0-9) */
    uint8_t  count;                /* Total laps stored for this car (capped at 10) */
    uint32_t total_laps;           /* Lifetime lap counter for this car */
    uint32_t last_lap_timestamp_ms;/* For calculating lap time */
    bool     active;               /* Slot is in use */
} car_lap_store_t;

/* All cars storage */
typedef struct {
    car_lap_store_t cars[LAP_STORE_MAX_CARS];
    uint8_t car_count;             /* Number of cars currently tracked */
} lap_store_t;

/* Initialize the lap store. */
void lap_store_init(void);

/* Add a new lap event for a car.
 * Creates car entry if new. Appends to rolling buffer (drops oldest if >10).
 * car_name is copied internally (up to LAP_CAR_NAME_MAX - 1 chars). */
void lap_store_add(const char *car_mac,
                   const char *car_name,
                   uint32_t timestamp_ms,
                   uint32_t lap_time_ms);

/* Get all stored laps for a specific car (newest first).
 * Returns pointer to internal storage; do not modify.
 * Returns NULL if car not found. */
const car_lap_store_t *lap_store_get_car(const char *car_mac);

/* Get all cars with their laps. Returns pointer to internal storage. */
const lap_store_t *lap_store_get_all(void);

/* Get the most recent lap for a car.
 * Returns pointer to internal storage; do not modify.
 * Returns NULL if car not found or no laps. */
const lap_entry_t *lap_store_get_latest(const char *car_mac);

/* Reset all data for all cars. */
void lap_store_clear(void);

/* Reset data for one car. */
void lap_store_clear_car(const char *car_mac);

/* Get number of tracked cars. */
uint8_t lap_store_get_car_count(void);

/* Number of cars that crossed the line within window_ms of now_ms.
 * Timestamps are ms since boot (the same clock lap_store_add receives). */
uint8_t lap_store_count_active(uint32_t now_ms, uint32_t window_ms);

#ifdef __cplusplus
}
#endif

#endif /* LAP_STORE_H */