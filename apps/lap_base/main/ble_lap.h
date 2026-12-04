#ifndef LAP_BASE_BLE_H
#define LAP_BASE_BLE_H

#include <esp_err.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* BLE GATT server for ESP32 #2 (Base Station / Phone Handler).
 *
 * Service UUID: 0000LAP2-0000-1000-8000-00805f9b34fb
 *
 * Characteristics:
 *   0xLAP3 (Device Info)   READ    - version, lap count, car count
 *   0xLAP4 (Lap Data)      NOTIFY  - push lap events to phone
 *   0xLAP5 (Lap Control)   WRITE   - reset laps, clear storage
 */

/* GATT characteristic UUIDs (128-bit, base 0000xxxx-0000-1000-8000-00805F9B34FB) */
#define LAP_SVC_UUID_STR   "0000LAP2-0000-1000-8000-00805f9b34fb"
#define LAP_CHR_INFO_STR   "0000LAP3-0000-1000-8000-00805f9b34fb"
#define LAP_CHR_DATA_STR   "0000LAP4-0000-1000-8000-00805f9b34fb"
#define LAP_CHR_CTRL_STR   "0000LAP5-0000-1000-8000-00805f9b34fb"

/* Start BLE GATT server and begin advertising. Returns ESP_OK on success. */
esp_err_t ble_lap_start(void);

/* Stop BLE advertising and GATT server. */
void ble_lap_stop(void);

/* True while advertising/accepting connections. */
bool ble_lap_is_running(void);

/* Periodic housekeeping (idle-listener watchdog). Call from the main loop. */
void ble_lap_notify_data(const char *json);
void ble_lap_service(void);

/* Notify connected phone(s) of a new lap event.
 * Returns ESP_OK if notification was sent (or no client connected - not an error). */
esp_err_t ble_lap_notify_lap(const char *car_name,
                             const char *car_mac,
                             uint32_t lap_number,
                             uint32_t lap_time_ms,
                             int race_lap,
                             uint32_t race_time_ms);

#ifdef __cplusplus
}
#endif

#endif /* LAP_BASE_BLE_H */