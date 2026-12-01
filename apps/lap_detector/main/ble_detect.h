#ifndef LAP_DETECT_BLE_H
#define LAP_DETECT_BLE_H

#include <esp_err.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* BLE scanning for gyroX car advertisements.
 *
 * Scans continuously for the gyroX service UUID
 * (0000A100-0000-1000-8000-00805f9b34fb), reads RSSI and
 * the car's device name from scan responses.
 *
 * No GATT server, no connections accepted - pure observer role.
 */

/* Start BLE scanning. Returns ESP_OK on success. */
esp_err_t ble_detect_start(void);

/* Stop BLE scanning. */
void ble_detect_stop(void);

/* True while scanning is active. */
bool ble_detect_is_running(void);

/* Get the most recent RSSI reading for a given MAC address.
 * Returns -127 if the MAC has not been seen recently. */
int8_t ble_detect_get_rssi(const uint8_t *mac_addr);

/* Get the cached device name for a given MAC address.
 * Returns pointer to internal buffer (21 bytes, null-padded).
 * Returns NULL if the MAC has not been seen. */
const char *ble_detect_get_name(const uint8_t *mac_addr);

/* Callback type: called when a new scan result arrives with RSSI and name. */
typedef void (*ble_detect_scan_cb_t)(const uint8_t *mac_addr, int8_t rssi,
                                     const char *name, void *arg);

/* Register a scan result callback. The callback is invoked from the BLE
 * host task context for each new advertisement received. */
void ble_detect_set_scan_cb(ble_detect_scan_cb_t cb, void *arg);

#ifdef __cplusplus
}
#endif

#endif /* LAP_DETECT_BLE_H */