#ifndef LAP_BASE_I2C_H
#define LAP_BASE_I2C_H

#include <esp_err.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* I2C slave for ESP32 #2 (Base Station).
 * Listens at address 0x08 for commands from ESP32 #1 (Lap Detector).
 */

/* I2C slave address */
#define LAP_I2C_SLAVE_ADDR 0x08

/* I2C command bytes received by slave from master */
#define LAP_I2C_CMD_LAP_DETECTED 0x01
#define LAP_I2C_CMD_LAP_CLEAR    0x02
#define LAP_I2C_CMD_HEARTBEAT    0x03
#define LAP_I2C_CMD_OTA_START    0x04
#define LAP_I2C_CMD_OTA_DONE     0x05
#define LAP_I2C_CMD_PRESENCE     0x06
#define LAP_I2C_CMD_ERROR        0xFF

/* Car name buffer size */
#define LAP_CAR_NAME_MAX 21

/* Initialize I2C slave. Returns ESP_OK on success. */
esp_err_t i2c_slave_init(void);

/* Process any pending I2C commands from the master.
 * Should be called periodically from the main loop.
 * Returns ESP_OK if a command was processed, ESP_ERR_NOT_FOUND if none pending. */
esp_err_t i2c_slave_process(void);

/* True if I2C slave is initialized. */
bool i2c_slave_is_ready(void);

/* Lap detection sensitivity (1-5): persisted in NVS and served to the
 * detector's periodic I2C register read. Set from the web UI over BLE;
 * see apps/lap_detector lap_detection.h for the level table. */
void i2c_slave_set_sensitivity(int level);
int i2c_slave_get_sensitivity(void);

/* Detector firmware relay (phone -> BLE -> det_stage -> I2C -> detector). */
esp_err_t i2c_slave_det_stage_begin(uint32_t size);
esp_err_t i2c_slave_det_stage_write(const uint8_t *data, uint16_t len);
esp_err_t i2c_slave_det_stage_commit(void);
const char *i2c_slave_get_det_version(void);
uint8_t i2c_slave_get_det_ota_state(void);
/* Detector I2C-pull outcome: 0 idle, 1 pulling, 2 applied, 3 failed. */
uint8_t i2c_slave_get_det_upd_state(void);

/* Callback: invoked when a LAP_DETECTED command is received */
typedef void (*i2c_slave_lap_cb_t)(const uint8_t *mac,
                                   const char *name,
                                   uint32_t lap_time_ms);

/* Register lap detection callback. */
void i2c_slave_set_lap_cb(i2c_slave_lap_cb_t cb);

/* Callback: invoked when a LAP_CLEAR command is received */
typedef void (*i2c_slave_clear_cb_t)(void);

/* Register clear callback. */
void i2c_slave_set_clear_cb(i2c_slave_clear_cb_t cb);

/* Race staging: one visible car per message (mac + rssi + name). */
typedef void (*i2c_slave_presence_cb_t)(const uint8_t *mac, const char *name, int8_t rssi);
void i2c_slave_set_presence_cb(i2c_slave_presence_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* LAP_BASE_I2C_H */