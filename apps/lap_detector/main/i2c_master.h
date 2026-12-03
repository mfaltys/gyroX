#ifndef LAP_DETECT_I2C_H
#define LAP_DETECT_I2C_H

#include <esp_err.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* I2C master for ESP32 #1 (Lap Detector).
 * Communicates with ESP32 #2 (Base Station) at slave address 0x08.
 */

/* I2C slave address of ESP32 #2 */
#define LAP_I2C_SLAVE_ADDR 0x08

/* I2C command bytes sent by master to slave */
#define LAP_I2C_CMD_LAP_DETECTED 0x01
#define LAP_I2C_CMD_LAP_CLEAR    0x02
#define LAP_I2C_CMD_HEARTBEAT    0x03
#define LAP_I2C_CMD_ERROR        0xFF

/* Settings register the master READS from the slave (base station):
 * [0] magic 0xA5, [1] format version, [2] sensitivity level (1-5),
 * [3] xor of bytes 0-2. A wrong magic means the base firmware predates
 * the settings register - the poll quietly ignores it. */
#define LAP_I2C_REG_MAGIC     0xA5
#define LAP_I2C_REG_VERSION   0x01
#define LAP_I2C_REG_LEN       4

/* Car name buffer size (matches gyroX device_name max length) */
#define LAP_CAR_NAME_MAX 21

/* Lap detected message, sent over I2C from detector to base station */
typedef struct {
    uint8_t  cmd;              /* LAP_I2C_CMD_LAP_DETECTED = 0x01 */
    uint8_t  mac[6];           /* Car BLE MAC address */
    char     name[LAP_CAR_NAME_MAX];  /* Null-padded gyroX device name */
    uint32_t lap_time_ms;      /* Milliseconds since previous lap for this car */
} __attribute__((packed)) lap_detected_msg_t;

/* Initialize I2C master. Returns ESP_OK on success. */
esp_err_t i2c_master_init(void);

/* Send a LAP_DETECTED message to ESP32 #2. Returns ESP_OK on success. */
esp_err_t i2c_master_send_lap_detected(const uint8_t *mac,
                                       const char *name,
                                       uint32_t lap_time_ms);

/* Send a heartbeat to ESP32 #2 (every 5 seconds). */
esp_err_t i2c_master_send_heartbeat(void);

/* Send LAP_CLEAR to reset all lap data on ESP32 #2. */
esp_err_t i2c_master_send_clear(void);

/* Read the settings register from ESP32 #2 (base station). Returns
 * ESP_OK when the base answered and buf holds LAP_I2C_REG_LEN bytes. */
esp_err_t i2c_master_read_settings(uint8_t *buf, int len);

/* True if I2C master is initialized. */
bool i2c_master_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* LAP_DETECT_I2C_H */