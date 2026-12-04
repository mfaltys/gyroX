/* lap_base - BLE GATT server for phone connections.
 *
 * Service UUID: 00001001-0000-1000-8000-00805f9b34fb
 * Characteristics:
 *   0x1002 (Device Info)   READ    - version, lap count, car count
 *   0x1003 (Lap Data)      NOTIFY  - push lap events to phone
 *   0x1004 (Lap Control)   WRITE   - reset laps, clear storage
 */

#include "ble_lap.h"
#include "lap_store.h"
#include "race.h"
#include "battery.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_app_desc.h>
#include <esp_timer.h>
#include <cJSON.h>
#include <esp_ota_ops.h>
#include <nvs.h>
#include <nimble/nimble_port.h>
#include <host/ble_hs.h>
#include <host/ble_hs_adv.h>
#include <host/ble_uuid.h>
#include <host/ble_gatt.h>
#include <host/ble_gap.h>
#include <services/gap/ble_svc_gap.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "i2c_slave.h"

static const char *TAG = "BLE_LAP";

/* ---- Base name ----
 * Shown in the phone's BLE picker (scan response) and in the web status
 * pill. Persisted in NVS ("lapcfg"/"name"); empty input resets to the
 * default. Renames only happen while connected - and the base is not
 * advertising while connected - so the new name simply goes out on the
 * next advertising restart, which follows the disconnect. */
#define LAP_NAME_MAX 20
static char s_base_name[LAP_NAME_MAX + 1] = "LapBase";

static void base_name_load(void)
{
    nvs_handle_t h;
    if (nvs_open("lapcfg", NVS_READONLY, &h) == ESP_OK) {
        char buf[LAP_NAME_MAX + 1] = {0};
        size_t len = sizeof(buf);
        if (nvs_get_str(h, "name", buf, &len) == ESP_OK && buf[0] != '\0') {
            strncpy(s_base_name, buf, LAP_NAME_MAX);
            s_base_name[LAP_NAME_MAX] = '\0';
        }
        nvs_close(h);
    }
}

static void base_name_set(const char *name)
{
    /* Sanitize: trim, printable ASCII only, cap 20 chars; empty -> default. */
    char clean[LAP_NAME_MAX + 1];
    size_t out = 0;
    if (name) {
        while (*name == ' ' || *name == '\t') name++;
        for (; *name && out < LAP_NAME_MAX; name++) {
            unsigned char ch = (unsigned char)*name;
            if (ch >= 0x20 && ch < 0x7F) clean[out++] = (char)ch;
        }
    }
    while (out > 0 && clean[out - 1] == ' ') out--;
    clean[out] = '\0';
    if (out == 0) strcpy(clean, "LapBase");
    strcpy(s_base_name, clean);
    ble_svc_gap_device_name_set(s_base_name);   /* live for the connected client */
    nvs_handle_t h;
    if (nvs_open("lapcfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "name", s_base_name);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Base name set to '%s'", s_base_name);
}

static const char *base_name_get(void)
{
    return s_base_name;
}

/* LAP service UUID: 00001001-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_svc_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00);

/* Device Info characteristic: 00001002-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_chr_info_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x02, 0x10, 0x00, 0x00);

/* Lap Data characteristic: 00001003-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_chr_data_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x03, 0x10, 0x00, 0x00);

/* Lap Control characteristic: 00001004-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_chr_ctrl_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x04, 0x10, 0x00, 0x00);

/* OTA Control characteristic: 00001005-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_chr_otac_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x05, 0x10, 0x00, 0x00);

/* OTA Data characteristic: 00001006-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t lap_chr_otad_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x06, 0x10, 0x00, 0x00);

static uint16_t s_chr_info_handle;
static uint16_t s_chr_data_handle;
static uint16_t s_chr_ctrl_handle;
static uint16_t s_chr_otac_handle;
static uint16_t s_chr_otad_handle;

/* OTA state - mirrors the gyroX car: the phone downloads the release,
 * streams raw chunks over BLE, and esp_ota writes them into the
 * inactive slot; complete -> set boot partition -> reboot. Progress
 * acks ride the LAP_DATA characteristic as {"ota":N} notifications.
 * The same binary pipe relays DETECTOR firmware into the det_stage
 * partition - the target is selected by the control command. */
static SemaphoreHandle_t s_ota_mutex;
#define OTA_ACK_SPAN 4096
typedef enum {
    OTA_MODE_NONE = 0,
    OTA_MODE_BASE,   /* chunks -> this device's inactive app slot */
    OTA_MODE_DET,    /* chunks -> det_stage staging partition */
} ota_mode_t;
static struct {
    bool in_progress;
    ota_mode_t mode;
    esp_ota_handle_t ota;
    const esp_partition_t *part;
    int32_t total_size;
    int32_t written_size;
    int32_t acked_size;
} s_ota = {0};

static bool s_ble_running = false;
static void maybe_advertise(void);

/* Multi-listener support: up to LAP_MAX_CONNECTIONS phones may be
 * connected at once (the NimBLE stack is built for 3). Every subscribed
 * client receives every lap event - the "timing seat plus spectators"
 * model. Each connection also carries a last-activity timestamp for the
 * idle watchdog: a connection with no GATT traffic for 5 minutes (the
 * classic page-died-mid-connect zombie) is terminated so its slot frees
 * and advertising resumes. */
#define LAP_MAX_CONNECTIONS  3
#define LAP_IDLE_TIMEOUT_MS  (5UL * 60UL * 1000UL)

typedef struct {
    uint16_t handle;
    bool     subscribed;    /* client enabled notifications on LAP_DATA */
    uint32_t last_seen_ms;  /* last GATT activity, for the idle watchdog */
    bool     active;
} lap_conn_t;

static lap_conn_t s_conns[LAP_MAX_CONNECTIONS];

static lap_conn_t *conn_find(uint16_t handle)
{
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        if (s_conns[i].active && s_conns[i].handle == handle) return &s_conns[i];
    }
    return NULL;
}

static int conn_active_count(void)
{
    int n = 0;
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        if (s_conns[i].active) n++;
    }
    return n;
}

static void conn_add(uint16_t handle)
{
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        if (!s_conns[i].active) {
            s_conns[i].handle = handle;
            s_conns[i].subscribed = false;
            s_conns[i].last_seen_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            s_conns[i].active = true;
            return;
        }
    }
}

static void conn_remove(uint16_t handle)
{
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        if (s_conns[i].active && s_conns[i].handle == handle) {
            s_conns[i].active = false;
            s_conns[i].subscribed = false;
        }
    }
}

typedef struct {
    uint16_t conn;
    uint16_t attr;
    char    *json;
} ble_reply_t;

static QueueHandle_t s_reply_queue;

static char *dup_str(const char *s)
{
    size_t n = strlen(s) + 1;
    char *p = malloc(n);
    if (p) memcpy(p, s, n);
    return p;
}

static void reply_task(void *arg)
{
    (void)arg;
    ble_reply_t r;
    while (1) {
        if (xQueueReceive(s_reply_queue, &r, portMAX_DELAY) != pdTRUE) continue;
        vTaskDelay(pdMS_TO_TICKS(10));
        struct os_mbuf *om = ble_hs_mbuf_from_flat(r.json, strlen(r.json));
        if (om) {
            ble_gatts_notify_custom(r.conn, r.attr, om);
        }
        free(r.json);
    }
}

static void notify_json(uint16_t conn_handle, uint16_t attr_handle, const char *json)
{
    if (s_reply_queue == NULL) return;
    ble_reply_t r = {
        .conn = conn_handle,
        .attr = attr_handle,
        .json = dup_str(json),
    };
    if (r.json == NULL) return;
    if (xQueueSend(s_reply_queue, &r, 0) != pdTRUE) {
        free(r.json);
    }
}

/* GATT access callback */
static int chr_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uintptr_t chr_id = (uintptr_t)arg;
    int rc;

    /* Any GATT access resets this client's idle-watchdog clock. */
    lap_conn_t *c = conn_find(conn_handle);
    if (c) c->last_seen_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        if (chr_id == 2) { /* DEVICE_INFO */
            const esp_app_desc_t *desc = esp_app_get_description();
            const lap_store_t *store = lap_store_get_all();
            cJSON *r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "model", "lap_base");
            cJSON_AddStringToObject(r, "name", base_name_get());
            cJSON_AddStringToObject(r, "version",
                         desc ? desc->version : "unknown");
            cJSON_AddNumberToObject(r, "ble_ver", 2);
            cJSON_AddNumberToObject(r, "car_count", store->car_count);
            /* Live count: cars seen crossing within the active window. */
            cJSON_AddNumberToObject(r, "active_count",
                                    lap_store_count_active(
                                        (uint32_t)(esp_timer_get_time() / 1000ULL),
                                        LAP_STORE_ACTIVE_WINDOW_MS));
            /* Detection sensitivity - the web UI slider reads this back
             * on connect so it always reflects the device. */
            cJSON_AddNumberToObject(r, "sensitivity",
                                    i2c_slave_get_sensitivity());
            /* Detector's firmware version, reported via the heartbeat. */
            cJSON_AddStringToObject(r, "det_version",
                                    i2c_slave_get_det_version());
            /* Detector I2C-pull outcome: 0 idle, 1 pulling, 2 applied, 3 failed. */
            cJSON_AddNumberToObject(r, "det_upd",
                                    i2c_slave_get_det_upd_state());
            /* Race mode state + staged cars (race panel). */
            cJSON_AddItemToObject(r, "race", race_info_json());
            uint32_t total = 0;
            for (int i = 0; i < store->car_count; i++) {
                total += store->cars[i].total_laps;
            }
            cJSON_AddNumberToObject(r, "total_laps", total);
            cJSON_AddNumberToObject(r, "battery_mv", (double)battery_get_mv());
            char *json = cJSON_PrintUnformatted(r);
            cJSON_Delete(r);
            if (!json) return BLE_ATT_ERR_INSUFFICIENT_RES;
            rc = os_mbuf_append(ctxt->om, json, strlen(json));
            free(json);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (chr_id == 3) { /* LAP_DATA - read: latest lap per car (snapshot) */
            const lap_store_t *store = lap_store_get_all();
            cJSON *r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "event", "laps");
            cJSON *arr = cJSON_AddArrayToObject(r, "cars");
            for (int i = 0; i < LAP_STORE_MAX_CARS; i++) {
                const car_lap_store_t *c = &store->cars[i];
                if (!c->active || c->count == 0) continue;
                int latest = (c->write_index + LAP_STORE_MAX_LAPS - 1) % LAP_STORE_MAX_LAPS;
                cJSON *car = cJSON_CreateObject();
                cJSON_AddStringToObject(car, "car_name", c->car_name);
                cJSON_AddStringToObject(car, "car_mac", c->car_mac);
                cJSON_AddNumberToObject(car, "lap_number", c->laps[latest].lap_number);
                cJSON_AddNumberToObject(car, "lap_time_ms", c->laps[latest].lap_time_ms);
                cJSON_AddItemToArray(arr, car);
            }
            char *json = cJSON_PrintUnformatted(r);
            cJSON_Delete(r);
            if (!json) return BLE_ATT_ERR_INSUFFICIENT_RES;
            rc = os_mbuf_append(ctxt->om, json, strlen(json));
            free(json);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_ATTR_NOT_FOUND;

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        if (chr_id == 4) { /* LAP_CONTROL */
            uint8_t buf[64];
            uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
            if (len == 0 || len >= sizeof(buf)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            os_mbuf_copydata(ctxt->om, 0, len, buf);
            buf[len] = '\0';

            cJSON *root = cJSON_Parse((char *)buf);
            if (!root || !cJSON_IsObject(root)) {
                if (root) cJSON_Delete(root);
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }

            cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
            /* Copy the command BEFORE cJSON_Delete - cmd_s would dangle
             * into freed heap otherwise (symptom: garbage command name and
             * a spurious write-not-permitted for perfectly valid payloads,
             * which is exactly what the rejected-cmd log caught). */
            char cmd_s[16] = {0};
            if (cmd && cJSON_IsString(cmd) && cmd->valuestring) {
                strncpy(cmd_s, cmd->valuestring, sizeof(cmd_s) - 1);
            }
            cJSON_Delete(root);

            if (strcmp(cmd_s, "clear_laps") == 0) {
                lap_store_clear();
                ESP_LOGI(TAG, "Lap data cleared via BLE");
                /* No response notification on purpose: the write response itself
                 * tells the client it worked, and skipping the notify removes a
                 * notification/write-response race that can wedge Android GATT. */
                return 0;
            }

            if (strcmp(cmd_s, "set_sensitivity") == 0) {
                /* The command name was copied before the parse tree was
                 * freed - re-parse the same buffer for the level. */
                cJSON *r2 = cJSON_Parse((char *)buf);
                cJSON *lvl = r2 ? cJSON_GetObjectItem(r2, "level") : NULL;
                int level = (lvl && cJSON_IsNumber(lvl)) ? lvl->valueint : 0;
                if (r2) cJSON_Delete(r2);
                if (level < 1 || level > 5) {
                    ESP_LOGW(TAG, "set_sensitivity: level %d out of range", level);
                    return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
                }
                i2c_slave_set_sensitivity(level);
                /* No notify (same reasoning as clear_laps): the write
                 * response is the ack. The detector applies the level
                 * within a second via its settings poll. */
                return 0;
            }

            if (strcmp(cmd_s, "set_name") == 0) {
                cJSON *r2 = cJSON_Parse((char *)buf);
                cJSON *nm = r2 ? cJSON_GetObjectItem(r2, "name") : NULL;
                base_name_set((nm && cJSON_IsString(nm) && nm->valuestring) ? nm->valuestring : "");
                if (r2) cJSON_Delete(r2);
                /* No notify - the write response is the ack (same as
                 * clear_laps). The new name reaches the picker on the
                 * next advertising restart, which follows disconnect. */
                return 0;
            }

            /* Unknown command - log the payload so a misbehaving client is
             * visible in the logs. This path answers ATT 0x03 (write not
             * permitted), which Chrome surfaces as "GATT operation not
             * permitted" - so this log line IS the diagnosis. */
            ESP_LOGW(TAG, "LAP_CONTROL: rejected cmd '%s' (payload: %s)",
                     cmd_s, (char *)buf);
            return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
        }

        if (chr_id == 5) { /* OTA_CTRL - JSON control (mirrors the gyroX car) */
            uint8_t jbuf[96];
            uint16_t jlen = OS_MBUF_PKTLEN(ctxt->om);
            if (jlen == 0 || jlen >= sizeof(jbuf)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            os_mbuf_copydata(ctxt->om, 0, jlen, jbuf);
            jbuf[jlen] = '\0';

            cJSON *root = cJSON_Parse((char *)jbuf);
            if (!root || !cJSON_IsObject(root)) {
                if (root) cJSON_Delete(root);
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }

            cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
            const char *cmd_s = cmd && cJSON_IsString(cmd) ? cmd->valuestring : "";

            if (strcmp(cmd_s, "race") == 0) {
                /* Race control: {"cmd":"race","op":"setup|arm|start|",
                 *   "finalize"|"abort"|"remove","fmt":..,"laps":..,
                 *   "secs":..,"mac":"AABBCCDDEEFF"} */
                cJSON *opj = cJSON_GetObjectItem(root, "op");
                const char *op = (opj && cJSON_IsString(opj)) ? opj->valuestring : "";
                int rop = -1;
                if (strcmp(op, "setup") == 0) {
                    cJSON *lj = cJSON_GetObjectItem(root, "laps");
                    rop = race_setup(lj && cJSON_IsNumber(lj) ? lj->valueint : 10);
                } else if (strcmp(op, "arm") == 0) {
                    rop = race_arm();
                } else if (strcmp(op, "start") == 0) {
                    rop = race_start();
                } else if (strcmp(op, "finalize") == 0) {
                    rop = race_finalize();
                } else if (strcmp(op, "abort") == 0) {
                    rop = race_abort();
                } else if (strcmp(op, "remove") == 0) {
                    cJSON *mj = cJSON_GetObjectItem(root, "mac");
                    uint8_t rm[6] = {0};
                    if (mj && cJSON_IsString(mj) && strlen(mj->valuestring) >= 12) {
                        for (int k = 0; k < 6; k++) {
                            unsigned v = 0;
                            sscanf(mj->valuestring + k * 2, "%2x", &v);
                            rm[k] = (uint8_t)v;
                        }
                    }
                    rop = race_remove(rm);
                }
                cJSON_Delete(root);
                return rop == 0 ? 0 : BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }
            if (strcmp(cmd_s, "begin") == 0) {
                cJSON *sz = cJSON_GetObjectItem(root, "size");
                int32_t size = sz && cJSON_IsNumber(sz) ? (int32_t)sz->valueint : 0;

                if (s_ota.in_progress) {
                    /* A stale session (an aborted client, a failed relay,
                     * a mid-stream retry) must not block a fresh one -
                     * cancel it and start clean. */
                    if (s_ota_mutex == NULL) s_ota_mutex = xSemaphoreCreateMutex();
                    xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                    ESP_LOGW(TAG, "Stale OTA session (mode %d) - cancelling it", (int)s_ota.mode);
                    if (s_ota.mode == OTA_MODE_BASE) esp_ota_abort(s_ota.ota);
                    memset(&s_ota, 0, sizeof(s_ota));
                    xSemaphoreGive(s_ota_mutex);
                }

                const esp_partition_t *update = esp_ota_get_next_update_partition(NULL);
                if (!update || size <= 0 || (int32_t)update->size < size) {
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                esp_ota_handle_t ota = 0;
                esp_err_t err = esp_ota_begin(update, OTA_WITH_SEQUENTIAL_WRITES, &ota);
                if (err != ESP_OK) {
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                if (s_ota_mutex == NULL) {
                    s_ota_mutex = xSemaphoreCreateMutex();
                }
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                s_ota.in_progress = true;
                s_ota.mode = OTA_MODE_BASE;
                s_ota.ota = ota;
                s_ota.part = update;
                s_ota.total_size = size;
                s_ota.written_size = 0;
                s_ota.acked_size = 0;
                xSemaphoreGive(s_ota_mutex);

                ESP_LOGI(TAG, "OTA begin: %d bytes -> %s", (int)size, update->label);
                cJSON_Delete(root);
                return 0;
            }

            if (strcmp(cmd_s, "det_begin") == 0) {
                /* Relay target: the DETECTOR's firmware, staged in the
                 * det_stage partition. The detector pulls it over I2C
                 * on its own schedule once the update flag arms. */
                cJSON *sz = cJSON_GetObjectItem(root, "size");
                int32_t size = sz && cJSON_IsNumber(sz) ? (int32_t)sz->valueint : 0;

                if (s_ota.in_progress) {
                    /* A stale session must not block a fresh one. */
                    if (s_ota_mutex == NULL) s_ota_mutex = xSemaphoreCreateMutex();
                    xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                    ESP_LOGW(TAG, "Stale OTA session (mode %d) - cancelling it", (int)s_ota.mode);
                    if (s_ota.mode == OTA_MODE_BASE) esp_ota_abort(s_ota.ota);
                    memset(&s_ota, 0, sizeof(s_ota));
                    xSemaphoreGive(s_ota_mutex);
                }

                esp_err_t err = i2c_slave_det_stage_begin((uint32_t)size);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "det_stage begin failed: %s", esp_err_to_name(err));
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                if (s_ota_mutex == NULL) {
                    s_ota_mutex = xSemaphoreCreateMutex();
                }
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                s_ota.in_progress = true;
                s_ota.mode = OTA_MODE_DET;
                s_ota.ota = 0;
                s_ota.part = NULL;
                s_ota.total_size = size;
                s_ota.written_size = 0;
                s_ota.acked_size = 0;
                xSemaphoreGive(s_ota_mutex);

                ESP_LOGI(TAG, "Detector OTA relay begin: %d bytes -> det_stage", (int)size);
                cJSON_Delete(root);
                return 0;
            }

            if (strcmp(cmd_s, "abort") == 0) {
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                if (s_ota.in_progress && s_ota.mode == OTA_MODE_BASE) {
                    esp_ota_abort(s_ota.ota);
                }
                memset(&s_ota, 0, sizeof(s_ota));
                xSemaphoreGive(s_ota_mutex);
                ESP_LOGW(TAG, "OTA aborted by client");
                maybe_advertise();
                cJSON_Delete(root);
                return 0;
            }

            if (strcmp(cmd_s, "complete") == 0) {
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                bool in_progress = s_ota.in_progress;
                ota_mode_t mode = s_ota.mode;
                esp_ota_handle_t ota = s_ota.ota;
                const esp_partition_t *part = s_ota.part;
                int32_t written = s_ota.written_size;
                int32_t total = s_ota.total_size;
                memset(&s_ota, 0, sizeof(s_ota));
                xSemaphoreGive(s_ota_mutex);

                ESP_LOGD(TAG, "complete: mode=%d in_progress=%d written=%d/%d",
                         (int)mode, (int)in_progress, (int)written, (int)total);
                if (!in_progress) {
                    ESP_LOGW(TAG, "complete with no active session - rejecting");
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                if (mode == OTA_MODE_DET) {
                    /* Seal the staged image: crc32 computed base-side,
                     * update flag armed - the detector now pulls the
                     * image over I2C on its own schedule and reboots
                     * itself when done. No reboot here. */
                    if (written != total) {
                        ESP_LOGW(TAG, "det complete: short stream %d/%d - committing what arrived (the detector CRCs it)", (int)written, (int)total);
                    }
                    esp_err_t err = i2c_slave_det_stage_commit();
                    if (err != ESP_OK) {
                        ESP_LOGE(TAG, "Detector staging commit failed: %s", esp_err_to_name(err));
                        cJSON_Delete(root);
                        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                    }
                    notify_json(conn_handle, s_chr_data_handle,
                                "{\"ok\":true,\"det\":true}");
                    cJSON_Delete(root);
                    maybe_advertise();
                    return 0;
                }

                esp_err_t err = esp_ota_end(ota);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "OTA end failed: %s", esp_err_to_name(err));
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                err = esp_ota_set_boot_partition(part);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "OTA set boot partition failed: %s", esp_err_to_name(err));
                    cJSON_Delete(root);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }

                ESP_LOGI(TAG, "OTA complete: %d bytes -> %s, rebooting", (int)written, part->label);
                cJSON_Delete(root);

                notify_json(conn_handle, s_chr_data_handle,
                            "{\"ok\":true,\"reboot\":true}");
                vTaskDelay(pdMS_TO_TICKS(200));   /* let the ack reach the client */
                esp_restart();
                return 0; /* unreachable */
            }

            ESP_LOGW(TAG, "Unknown OTA ctrl cmd: %s", cmd_s ? cmd_s : "?");
            cJSON_Delete(root);
            return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
        }

        if (chr_id == 6) { /* OTA_DATA - raw binary, WRITE_NO_RSP */
            static uint32_t s_dbg_chunks = 0;
            uint8_t chunk[640];
            uint16_t clen = OS_MBUF_PKTLEN(ctxt->om);
            if (s_dbg_chunks < 3 || s_dbg_chunks % 128 == 0) {
                ESP_LOGD(TAG, "OTA_DATA chunk %u: %u bytes", (unsigned)(s_dbg_chunks + 1), clen);
            }
            s_dbg_chunks++;
            if (clen == 0 || clen >= sizeof(chunk)) {
                ESP_LOGE(TAG, "OTA_DATA bad length: %u", clen);
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            os_mbuf_copydata(ctxt->om, 0, clen, chunk);

            xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
            ota_mode_t mode = s_ota.mode;
            bool ok = s_ota.in_progress;
            esp_ota_handle_t ota = s_ota.ota;
            int32_t written = s_ota.written_size;
            xSemaphoreGive(s_ota_mutex);

            if (!ok) {
                ESP_LOGE(TAG, "OTA_DATA rejected: relay not in progress (mode %d)", (int)mode);
                return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }

            esp_err_t err;
            if (mode == OTA_MODE_DET) {
                err = i2c_slave_det_stage_write(chunk, clen);
            } else {
                err = esp_ota_write(ota, chunk, clen);
            }
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "OTA write failed at %u/%u: %s", (unsigned)written, (unsigned)s_ota.total_size, esp_err_to_name(err));
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                if (mode == OTA_MODE_BASE) esp_ota_abort(ota);
                memset(&s_ota, 0, sizeof(s_ota));
                xSemaphoreGive(s_ota_mutex);
                return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }

            xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
            s_ota.written_size = written + (int32_t)clen;
            int32_t now_written = s_ota.written_size;
            int32_t acked = s_ota.acked_size;
            int32_t total = s_ota.total_size;
            xSemaphoreGive(s_ota_mutex);

            /* Flow-control ack: report flash progress every span, and
             * always for the final chunk, so the client never gets more
             * than its window ahead of reality. Acks ride LAP_DATA. */
            if (now_written - acked >= OTA_ACK_SPAN || now_written >= total) {
                char ack[32];
                int n = snprintf(ack, sizeof(ack), "{\"ota\":%d}", (int)now_written);
                if (n > 0 && n < (int)sizeof(ack)) {
                    notify_json(conn_handle, s_chr_data_handle, ack);
                }
                xSemaphoreTake(s_ota_mutex, portMAX_DELAY);
                s_ota.acked_size = now_written;
                xSemaphoreGive(s_ota_mutex);
            }
            return 0; /* no response for WRITE_NO_RSP */
        }

        return BLE_ATT_ERR_ATTR_NOT_FOUND;
    }

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}


/* GATT registration callback - capture assigned value handles */
static void gatt_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg)
{
    (void)arg;
    if (ctxt->op != BLE_GATT_REGISTER_OP_CHR) return;

    if (ble_uuid_cmp(ctxt->chr.chr_def->uuid, &lap_chr_info_uuid.u) == 0) {
        s_chr_info_handle = ctxt->chr.val_handle;
    } else if (ble_uuid_cmp(ctxt->chr.chr_def->uuid, &lap_chr_data_uuid.u) == 0) {
        s_chr_data_handle = ctxt->chr.val_handle;
    } else if (ble_uuid_cmp(ctxt->chr.chr_def->uuid, &lap_chr_ctrl_uuid.u) == 0) {
        s_chr_ctrl_handle = ctxt->chr.val_handle;
    } else if (ble_uuid_cmp(ctxt->chr.chr_def->uuid, &lap_chr_otac_uuid.u) == 0) {
        s_chr_otac_handle = ctxt->chr.val_handle;
    } else if (ble_uuid_cmp(ctxt->chr.chr_def->uuid, &lap_chr_otad_uuid.u) == 0) {
        s_chr_otad_handle = ctxt->chr.val_handle;
    }
}

/* GATT service definition */
static struct ble_gatt_chr_def lap_chars[] = {
    {
        .uuid = &lap_chr_info_uuid.u,
        .access_cb = chr_access_cb,
        .arg = (void *)2, /* DEVICE_INFO */
        .flags = BLE_GATT_CHR_F_READ,
    },
    {
        .uuid = &lap_chr_data_uuid.u,
        .access_cb = chr_access_cb,
        .arg = (void *)3, /* LAP_DATA */
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
    },
    {
        .uuid = &lap_chr_ctrl_uuid.u,
        .access_cb = chr_access_cb,
        .arg = (void *)4, /* LAP_CONTROL */
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {
        .uuid = &lap_chr_otac_uuid.u,
        .access_cb = chr_access_cb,
        .arg = (void *)5, /* OTA_CTRL */
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {
        .uuid = &lap_chr_otad_uuid.u,
        .access_cb = chr_access_cb,
        .arg = (void *)6, /* OTA_DATA */
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        0, /* terminator */
    },
};

static struct ble_gatt_svc_def lap_svc_defs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &lap_svc_uuid.u,
        .characteristics = lap_chars,
    },
    {
        0, /* terminator */
    },
};

/* Host task */
static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    s_ble_running = false;
    vTaskDelete(NULL);
}

/* Forward declaration - advertising restarts on connect/disconnect. */
static void ble_lap_advertise(void);

/* Re-advertise only when a listener slot is free and no OTA relay is
 * running - advertising concurrently with an active GATT data path
 * interferes with OTA chunk writes on the S3. */
static void maybe_advertise(void) {
    if (s_ota.in_progress) return;
    if (conn_active_count() >= LAP_MAX_CONNECTIONS) {
        ESP_LOGI(TAG, "Listener slots full - advertising paused");
        return;
    }
    ble_lap_advertise();
}

/* GAP event callback */
static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            ESP_LOGW(TAG, "BLE connection failed (status %d) - advertising", event->connect.status);
            maybe_advertise();
            break;
        }
        conn_add(event->connect.conn_handle);
        ESP_LOGI(TAG, "BLE client connected (%d/%d listeners)",
                 conn_active_count(), LAP_MAX_CONNECTIONS);
        /* NimBLE stops advertising when a connection is established -
         * keep advertising while a listener slot remains, so spectators
         * can still find the base. */
        maybe_advertise();
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        conn_remove(event->disconnect.conn.conn_handle);
        ESP_LOGI(TAG, "BLE client disconnected (%d/%d listeners)",
                 conn_active_count(), LAP_MAX_CONNECTIONS);
        maybe_advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        /* Track who enabled lap notifications - only subscribed clients
         * receive lap events. Counts as activity for the idle watchdog. */
        if (event->subscribe.attr_handle == s_chr_data_handle) {
            lap_conn_t *c = conn_find(event->subscribe.conn_handle);
            if (c) {
                c->subscribed = (event->subscribe.cur_notify != 0);
                c->last_seen_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            }
        }
        break;
    default:
        break;
    }
    return 0;
}

/* Advertising */
static void ble_lap_advertise(void)
{
    struct ble_gap_adv_params adv_params = {0};
    struct ble_hs_adv_fields adv_fields = {0};
    struct ble_hs_adv_fields rsp_fields = {0};

    const char *name = base_name_get();
    size_t name_len = strlen(name);
    if (name_len > BLE_HS_ADV_MAX_FIELD_SZ) name_len = BLE_HS_ADV_MAX_FIELD_SZ;

    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN;
    adv_fields.uuids128 = &lap_svc_uuid;
    adv_fields.num_uuids128 = 1;
    adv_fields.uuids128_is_complete = 1;
    ble_gap_adv_set_fields(&adv_fields);

    rsp_fields.name = (const uint8_t *)name;
    rsp_fields.name_len = name_len;
    rsp_fields.name_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&rsp_fields);

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = 0x0020;   /* 20ms */
    adv_params.itvl_max = 0x0040;   /* 40ms */

    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &adv_params,
                      gap_event_cb, NULL);
    ESP_LOGI(TAG, "Advertising as '%s' (connectable)", name);
}

esp_err_t ble_lap_start(void)
{
    if (s_ble_running) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "NimBLE ATT preferred MTU: %d", CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU);
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return err;
    }

    base_name_load();
    ble_svc_gap_device_name_set(s_base_name);

    int rc = ble_gatts_count_cfg(lap_svc_defs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg failed: %d", rc);
        return ESP_ERR_INVALID_STATE;
    }
    rc = ble_gatts_add_svcs(lap_svc_defs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs failed: %d", rc);
        return ESP_ERR_INVALID_STATE;
    }

    ble_hs_cfg.sm_io_cap = BLE_SM_IOACT_NONE;
    ble_hs_cfg.sm_bonding = 0;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 0;

    ble_hs_cfg.gatts_register_cb = gatt_register_cb;

    if (s_reply_queue == NULL) {
        s_reply_queue = xQueueCreate(8, sizeof(ble_reply_t));
        if (s_reply_queue == NULL) {
            ESP_LOGE(TAG, "reply queue alloc failed");
            return ESP_ERR_NO_MEM;
        }
        xTaskCreate(reply_task, "ble_reply", 3072, NULL, 5, NULL);
    }

    xTaskCreate(ble_host_task, "nimble_host", 4096, NULL, 5, NULL);
    vTaskDelay(pdMS_TO_TICKS(500));

    ble_lap_advertise();

    s_ble_running = true;
    ESP_LOGI(TAG, "BLE GATT server started");
    return ESP_OK;
}

void ble_lap_stop(void)
{
    if (!s_ble_running) return;
    ble_gap_adv_stop();
    memset(s_conns, 0, sizeof(s_conns));
    s_ble_running = false;
    ESP_LOGI(TAG, "BLE stopped");
}

/* Idle watchdog: call periodically from the main loop. A connection
 * with no GATT activity for 5 minutes is a zombie (usually a page that
 * connected but failed mid-setup) - it holds a listener slot while
 * serving nobody, so terminate it. The disconnect event cleans up and
 * advertising resumes. */
void ble_lap_service(void)
{
    if (!s_ble_running) return;
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    static uint32_t last_sweep = 0;
    if (now_ms - last_sweep < 1000) return;   /* 1 Hz sweep is plenty */
    last_sweep = now_ms;
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        lap_conn_t *c = &s_conns[i];
        if (c->active && now_ms - c->last_seen_ms >= LAP_IDLE_TIMEOUT_MS) {
            ESP_LOGW(TAG, "Listener idle >5 min - disconnecting to free the slot");
            ble_gap_terminate(c->handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
}

bool ble_lap_is_running(void)
{
    return s_ble_running;
}

esp_err_t ble_lap_notify_lap(const char *car_name,
                             const char *car_mac,
                             uint32_t lap_number,
                             uint32_t lap_time_ms,
                             int race_lap,
                             uint32_t race_time_ms)
{
    cJSON *r = cJSON_CreateObject();
    cJSON_AddStringToObject(r, "event", "lap");
    if (car_name) cJSON_AddStringToObject(r, "car_name", car_name);
    if (car_mac) cJSON_AddStringToObject(r, "car_mac", car_mac);
    cJSON_AddNumberToObject(r, "lap_number", lap_number);
    cJSON_AddNumberToObject(r, "lap_time_ms", lap_time_ms);
    cJSON_AddNumberToObject(r, "lap_time_sec", (double)lap_time_ms / 1000.0);
    if (race_lap >= 0) {
        cJSON_AddNumberToObject(r, "race_lap", race_lap);
        cJSON_AddNumberToObject(r, "race_time_ms", race_time_ms);
    }

    char *json = cJSON_PrintUnformatted(r);
    cJSON_Delete(r);
    if (!json) return ESP_ERR_NO_MEM;

    esp_err_t ret = ESP_OK;
    if (s_chr_data_handle == 0) {
        free(json);
        return ESP_ERR_INVALID_STATE;
    }
    /* Push to every subscribed listener - timing seat plus spectators. */
    int listeners = 0;
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        lap_conn_t *c = &s_conns[i];
        if (c->active && c->subscribed) {
            notify_json(c->handle, s_chr_data_handle, json);
            c->last_seen_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            listeners++;
        }
    }
    if (listeners) {
        ESP_LOGI(TAG, "Notified lap to %d listener(s): %s, %d ms",
                 listeners, car_name ? car_name : "?", lap_time_ms);
    } else {
        ret = ESP_ERR_INVALID_STATE;   /* no listeners - the lap is still stored */
    }

    free(json);
    return ret;
}

/* Broadcast an arbitrary JSON blob to every subscribed listener.
 * Used by the race module (standings, countdown, results). Takes a
 * plain const pointer - notify_json duplicates the string. */
void ble_lap_notify_data(const char *json)
{
    if (s_chr_data_handle == 0 || !json) return;
    for (int i = 0; i < LAP_MAX_CONNECTIONS; i++) {
        lap_conn_t *c = &s_conns[i];
        if (c->active && c->subscribed) {
            notify_json(c->handle, s_chr_data_handle, json);
            c->last_seen_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        }
    }
}