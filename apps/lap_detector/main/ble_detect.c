/* lap_detector - BLE scanning for gyroX car advertisements.
 *
 * Scans continuously for gyroX service UUID (0000A100-...), reads RSSI
 * and car device name from scan responses. Pure observer role - no
 * advertising, no GATT server, no connections.
 */

#include "ble_detect.h"

#include <string.h>
#include <esp_log.h>
#include <esp_err.h>
#include <nimble/nimble_port.h>
#include <host/ble_hs.h>
#include <host/ble_hs_adv.h>
#include <host/ble_uuid.h>
#include <host/ble_gap.h>
#include <services/gap/ble_svc_gap.h>

static const char *TAG = "BLE_DETECT";

/* gyroX service UUID: 0000A100-0000-1000-8000-00805F9B34FB */
static const ble_uuid128_t gyrox_svc_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x00, 0xA1, 0x00, 0x00);

static bool s_scanning = false;
static bool s_host_started = false;
static ble_detect_scan_cb_t s_scan_cb = NULL;
static void *s_scan_cb_arg = NULL;

/* Simple cache of recently-seen cars (MAC -> {rssi, name}) */
#define DETECT_CACHE_MAX 8

typedef struct {
    uint8_t  mac[6];
    int8_t   rssi;
    char     name[21];
    uint32_t last_seen_ms;
    bool     active;
} detect_cache_t;

static detect_cache_t s_cache[DETECT_CACHE_MAX];

static int find_cache_slot(const uint8_t *mac)
{
    for (int i = 0; i < DETECT_CACHE_MAX; i++) {
        if (s_cache[i].active && memcmp(s_cache[i].mac, mac, 6) == 0) {
            return i;
        }
    }
    return -1;
}

static int find_free_slot(void)
{
    for (int i = 0; i < DETECT_CACHE_MAX; i++) {
        if (!s_cache[i].active) {
            return i;
        }
    }
    /* Evict oldest entry */
    int oldest = 0;
    uint32_t oldest_time = s_cache[0].last_seen_ms;
    for (int i = 1; i < DETECT_CACHE_MAX; i++) {
        if (s_cache[i].last_seen_ms < oldest_time) {
            oldest_time = s_cache[i].last_seen_ms;
            oldest = i;
        }
    }
    return oldest;
}

static void cache_update(const uint8_t *mac, int8_t rssi, const char *name,
                         uint32_t now_ms)
{
    int slot = find_cache_slot(mac);
    if (slot < 0) {
        slot = find_free_slot();
    }
    if (slot < 0) return;

    memcpy(s_cache[slot].mac, mac, 6);
    s_cache[slot].rssi = rssi;
    /* Only overwrite the name when a new one arrives. Adv packets carry no
     * name (it lives in the scan response), so a NULL name must never wipe
     * one learned from an earlier scan response. */
    if (name && name[0]) {
        strncpy(s_cache[slot].name, name, sizeof(s_cache[slot].name) - 1);
        s_cache[slot].name[sizeof(s_cache[slot].name) - 1] = '\0';
    }
    s_cache[slot].last_seen_ms = now_ms;
    s_cache[slot].active = true;
}

static int8_t cache_get_rssi(const uint8_t *mac)
{
    int slot = find_cache_slot(mac);
    return slot >= 0 ? s_cache[slot].rssi : -127;
}

static const char *cache_get_name(const uint8_t *mac)
{
    int slot = find_cache_slot(mac);
    return slot >= 0 ? s_cache[slot].name : NULL;
}

/* -------- NimBLE host bring-up -------------------------------------
 * ble_gap_disc() requires an initialized AND synced NimBLE host. The
 * host is booted in ble_detect_start() and discovery begins from the
 * sync callback - starting discovery directly from app_main raced the
 * host and LoadProhibited-crashed inside ble_hs_is_enabled(). */
static void start_discovery(void);   /* defined below */

static volatile bool s_synced = false;

static void on_host_sync(void)
{
    s_synced = true;
    ESP_LOGI(TAG, "NimBLE host synced");
    if (s_scanning) {
        start_discovery();
    }
}

static void on_host_reset(int reason)
{
    s_synced = false;
    ESP_LOGE(TAG, "NimBLE host reset, reason=%d", reason);
}

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();          /* returns only on host shutdown */
    vTaskDelete(NULL);
}

/* Forward declaration - start_discovery() hands this to ble_gap_disc(). */
static int gap_event_cb(struct ble_gap_event *event, void *arg);

/* Start (or restart) the continuous discovery procedure.
 * ACTIVE scanning is required: scan responses (which carry the car's
 * device name) are only delivered to active scanners. The adv packet
 * itself only carries the gyroX service UUID. */
static void start_discovery(void)
{
    struct ble_gap_disc_params params = {0};
    params.itvl = 0x0020;             /* 20 ms (0.625 ms units) */
    params.window = 0x0020;           /* 20 ms -> continuous scanning */
    params.filter_duplicates = 0;     /* need every report for RSSI tracking */
    params.passive = 0;               /* ACTIVE scan - responses carry the name */

    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER,
                          &params, gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "ble_gap_disc failed: %d", rc);
    }
}

/* Does this parsed adv payload contain the gyroX 128-bit service UUID? */
static bool fields_match_gyrox(const struct ble_hs_adv_fields *fields)
{
    for (int i = 0; i < fields->num_uuids128; i++) {
        if (ble_uuid_cmp(&fields->uuids128[i].u, &gyrox_svc_uuid.u) == 0) {
            return true;
        }
    }
    return false;
}

/* GAP event callback: handle scan results.
 *
 * This NimBLE build delivers adv data and scan responses as SEPARATE
 * BLE_GAP_EVENT_DISC reports sharing the same advertiser address:
 *   - adv report:  carries the gyroX 128-bit service UUID, no name
 *   - scan rsp:    carries the device name (active scanning only)
 * Both refresh the cache; the scan callback fires for uuid-bearing
 * reports and for scan responses of already-known cars. */
static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        struct ble_gap_disc_desc *desc = &event->disc;
        struct ble_hs_adv_fields fields;

        if (desc->data == NULL || desc->length_data == 0) return 0;
        if (ble_hs_adv_parse_fields(&fields, desc->data, desc->length_data) != 0) {
            return 0;
        }

        bool has_uuid = fields_match_gyrox(&fields);
        int  known    = find_cache_slot(desc->addr.val);

        /* Ignore scan responses from devices never identified as a gyroX
         * car - otherwise every random phone/watch nearby pollutes the
         * cache (we scan all devices actively). */
        if (!has_uuid && known < 0) return 0;

        /* Extract the name if this report carries one (scan rsp) */
        char name[21] = {0};
        if (fields.name_len > 0) {
            size_t n = fields.name_len;
            if (n > sizeof(name) - 1) n = sizeof(name) - 1;
            memcpy(name, fields.name, n);
            name[n] = '\0';
        }

        uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
        cache_update(desc->addr.val, desc->rssi, name[0] ? name : NULL, now_ms);

        if (s_scan_cb) {
            const char *cached = cache_get_name(desc->addr.val);
            s_scan_cb(desc->addr.val, desc->rssi,
                      (cached && cached[0]) ? cached : NULL,
                      s_scan_cb_arg);
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE:
        /* Defensive restart - BLE_HS_FOREVER should never complete on its
         * own, but the controller can end the procedure under pressure. */
        if (s_scanning) {
            start_discovery();
        }
        return 0;

    default:
        return 0;
    }
}

esp_err_t ble_detect_start(void)
{
    if (s_scanning) {
        return ESP_OK;
    }

    if (!s_host_started) {
        esp_err_t err = nimble_port_init();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
            return err;
        }

        /* Observer only - no pairing, no connections */
        ble_hs_cfg.sm_io_cap = BLE_SM_IOACT_NONE;
        ble_hs_cfg.sm_bonding = 0;
        ble_hs_cfg.sm_mitm = 0;
        ble_hs_cfg.sm_sc = 0;

        /* Discovery starts from the sync callback - the host must be up. */
        ble_hs_cfg.sync_cb = on_host_sync;
        ble_hs_cfg.reset_cb = on_host_reset;

        xTaskCreate(ble_host_task, "nimble_host", 4096, NULL, 5, NULL);
        s_host_started = true;
    }

    s_scanning = true;
    /* If the host already synced (start/stop/start cycle), kick discovery
     * now; otherwise on_host_sync starts it the moment the host is up. */
    if (s_synced) {
        start_discovery();
    }

    ESP_LOGI(TAG, "BLE scanning requested (waiting for host sync)");
    return ESP_OK;
}

void ble_detect_stop(void)
{
    if (!s_scanning) {
        return;
    }
    ble_gap_disc_cancel();
    s_scanning = false;
    ESP_LOGI(TAG, "BLE scanning stopped");
}

bool ble_detect_is_running(void)
{
    return s_scanning;
}

int8_t ble_detect_get_rssi(const uint8_t *mac_addr)
{
    return cache_get_rssi(mac_addr);
}

const char *ble_detect_get_name(const uint8_t *mac_addr)
{
    return cache_get_name(mac_addr);
}

void ble_detect_set_scan_cb(ble_detect_scan_cb_t cb, void *arg)
{
    s_scan_cb = cb;
    s_scan_cb_arg = arg;
}