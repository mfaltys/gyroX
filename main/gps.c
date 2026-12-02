/* gyroX - GPS speed telemetry over the expansion port (GP-02-Kit / AT6558R)
 * Minimal listener: does NOT send any commands to the module. Listens on UART1
 * for NMEA 0183 at 9600 baud (documented default), fallback sweep to 115200
 * after 10 seconds of silence. Reports whatever the module streams. */

#include "gps.h"
#include "config.h"

#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <inttypes.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>
#include <driver/gpio.h>
#include <driver/uart.h>

static const char *TAG = "GPS";

#define GPS_UART         UART_NUM_1
#define GPS_BAUD_DEFAULT 9600
#define GPS_BAUD_FAST    115200
#define GPS_TASK_STACK   4096
#define GPS_TASK_PRIO    4
#define GPS_RX_RING      2048
#define SPD_2KMH   20
#define SPD_1KMH   10
#define SPD_3KMH   30
#define SPD_MIN_VALID 50   /* 5.0 km/h - below this, treat as GPS drift, not motion */
#define T030_ARM   8
#define T030_DONE  483

typedef enum { PH_LISTEN_9600, PH_LISTEN_115200, PH_RUN } gps_phase_t;

static TaskHandle_t s_task = NULL;
static volatile bool s_stop = false;
static volatile bool s_running = false;
static gpio_num_t s_pin = GPIO_NUM_NC;
static gps_live_t s_live;
static volatile bool s_dirty = false;
static gps_phase_t s_phase = PH_LISTEN_9600;
static int64_t s_phase_deadline_us = 0;
static char s_line[136];
static int s_line_len = 0;
static int64_t s_last_epoch_us = 0;
static int32_t s_last_speed_x10 = 0;
static int64_t s_last_move_us = 0;
static float s_dist_f = 0.0f;
static float s_moving_f = 0.0f;
static bool s_run_active = false;
static int64_t s_run_start_us = 0;
static int32_t s_run_top_x10 = 0;
static int32_t s_run_max_g_x100 = 0;
static bool s_was_stopped = true;
static int64_t s_still_since_us = 0;
static int64_t s_move_pending_us = 0;
static bool s_t030_armed = true;
static bool s_t030_timing = false;
static int64_t s_t030_slow_us = 0;
static int64_t s_t030_start_us = 0;
static float s_g_pend = 0.0f;
static bool s_g_pend_ok = false;
static int64_t s_last_flush_us = 0;
static int32_t s_epoch_cnt = 0;
static int64_t s_last_valid_us = 0;

/* run-summary ring entry - 6 bytes, one NVS blob (spec 3.4) */
typedef struct __attribute__((packed)) {
    uint16_t dur_s;
    uint16_t top_kmh_x10;
    uint8_t  max_g_x10;
    uint8_t  flags;
} gps_run_entry_t;

_Static_assert(sizeof(gps_run_entry_t) == GPS_HIST_ENTRY_BYTES, "hist entry size");

static void gps_flush(void)
{
    if (!s_dirty) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_i32(h, CFG_GPS_MAX_SPD, s_cfg.gps_max_spd);
    nvs_set_i32(h, CFG_GPS_MAX_G, s_cfg.gps_max_g);
    nvs_set_i32(h, CFG_GPS_MAX_G_KPH, s_cfg.gps_max_g_kph);
    nvs_set_i32(h, CFG_GPS_DIST, s_cfg.gps_dist);
    nvs_set_i32(h, CFG_GPS_MOVING, s_cfg.gps_moving);
    nvs_set_i32(h, CFG_GPS_030, s_cfg.gps_030);
    nvs_set_i32(h, CFG_GPS_RUNS, s_cfg.gps_runs);
    nvs_set_blob(h, CFG_GPS_HIST, s_cfg.gps_hist, sizeof(s_cfg.gps_hist));
    nvs_set_i32(h, CFG_GPS_HIST_N, s_cfg.gps_hist_n);
    nvs_commit(h);
    nvs_close(h);
    s_dirty = false;
}

static void gps_stats_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    int32_t v;
    if (nvs_get_i32(h, CFG_GPS_MAX_SPD, &v) == ESP_OK) s_cfg.gps_max_spd = v;
    if (nvs_get_i32(h, CFG_GPS_MAX_G, &v) == ESP_OK) s_cfg.gps_max_g = v;
    if (nvs_get_i32(h, CFG_GPS_MAX_G_KPH, &v) == ESP_OK) s_cfg.gps_max_g_kph = v;
    if (nvs_get_i32(h, CFG_GPS_DIST, &v) == ESP_OK) s_cfg.gps_dist = v;
    if (nvs_get_i32(h, CFG_GPS_MOVING, &v) == ESP_OK) s_cfg.gps_moving = v;
    if (nvs_get_i32(h, CFG_GPS_030, &v) == ESP_OK) s_cfg.gps_030 = v;
    if (nvs_get_i32(h, CFG_GPS_RUNS, &v) == ESP_OK) s_cfg.gps_runs = v;
    if (nvs_get_i32(h, CFG_GPS_HIST_N, &v) == ESP_OK) s_cfg.gps_hist_n = v;
    size_t sz = sizeof(s_cfg.gps_hist);
    nvs_get_blob(h, CFG_GPS_HIST, s_cfg.gps_hist, &sz);
    nvs_close(h);
    if (s_cfg.gps_hist_n < 0 || s_cfg.gps_hist_n > GPS_HIST_ENTRIES) s_cfg.gps_hist_n = 0;
    s_dist_f = (float)s_cfg.gps_dist;
    s_moving_f = (float)s_cfg.gps_moving;
}

void gps_reset_session(void)
{
    s_cfg.gps_max_spd = 0;
    s_cfg.gps_max_g = 0;
    s_cfg.gps_max_g_kph = 0;
    s_cfg.gps_dist = 0;
    s_cfg.gps_moving = 0;
    s_cfg.gps_030 = 0;
    s_cfg.gps_runs = 0;
    s_cfg.gps_hist_n = 0;
    memset(s_cfg.gps_hist, 0, sizeof(s_cfg.gps_hist));
    s_dist_f = 0.0f;
    s_moving_f = 0.0f;
    s_run_active = false;
    s_was_stopped = true;
    s_t030_armed = true;
    s_t030_timing = false;
    s_dirty = true;
    gps_flush();
    ESP_LOGI(TAG, "Session stats reset");
}

void gps_feed_accel(float a_total_g)
{
    if (!s_running) {
        return;
    }
    float dyn = a_total_g - 1.0f;
    if (dyn < 0.0f) {
        dyn = 0.0f;
    }
    int64_t now = esp_timer_get_time();
    bool moving = (s_last_speed_x10 >= SPD_2KMH) ||
                  (s_last_move_us != 0 && now - s_last_move_us < 2000000);
    if (!moving) {
        s_g_pend_ok = false;
        return;
    }
    float rec_session = (float)s_cfg.gps_max_g / 100.0f;
    float rec_run = s_run_active ? (float)s_run_max_g_x100 / 100.0f : -1.0f;
    bool above = (dyn > rec_session) || (dyn > rec_run);

    if (above) {
        bool prev_above = s_g_pend_ok &&
                          (s_g_pend > rec_session || s_g_pend > rec_run);
        if (prev_above) {
            float peak = dyn > s_g_pend ? dyn : s_g_pend;
            int32_t x100 = (int32_t)(peak * 100.0f + 0.5f);
            if (x100 > s_cfg.gps_max_g) {
                s_cfg.gps_max_g = x100;
                s_cfg.gps_max_g_kph = s_last_speed_x10;
                s_dirty = true;
                ESP_LOGI(TAG, "Max G %.2f at %d.%d km/h",
                         (double)peak, (int)(s_last_speed_x10 / 10),
                         (int)(s_last_speed_x10 % 10));
            }
            if (s_run_active && x100 > s_run_max_g_x100) {
                s_run_max_g_x100 = x100;
            }
        }
        s_g_pend = dyn;
        s_g_pend_ok = true;
    } else {
        s_g_pend_ok = false;
    }
}

static bool hex2(const char *p, uint8_t *out)
{
    int v = 0;
    for (int i = 0; i < 2; i++) {
        char c = p[i];
        int d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
        else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
        else return false;
        v = (v << 4) | d;
    }
    *out = (uint8_t)v;
    return true;
}

static int split_fields(char *s, char *fields[], int maxf)
{
    int n = 0;
    fields[n++] = s;
    for (char *p = s; *p && n < maxf; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

static void run_close(int64_t now)
{
    if (!s_run_active) {
        return;
    }
    s_run_active = false;
    s_was_stopped = true;
    s_still_since_us = 0;
    int32_t dur = (int32_t)((now - s_run_start_us) / 1000000);
    gps_run_entry_t e;
    memset(&e, 0, sizeof(e));
    e.dur_s = (uint16_t)(dur > 65535 ? 65535 : dur);
    e.top_kmh_x10 = (uint16_t)(s_run_top_x10 > 65535 ? 65535 : s_run_top_x10);
    e.max_g_x10 = (uint8_t)((s_run_max_g_x100 / 10) > 255 ? 255 : (s_run_max_g_x100 / 10));
    e.flags = 0;
    int idx = (int)(s_cfg.gps_runs % GPS_HIST_ENTRIES);
    memcpy(&s_cfg.gps_hist[idx * GPS_HIST_ENTRY_BYTES], &e, sizeof(e));
    if (s_cfg.gps_hist_n < GPS_HIST_ENTRIES) {
        s_cfg.gps_hist_n++;
    }
    s_cfg.gps_runs++;
    s_dirty = true;
    gps_flush();
    ESP_LOGI(TAG, "Run %" PRId32 " closed: %" PRIu32 " s, top %d.%d km/h",
             s_cfg.gps_runs, (uint32_t)e.dur_s,
             (int)(e.top_kmh_x10 / 10), (int)(e.top_kmh_x10 % 10));
}

static void on_speed_sample(int32_t spd_x10, bool fix, int64_t now)
{
    s_live.speed_kmh_x10 = fix ? spd_x10 : 0;
    s_live.fix = fix;
    s_last_speed_x10 = fix ? spd_x10 : 0;

    if (!fix) {
        return;
    }

    float dt = 0.0f;
    if (s_last_epoch_us != 0 && now > s_last_epoch_us) {
        dt = (float)(now - s_last_epoch_us) / 1e6f;
        if (dt > 0.5f) dt = 0.5f;
    }
    s_last_epoch_us = now;

    if (spd_x10 >= SPD_MIN_VALID) {
        s_dist_f += ((float)spd_x10 / 10.0f) / 3.6f * dt;
        s_cfg.gps_dist = (int32_t)s_dist_f;
        if (spd_x10 >= SPD_1KMH) {
            s_moving_f += dt;
            s_cfg.gps_moving = (int32_t)s_moving_f;
        }
        if (spd_x10 >= SPD_2KMH) {
            s_last_move_us = now;
        }
    }

    if (spd_x10 > s_cfg.gps_max_spd) {
        s_cfg.gps_max_spd = spd_x10;
        s_dirty = true;
    }

    if (!s_run_active) {
        if (spd_x10 >= SPD_3KMH) {
            if (s_move_pending_us == 0) s_move_pending_us = now;
            if (s_was_stopped && now - s_move_pending_us >= 2000000) {
                s_run_active = true;
                s_run_start_us = now;
                s_run_top_x10 = spd_x10;
                s_run_max_g_x100 = 0;
                s_was_stopped = false;
                s_move_pending_us = 0;
                ESP_LOGI(TAG, "Run started");
            }
        } else {
            s_move_pending_us = 0;
        }
    } else {
        if (spd_x10 > s_run_top_x10) s_run_top_x10 = spd_x10;
        if (spd_x10 < SPD_1KMH) {
            if (s_still_since_us == 0) s_still_since_us = now;
            if (now - s_still_since_us >= 10000000) {
                run_close(now);
            }
        } else {
            s_still_since_us = 0;
        }
    }

    if (spd_x10 < T030_ARM) {
        if (s_t030_slow_us == 0) s_t030_slow_us = now;
        if (!s_t030_armed && now - s_t030_slow_us >= 2000000) s_t030_armed = true;
    } else {
        s_t030_slow_us = 0;
        if (s_t030_armed && !s_t030_timing) {
            s_t030_timing = true;
            s_t030_start_us = now;
            s_t030_armed = false;
        }
    }
    if (s_t030_timing) {
        if (spd_x10 >= T030_DONE) {
            s_cfg.gps_030 = (int32_t)((now - s_t030_start_us) / 10000);
            s_t030_timing = false;
            s_dirty = true;
            ESP_LOGI(TAG, "0-30: %d.%02d s",
                     (int)(s_cfg.gps_030 / 100), (int)(s_cfg.gps_030 % 100));
        } else if (spd_x10 < T030_ARM) {
            s_t030_timing = false;
        }
    }
}

static void parse_line(char *s)
{
    if (s[0] != '$') {
        return;
    }
    char *star = strchr(s, '*');
    if (!star || star - s < 8) {
        return;
    }
    uint8_t cs = 0;
    for (const char *p = s + 1; p < star; p++) {
        cs ^= (uint8_t)*p;
    }
    uint8_t want = 0;
    if (!hex2(star + 1, &want) || cs != want) {
        return;
    }

    s_live.seen = true;
    s_live.ready = true;
    s_epoch_cnt++;
    s_last_valid_us = esp_timer_get_time();

    if (strncmp(s + 3, "RMC", 3) == 0) {
        char *f[14];
        int n = split_fields(s, f, 14);
        if (n < 9) return;
        bool fix = (f[2][0] == 'A');
        int32_t spd_x10 = 0;
        if (fix) {
            float knots = strtof(f[7], NULL);
            spd_x10 = (int32_t)(knots * 1.852f * 10.0f + 0.5f);
        }
        on_speed_sample(spd_x10, fix, esp_timer_get_time());
    } else if (strncmp(s + 3, "GGA", 3) == 0) {
        char *f[16];
        int n = split_fields(s, f, 16);
        if (n < 8) return;
        s_live.sats = (int32_t)atoi(f[7]);
    }
}

static void feed_byte(char c)
{
    if (c == '\r') {
        return;
    }
    if (c == '\n') {
        if (s_line_len > 0) {
            s_line[s_line_len] = '\0';
            parse_line(s_line);
            s_line_len = 0;
        }
        return;
    }
    if (c == '$') {
        s_line_len = 0;
    }
    if (s_line_len < (int)sizeof(s_line) - 1) {
        s_line[s_line_len++] = c;
    } else {
        s_line_len = 0;
    }
}

static void enter_listen(int32_t baud, int64_t now)
{
    s_phase_deadline_us = now + 10000000;   /* 10 s at this baud */
    uart_set_baudrate(GPS_UART, baud);
    uart_flush_input(GPS_UART);
}

static void gps_task(void *arg)
{
    (void)arg;
    gps_stats_load();

    enter_listen(GPS_BAUD_DEFAULT, esp_timer_get_time());
    int64_t rate_tick_us = esp_timer_get_time() + 1000000;
    ESP_LOGI(TAG, "Probing for the GNSS module on GPIO %d (UART1)", (int)s_pin);

    while (!s_stop) {
        uint8_t buf[256];
        int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), pdMS_TO_TICKS(30));
        int64_t now = esp_timer_get_time();
        if (n > 0) {
            for (int i = 0; i < n; i++) {
                feed_byte((char)buf[i]);
            }
        }

        /* Enter run mode on first valid NMEA */
        if (s_phase != PH_RUN && s_live.ready) {
            s_phase = PH_RUN;
            ESP_LOGI(TAG, "NMEA detected - GPS stream running");
        }

        if (now >= rate_tick_us) {
            s_live.rate_hz = s_epoch_cnt;
            s_epoch_cnt = 0;
            rate_tick_us = now + 1000000;
        }

        switch (s_phase) {
        case PH_LISTEN_9600:
            if (now >= s_phase_deadline_us) {
                ESP_LOGI(TAG, "No NMEA at 9600 after 10 s - sweeping to 115200");
                enter_listen(GPS_BAUD_FAST, now);
            }
            break;
        case PH_LISTEN_115200:
            if (now >= s_phase_deadline_us) {
                ESP_LOGW(TAG, "No NMEA at 9600/115200 - check SIG wiring, power-cycle the module");
                enter_listen(GPS_BAUD_DEFAULT, now);
            }
            break;
        case PH_RUN:
            if (s_last_valid_us != 0 && now - s_last_valid_us > 15000000) {
                ESP_LOGW(TAG, "NMEA lost - re-probing at 9600");
                enter_listen(GPS_BAUD_DEFAULT, now);
            }
            break;
        }

        if (s_dirty && now - s_last_flush_us >= 60000000) {
            s_last_flush_us = now;
            gps_flush();
        }
    }

    gps_flush();
    uart_driver_delete(GPS_UART);
    s_running = false;
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t gps_start(gpio_num_t pin)
{
    if (s_running || s_task) {
        return ESP_ERR_INVALID_STATE;
    }
    s_pin = pin;
    memset(&s_live, 0, sizeof(s_live));
    s_line_len = 0;
    s_last_speed_x10 = 0;
    s_last_move_us = 0;
    s_run_active = false;
    s_was_stopped = true;
    s_still_since_us = 0;
    s_move_pending_us = 0;
    s_run_top_x10 = 0;
    s_run_max_g_x100 = 0;
    s_t030_armed = true;
    s_t030_timing = false;
    s_t030_slow_us = 0;
    s_g_pend_ok = false;
    s_dirty = false;
    s_last_flush_us = esp_timer_get_time();

    if (uart_driver_install(GPS_UART, GPS_RX_RING, 0, 0, NULL, 0) != ESP_OK) {
        ESP_LOGE(TAG, "UART1 install failed - GPS disabled");
        return ESP_FAIL;
    }
    uart_set_baudrate(GPS_UART, GPS_BAUD_DEFAULT);
    uart_set_pin(GPS_UART, UART_PIN_NO_CHANGE, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    s_stop = false;
    s_running = true;
    if (xTaskCreate(gps_task, "gps", GPS_TASK_STACK, NULL, GPS_TASK_PRIO, &s_task) != pdTRUE) {
        uart_driver_delete(GPS_UART);
        s_running = false;
        s_task = NULL;
        ESP_LOGE(TAG, "GPS task create failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void gps_stop(void)
{
    if (!s_running) {
        return;
    }
    s_stop = true;
    int guard = 100;
    while (s_running && guard-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (s_running) {
        ESP_LOGW(TAG, "GPS task did not stop cleanly");
    }
}

bool gps_running(void) { return s_running; }
const gps_live_t *gps_get_live(void) { return &s_live; }
