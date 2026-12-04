/* race.c - race mode state machine for the lap base station. See race.h. */

#include "race.h"
#include "i2c_slave.h"

#include <string.h>
#include <stdio.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#define LAP_RACE_MAX        8
#define LAP_RACE_LAPS_MAX   32
#define RACE_SEEN_WINDOW_MS 3000   /* presence fresher than this = staged */
#define RACE_COUNTDOWN_MS   4000   /* 3 beeps + GO */
#define RACE_WINDOW_MIN_MS  60000   /* minimum finishing window */

static const char *TAG = "RACE";

typedef enum {
    RACE_IDLE = 0, RACE_ARMING, RACE_COUNTDOWN, RACE_RUNNING,
    RACE_FINISHING, RACE_FINISHED
} race_state_t;

typedef struct {
    uint8_t  mac[6];
    char     name[21];
    uint8_t  laps;                 /* completed laps (launch not counted) */
    uint32_t cross[LAP_RACE_LAPS_MAX + 1]; /* crossing time per lap number */
    uint32_t last_ms;
    uint32_t best_ms;
    uint8_t  launched;             /* launch pass seen after GO */
    uint8_t  finished;
    uint32_t finish_ms;
    uint8_t  in_field;
} race_racer_t;

typedef struct {
    uint8_t  mac[6];
    char     name[21];
    int8_t   rssi;
    uint32_t seen_ms;
    uint8_t  excluded;
} race_seen_t;

static SemaphoreHandle_t s_mux;
static race_notify_fn s_notify;

static race_state_t s_state = RACE_IDLE;
static uint32_t s_goal_laps = 10;
static race_racer_t s_r[LAP_RACE_MAX];
static race_seen_t  s_seen[LAP_RACE_MAX];
static uint32_t s_go_ms, s_window_end_ms;
static int      s_cd_next;        /* countdown beeps remaining (3..1) */
static uint32_t s_cd_fire_ms;     /* next beep fire time */

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

static const char *state_name(race_state_t st)
{
    switch (st) {
    case RACE_ARMING: return "arming";
    case RACE_COUNTDOWN: return "countdown";
    case RACE_RUNNING: return "running";
    case RACE_FINISHING: return "finishing";
    case RACE_FINISHED: return "finished";
    default: return "idle";
    }
}

/* Broadcast: takes ownership of the malloc'd JSON string. */
static void race_broadcast(char *json)
{
    if (!json) return;
    if (s_notify) { s_notify(json); return; }
    free(json);
}

static void broadcast_state(void)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return;
    cJSON_AddStringToObject(o, "race", "state");
    cJSON_AddStringToObject(o, "s", state_name(s_state));
    char *j = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    race_broadcast(j);
}

static race_racer_t *find_racer(const uint8_t *mac)
{
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (s_r[i].in_field && memcmp(s_r[i].mac, mac, 6) == 0) return &s_r[i];
    }
    return NULL;
}

static int field_count(void)
{
    int n = 0;
    for (int i = 0; i < LAP_RACE_MAX; i++) if (s_r[i].in_field) n++;
    return n;
}

static race_racer_t *alloc_racer(const uint8_t *mac)
{
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (!s_r[i].in_field) {
            memset(&s_r[i], 0, sizeof(s_r[i]));
            memcpy(s_r[i].mac, mac, 6);
            s_r[i].in_field = 1;
            return &s_r[i];
        }
    }
    return NULL;
}

/* Place order: finishers first (by finish time), then by laps desc,
 * ties by earliest last crossing. */
static int place_cmp(const void *a, const void *b)
{
    const race_racer_t *x = *(const race_racer_t *const *)a;
    const race_racer_t *y = *(const race_racer_t *const *)b;
    if (x->finished != y->finished) return y->finished - x->finished;
    if (x->finished && y->finished && x->finish_ms != y->finish_ms)
        return (x->finish_ms < y->finish_ms) ? -1 : 1;
    if (x->laps != y->laps) return (int)y->laps - (int)x->laps;
    uint32_t cx = x->cross[x->laps + 1 < LAP_RACE_LAPS_MAX ? x->laps + 1 : x->laps];
    uint32_t cy = y->cross[y->laps + 1 < LAP_RACE_LAPS_MAX ? y->laps + 1 : y->laps];
    if (cx != cy) return (cx < cy) ? -1 : 1;
    return 0;
}

/* Standings JSON; placed[] holds LAP_RACE_MAX racer pointers in place
 * order; returns the malloc'd JSON (ownership passes to the broadcast). */
static char *standings_json(const char *ev, const race_racer_t *placed[])
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;
    cJSON_AddStringToObject(o, "race", ev);
    cJSON_AddStringToObject(o, "st", state_name(s_state));
    cJSON_AddNumberToObject(o, "goal", (double)s_goal_laps);
    cJSON *arr = cJSON_AddArrayToObject(o, "rs");
    uint32_t lead_laps = 0;
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (placed[i] && placed[i]->laps > lead_laps) lead_laps = placed[i]->laps;
    }
    for (int i = 0; i < LAP_RACE_MAX && placed[i]; i++) {
        const race_racer_t *r = placed[i];
        cJSON *e = cJSON_CreateObject();
        cJSON_AddStringToObject(e, "n", r->name[0] ? r->name : "car");
        char mh[13];
        for (int k = 0; k < 6; k++) snprintf(&mh[k * 2], 3, "%02X", r->mac[k]);
        mh[12] = 0;
        cJSON_AddStringToObject(e, "m", mh);
        cJSON_AddNumberToObject(e, "l", r->laps);
        cJSON_AddNumberToObject(e, "last", (double)r->last_ms);
        cJSON_AddNumberToObject(e, "best", (double)r->best_ms);
        int dn = (int)lead_laps - (int)r->laps;
        cJSON_AddNumberToObject(e, "dn", dn);
        int gap = -1;
        if (dn == 0 && i > 0 && placed[0] &&
            r->laps >= 1 && r->laps < LAP_RACE_LAPS_MAX) {
            uint32_t lc = r->cross[r->laps + 1 <= LAP_RACE_LAPS_MAX ? r->laps + 1 : r->laps];
            uint32_t llc = placed[0]->cross[r->laps + 1 <= LAP_RACE_LAPS_MAX ? r->laps + 1 : r->laps];
            if (lc && llc && lc > llc) gap = (int)(lc - llc);
        }
        cJSON_AddNumberToObject(e, "gap", gap);
        cJSON_AddNumberToObject(e, "fin", r->finished);
        if (r->finished) cJSON_AddNumberToObject(e, "tm", (double)r->finish_ms);
        cJSON_AddItemToArray(arr, e);
    }
    char *j = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    return j;
}

static void broadcast_standings(const char *ev)
{
    const race_racer_t *placed[LAP_RACE_MAX + 1];
    int n = 0;
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (s_r[i].in_field) placed[n++] = &s_r[i];
    }
    if (n == 0) return;
    qsort(placed, n, sizeof(placed[0]), place_cmp);
    for (int i = n; i <= LAP_RACE_MAX; i++) placed[i] = NULL;
    char *j = standings_json(ev, placed);
    race_broadcast(j);
}

static void enter_finishing(uint32_t leader_avg)
{
    s_state = RACE_FINISHING;
    uint32_t window = leader_avg * 2;
    if (window < RACE_WINDOW_MIN_MS) window = RACE_WINDOW_MIN_MS;
    s_window_end_ms = now_ms() + window;
    ESP_LOGI(TAG, "Race finishing - window %u ms", (unsigned)window);
    cJSON *o = cJSON_CreateObject();
    if (o) {
        cJSON_AddStringToObject(o, "race", "finishing");
        cJSON_AddNumberToObject(o, "window", (double)window);
        char *j = cJSON_PrintUnformatted(o);
        cJSON_Delete(o);
        race_broadcast(j);
    }
}

static void finish_race(void)
{
    s_state = RACE_FINISHED;
    ESP_LOGI(TAG, "Race finished");
    broadcast_standings("finished");
}

void race_init(void)
{
    s_mux = xSemaphoreCreateMutex();
}

void race_set_notify(race_notify_fn fn)
{
    s_notify = fn;
}

void race_on_presence(const uint8_t *mac, const char *name, int8_t rssi)
{
    if (!mac || !s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    uint32_t now = now_ms();

    /* Update the seen table (find by mac, else reuse the stalest slot). */
    race_seen_t *slot = NULL, *stale = &s_seen[0];
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (memcmp(s_seen[i].mac, mac, 6) == 0) { slot = &s_seen[i]; break; }
        if (s_seen[i].seen_ms < stale->seen_ms) stale = &s_seen[i];
        if (!slot && s_seen[i].seen_ms == 0) { slot = &s_seen[i]; break; }
    }
    if (!slot) slot = stale;
    memcpy(slot->mac, mac, 6);
    if (name) {
        strncpy(slot->name, name, sizeof(slot->name) - 1);
        slot->name[sizeof(slot->name) - 1] = 0;
    }
    slot->rssi = rssi;
    slot->seen_ms = now;

    /* ARMING: auto-join the field. */
    if (s_state == RACE_ARMING && !slot->excluded) {
        race_racer_t *r = find_racer(mac);
        if (r) {
            if (name && name[0]) strncpy(r->name, name, sizeof(r->name) - 1);
        } else if (field_count() < LAP_RACE_MAX) {
            race_racer_t *nr = alloc_racer(mac);
            if (nr && name && name[0]) strncpy(nr->name, name, sizeof(nr->name) - 1);
            ESP_LOGI(TAG, "Racer staged: %s", (nr && nr->name[0]) ? nr->name : "car");
        }
    }
    xSemaphoreGive(s_mux);
}

void race_on_lap(const uint8_t *mac, const char *name, uint32_t lap_ms)
{
    if (!mac || !s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    uint32_t now = now_ms();

    if (s_state == RACE_COUNTDOWN) {
        /* An early launch during the countdown - mark it so the racer's
         * first post-GO pass is not mistaken for the launch. */
        race_racer_t *r = find_racer(mac);
        if (r) r->launched = 1;
        xSemaphoreGive(s_mux);
        return;
    }
    if (s_state != RACE_RUNNING && s_state != RACE_FINISHING) {
        xSemaphoreGive(s_mux);
        return;
    }
    race_racer_t *r = find_racer(mac);
    if (!r) { xSemaphoreGive(s_mux); return; }
    if (r->finished) { xSemaphoreGive(s_mux); return; }  /* cruising after finish */
    if (name && name[0]) strncpy(r->name, name, sizeof(r->name) - 1);

    if (!r->launched) {
        /* The launch pass: every staged car departs the line at GO, which
         * fires one pass event per car - that is the start of lap 1, not
         * a completed lap. */
        r->launched = 1;
        broadcast_standings("standings");
        xSemaphoreGive(s_mux);
        return;
    }

    /* Counted crossing: completes lap (laps + 1). */
    if (r->laps < LAP_RACE_LAPS_MAX) r->laps++;
    int idx = r->laps;
    if (idx <= LAP_RACE_LAPS_MAX) r->cross[idx] = now;
    /* Lap 1 is measured from GO - reaction and launch are part of the
     * race. Later laps are crossing-to-crossing. */
    uint32_t lap_time = (idx == 1) ? (now - s_go_ms) : lap_ms;
    r->last_ms = lap_time;
    if (r->best_ms == 0 || (lap_time && lap_time < r->best_ms)) r->best_ms = lap_time;

    /* First across this lap number = the leader lap - one callout per
     * lap, regardless of field size. */
    int first = 1;
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (s_r[i].in_field && &s_r[i] != r && s_r[i].cross[idx]) first = 0;
    }
    if (first) {
        cJSON *lo = cJSON_CreateObject();
        if (lo) {
            cJSON_AddStringToObject(lo, "race", "leaderlap");
            cJSON_AddStringToObject(lo, "n", r->name[0] ? r->name : "car");
            cJSON_AddNumberToObject(lo, "lap", idx);
            cJSON_AddNumberToObject(lo, "ms", (double)lap_time);
            char *lj = cJSON_PrintUnformatted(lo);
            cJSON_Delete(lo);
            race_broadcast(lj);
        }
    }

    if (r->laps >= s_goal_laps) {
        r->finished = 1;
        r->finish_ms = now;
        int any_before = 0;
        for (int i = 0; i < LAP_RACE_MAX; i++) {
            if (s_r[i].in_field && &s_r[i] != r && s_r[i].finished) any_before = 1;
        }
        if (!any_before) {
            /* The finish gun: the first racer across the final lap. */
            cJSON *fo = cJSON_CreateObject();
            if (fo) {
                cJSON_AddStringToObject(fo, "race", "firstfinish");
                cJSON_AddStringToObject(fo, "n", r->name[0] ? r->name : "car");
                char *fj = cJSON_PrintUnformatted(fo);
                cJSON_Delete(fo);
                race_broadcast(fj);
            }
        }
        if (s_state == RACE_RUNNING) {
            uint32_t avg = r->laps ? (now - s_go_ms) / r->laps : 0;
            enter_finishing(avg);
        }
    }

    broadcast_standings("standings");

    if (s_state == RACE_FINISHING) {
        int all = 1;
        for (int i = 0; i < LAP_RACE_MAX; i++) {
            if (s_r[i].in_field && !s_r[i].finished) all = 0;
        }
        if (all) finish_race();
    }
    xSemaphoreGive(s_mux);
}

void race_process(void)
{
    if (!s_mux || s_state == RACE_IDLE) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    uint32_t now = now_ms();

    if (s_state == RACE_COUNTDOWN) {
        /* Drop field members whose presence went stale mid-countdown. */
        for (int i = 0; i < LAP_RACE_MAX; i++) {
            if (!s_r[i].in_field) continue;
            race_seen_t *slot = NULL;
            for (int k = 0; k < LAP_RACE_MAX; k++) {
                if (memcmp(s_seen[k].mac, s_r[i].mac, 6) == 0) { slot = &s_seen[k]; break; }
            }
            if (!slot || now - slot->seen_ms > RACE_SEEN_WINDOW_MS + 1500) {
                ESP_LOGW(TAG, "Racer left during countdown - dropped");
                s_r[i].in_field = 0;
            }
        }
        if (s_cd_next > 0 && now >= s_cd_fire_ms) {
            cJSON *o = cJSON_CreateObject();
            if (o) {
                cJSON_AddStringToObject(o, "race", "countdown");
                cJSON_AddNumberToObject(o, "n", s_cd_next);
                char *j = cJSON_PrintUnformatted(o);
                cJSON_Delete(o);
                race_broadcast(j);
            }
            s_cd_next--;
            s_cd_fire_ms += 1000;
        }
        if (now >= s_go_ms) {
            s_state = RACE_RUNNING;
            ESP_LOGI(TAG, "GO - race running (%d racers)", field_count());
            cJSON *o = cJSON_CreateObject();
            if (o) {
                cJSON_AddStringToObject(o, "race", "go");
                cJSON_AddNumberToObject(o, "goal", (double)s_goal_laps);
                char *j = cJSON_PrintUnformatted(o);
                cJSON_Delete(o);
                race_broadcast(j);
            broadcast_standings("standings");            }
        }
    } else if (s_state == RACE_FINISHING) {
        int all = 1;
        for (int i = 0; i < LAP_RACE_MAX; i++) {
            if (s_r[i].in_field && !s_r[i].finished) all = 0;
        }
        if (all || now >= s_window_end_ms) finish_race();
    }
    xSemaphoreGive(s_mux);
}

int race_setup(int laps)
{
    if (!s_mux) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_state != RACE_IDLE && s_state != RACE_ARMING) {
        xSemaphoreGive(s_mux);
        return -1;
    }
    if (laps < 1 || laps > LAP_RACE_LAPS_MAX) { xSemaphoreGive(s_mux); return -1; }
    s_goal_laps = (uint32_t)laps;
    xSemaphoreGive(s_mux);
    return 0;
}

int race_arm(void)
{
    if (!s_mux) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_state != RACE_IDLE && s_state != RACE_ARMING && s_state != RACE_FINISHED) {
        xSemaphoreGive(s_mux);
        return -1;
    }
    memset(s_r, 0, sizeof(s_r));
    for (int i = 0; i < LAP_RACE_MAX; i++) s_seen[i].excluded = 0;
    s_state = RACE_ARMING;
    ESP_LOGI(TAG, "Race arming - stage the cars next to the timer");
    xSemaphoreGive(s_mux);
    broadcast_state();
    return 0;
}

int race_start(void)
{
    if (!s_mux) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_state != RACE_ARMING || field_count() == 0) {
        xSemaphoreGive(s_mux);
        return -1;
    }
    uint32_t now = now_ms();
    for (int i = 0; i < LAP_RACE_MAX; i++) s_r[i].launched = 0;
    s_state = RACE_COUNTDOWN;
    s_cd_next = 3;
    s_cd_fire_ms = now + 1000;
    s_go_ms = now + RACE_COUNTDOWN_MS;
    ESP_LOGI(TAG, "Race countdown - %d racers, %s", field_count(),
             "lap race");
    xSemaphoreGive(s_mux);
    return 0;
}

int race_remove(const uint8_t *mac)
{
    if (!s_mux || !mac) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (memcmp(s_seen[i].mac, mac, 6) == 0) s_seen[i].excluded = 1;
    }
    for (int i = 0; i < LAP_RACE_MAX; i++) {
        if (s_r[i].in_field && memcmp(s_r[i].mac, mac, 6) == 0) {
            s_r[i].in_field = 0;
            ESP_LOGI(TAG, "Racer removed from the field");
        }
    }
    xSemaphoreGive(s_mux);
    return 0;
}

int race_finalize(void)
{
    if (!s_mux) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_state == RACE_RUNNING || s_state == RACE_FINISHING) {
        finish_race();
        xSemaphoreGive(s_mux);
        return 0;
    }
    if (s_state == RACE_FINISHED) {
        broadcast_standings("finished");
        xSemaphoreGive(s_mux);
        return 0;
    }
    xSemaphoreGive(s_mux);
    return -1;
}

int race_abort(void)
{
    if (!s_mux) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    memset(s_r, 0, sizeof(s_r));
    s_state = RACE_IDLE;
    ESP_LOGI(TAG, "Race aborted");
    xSemaphoreGive(s_mux);
    broadcast_state();
    xSemaphoreGive(s_mux);
    return 0;
}

bool race_suppress_laps(void)
{
    if (!s_mux) return false;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    bool sup = (s_state == RACE_ARMING || s_state == RACE_COUNTDOWN);
    xSemaphoreGive(s_mux);
    return sup;
}
uint32_t race_time_for(const uint8_t *mac)
{
    if (!s_mux || !mac) return 0;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    race_racer_t *r = find_racer(mac);
    uint32_t v = (r && s_state >= RACE_RUNNING) ? r->last_ms : 0;
    xSemaphoreGive(s_mux);
    return v;
}

int race_lap_for(const uint8_t *mac)
{
    if (!s_mux || !mac) return -1;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    race_racer_t *r = find_racer(mac);
    int v = (r && s_state >= RACE_RUNNING) ? (int)r->laps : -1;
    xSemaphoreGive(s_mux);
    return v;
}

cJSON *race_info_json(void)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;
    if (!s_mux) { cJSON_AddStringToObject(o, "state", "idle"); return o; }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    cJSON_AddStringToObject(o, "state", state_name(s_state));
    cJSON_AddNumberToObject(o, "laps", (double)s_goal_laps);
    cJSON *arr = cJSON_AddArrayToObject(o, "staged");
    uint32_t now = now_ms();
    /* Staged = seen inside the window; strongest signal first. */
    int used[LAP_RACE_MAX];
    for (int i = 0; i < LAP_RACE_MAX; i++) used[i] = 0;
    for (int k = 0; k < LAP_RACE_MAX; k++) {
        int best = -1;
        for (int i = 0; i < LAP_RACE_MAX; i++) {
            if (used[i]) continue;
            if (s_seen[i].seen_ms == 0) continue;
            if (now - s_seen[i].seen_ms > RACE_SEEN_WINDOW_MS) continue;
            if (s_seen[i].excluded) continue;
            if (best < 0 || s_seen[i].rssi > s_seen[best].rssi) best = i;
        }
        if (best < 0) break;
        used[best] = 1;
        char mh[13];
        for (int k2 = 0; k2 < 6; k2++) snprintf(&mh[k2 * 2], 3, "%02X", s_seen[best].mac[k2]);
        mh[12] = 0;
        cJSON *e = cJSON_CreateObject();
        cJSON_AddStringToObject(e, "m", mh);
        cJSON_AddStringToObject(e, "n", s_seen[best].name[0] ? s_seen[best].name : "car");
        cJSON_AddNumberToObject(e, "r", s_seen[best].rssi);
        cJSON_AddItemToArray(arr, e);
    }
    xSemaphoreGive(s_mux);
    return o;
}
