/* lap_base-style comment kept short - see leds.h for the zone model.
 *
 * gyroX LED rail: WS2812B on the expansion port pin, RMT-driven. 8 MHz
 * ticks, one continuous 24-bit-per-LED frame + one long latch, GRB order. */

#include "leds.h"
#include "config.h"

#include <string.h>
#include <math.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <driver/rmt_tx.h>
#include <driver/gpio.h>

static const char *TAG = "LEDS";

/* 8 MHz RMT clock -> 125 ns ticks; a WS2812B bit period is 1.25 us = 10 ticks */
#define LED_RMT_HZ 8000000

/* Brake detector tuning (v1: fixed holds; the trigger threshold is a
 * user-configurable setting). */
#define BRAKE_EMA_ALPHA    0.30f  /* per-sample EMA weight at 100 Hz       */
#define BRAKE_STATIC_ALPHA 0.10f  /* gravity-projection tracker at 100 Hz  */
#define BRAKE_TRIG_HOLD_MS 150    /* below threshold this long -> brake ON */
#define BRAKE_REL_HOLD_MS  200    /* above release this long -> brake OFF  */
#define BRAKE_RELEASE_PCT  40     /* release point = 40% of trigger depth  */

static rmt_channel_handle_t s_chan = NULL;
static rmt_encoder_handle_t s_copy_enc = NULL;
static gpio_num_t s_pin = GPIO_NUM_NC;

/* One-writer-at-a-time for the RMT channel: leds_service() runs at 100 Hz
 * from the mixing task while config changes push from the BLE/HTTP tasks.
 * Concurrent rmt_transmit + rmt_tx_wait_all_done(-1) on the same channel is
 * what wedged the BLE host task mid-ATT-write (page frozen, rail stuck on
 * the last frame). Everything that touches the channel takes this. */
static SemaphoreHandle_t s_mux = NULL;

/* One continuous frame: N * 24 data bits (GRB, MSB first) + one long latch.
 * The RMT driver streams payloads larger than the channel's 48-symbol memory
 * block, so the whole rail goes out as a single unbroken WS2812 frame. That
 * matters: with separate per-LED frames, each LED applies its own reset
 * detection to the ~55 us low gap between frames - and clone LEDs have reset
 * thresholds anywhere from ~30 us to 80+ us, so some LEDs desync mid-stream
 * and latch garbage (first LED fine, rest random). One frame + one long
 * latch removes that ambiguity completely, for any zone layout. */
static rmt_symbol_word_t s_frame[LEDS_MAX * 24 + 1];

/* Last pushed per-LED color - the composer only transmits on change, so at
 * rest there is zero RMT traffic. */
static uint8_t s_last[LEDS_MAX][3];
static int s_last_len = 0;
static bool s_last_valid = false;

/* Brake state */
static bool s_brake = false;         /* latched "braking" flag             */
static float s_filt_fwd = 0.0f;      /* EMA of the configured forward axis */
static int s_static_axis = -1;       /* forward axis the baseline is for   */
static bool s_static_valid = false;  /* baseline captured since boot/axis  */
static float s_static_fwd = 0.0f;    /* quasi-static gravity projection    */
static int64_t s_trig_since_us = 0;  /* below-threshold started at         */
static int64_t s_rel_since_us = 0;   /* above-release started at           */
static int64_t s_test_until_us = 0;  /* forced-brake window (test button)  */

/* F1 staged detector: the car is sitting still */
static bool s_staged = false;
static int64_t s_stage_since_us = 0;

/* Forward-axis calibration: button-triggered 3 s capture. The first 200 ms
 * lock a rest baseline; the rest of the window watches the in-plane axes
 * for the push excursion. The axis with the larger peak-to-peak range is
 * "forward", and the sign of the FIRST excursion (the push itself, which
 * accelerates the car forward) fixes the polarity so that accelerating
 * forward reads positive on the corrected axis. */
static bool s_cal_active = false;
static int64_t s_cal_base_end_us = 0;
static int64_t s_cal_end_us = 0;
static float s_cal_base[2] = {0, 0};   /* rest baseline per axis (x, y)   */
static float s_cal_min[2] = {0, 0};    /* deviation from baseline          */
static float s_cal_max[2] = {0, 0};
static int s_cal_first[2] = {0, 0};    /* 0 undecided, +1 push, -1 pull    */
static int s_cal_result = 0;           /* 0 idle, 1 running, 2 ok, 3 none  */
static int64_t s_cal_result_until_us = 0;

static void build_frames(const uint8_t (*colors)[3], int n)
{
    int i = 0;
    for (int led = 0; led < n; led++) {
        /* WS2812B wants GRB order */
        uint32_t grb = ((uint32_t)colors[led][1] << 16) |
                       ((uint32_t)colors[led][0] << 8) |
                        (uint32_t)colors[led][2];
        for (int bit = 23; bit >= 0; bit--) {
            int on = (grb >> bit) & 1;
            s_frame[i].level0 = 1;
            s_frame[i].duration0 = on ? 6 : 3;   /* T1H 750 ns / T0H 375 ns */
            s_frame[i].level1 = 0;
            s_frame[i].duration1 = on ? 4 : 7;   /* T1L 500 ns / T0L 875 ns */
            i++;
        }
    }
    /* latch: ~300 us of low (2400 ticks) - safe for every WS2812x/SK6812 clone */
    s_frame[i].level0 = 0;
    s_frame[i].duration0 = 2400;
    s_frame[i].level1 = 0;
    s_frame[i].duration1 = 1;
}

static esp_err_t push_frame(int n)
{
    rmt_transmit_config_t tx = {
        .loop_count = 0,
        .flags.eot_level = 0,   /* end the frame low */
    };
    size_t len = (size_t)(n * 24 + 1) * sizeof(rmt_symbol_word_t);
    esp_err_t err = rmt_transmit(s_chan, s_copy_enc, s_frame, len, &tx);
    if (err == ESP_OK) {
        /* Bounded wait - this runs in the BLE/HTTP tasks too, and a wedged
         * transmit must never hang the caller. On a timeout or error the
         * strip may be mid-frame: force a re-push on the next pass. */
        err = rmt_tx_wait_all_done(s_chan, 50);
        if (err != ESP_OK) {
            s_last_valid = false;
        }
    }
    return err;
}

void leds_init(gpio_num_t pin)
{
    if (s_chan) {
        return;
    }
    if (!s_mux) {
        s_mux = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_pin = pin;
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = LED_RMT_HZ,
        .mem_block_symbols = 48,      /* SOC_RMT_MEM_WORDS_PER_CHANNEL on esp32c3/c6 */
        .trans_queue_depth = 2,
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_chan) != ESP_OK) {
        ESP_LOGE(TAG, "RMT tx channel alloc failed - LED rail disabled");
        s_chan = NULL;
        xSemaphoreGive(s_mux);
        return;
    }

    rmt_copy_encoder_config_t copy_cfg = {};
    esp_err_t err = rmt_new_copy_encoder(&copy_cfg, &s_copy_enc);
    if (err == ESP_OK) {
        err = rmt_enable(s_chan);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LED rail init failed (%s) - disabled", esp_err_to_name(err));
        rmt_del_channel(s_chan);
        s_chan = NULL;
        xSemaphoreGive(s_mux);
        return;
    }
    xSemaphoreGive(s_mux);

    s_last_valid = false;
    leds_service();
    ESP_LOGI(TAG, "LED rail: %d zone(s) on GPIO %d", (int)s_cfg.light_zone_n, (int)pin);
}

/* Scale a packed 0xRRGGBB by pct (0..100) into out[3]. */
static void scale_color(uint8_t *out, uint32_t color, int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    out[0] = (uint8_t)(((int32_t)((color >> 16) & 0xFF) * pct) / 100);
    out[1] = (uint8_t)(((int32_t)((color >> 8) & 0xFF) * pct) / 100);
    out[2] = (uint8_t)(((int32_t)(color & 0xFF) * pct) / 100);
}

/* Per-tick composer: every LED's color comes from its zone role, the master
 * power/color/brightness config and the runtime brake state. The frame is
 * pushed only when the composed image differs from the last one sent - at
 * rest (no config change, no brake event) there is zero RMT traffic. */
/* Compose the zone image and push it - called with s_mux held. */
static void leds_compose_and_push(void)
{
    if (!s_chan) {
        return;   /* the channel can vanish (port switch) while we waited */
    }

    int n_zones = s_cfg.light_zone_n;
    if (n_zones < 0) n_zones = 0;
    if (n_zones > LIGHT_ZONES_MAX) n_zones = LIGHT_ZONES_MAX;
    int total = 0;
    for (int zi = 0; zi < n_zones; zi++) {
        total += s_cfg.light_zones[zi].count;
    }
    if (total > LEDS_MAX) {
        total = LEDS_MAX;   /* defensive - the config path clamps the sum */
    }
    int n = (total > 0) ? total : 1;   /* a zero-zone config still gets one
                                        * dark LED so the line stays low */

    uint8_t colors[LEDS_MAX][3];
    memset(colors, 0, sizeof(colors));

    int br = s_cfg.leds_bright;
    if (br < 0) br = 0;
    if (br > 100) br = 100;
    int idx = 0;
    uint8_t c[3];
    int64_t now = esp_timer_get_time();
    bool testing = now < s_test_until_us;

    /* Walk the zone list in wire order. Taillight zones jump to full
     * brightness while braking (and during a bench-test window, which also
     * works with master power off); every other zone shows its own color
     * at its own idle brightness, gated by the master power switch. */
    for (int zi = 0; zi < n_zones && idx < LEDS_MAX; zi++) {
        const light_zone_t *z = &s_cfg.light_zones[zi];
        int cnt = z->count;
        if (cnt < 0) cnt = 0;
        if (idx + cnt > LEDS_MAX) cnt = LEDS_MAX - idx;
        bool braking_now = s_brake || testing;
        bool lit;
        int pct;
        if (z->role == LIGHT_ROLE_BRAKE_LIGHTS) {
            /* Dual level: the static slider while cruising, the brake
             * slider while braking. Dark with master power off - the test
             * window still lights it for bench wiring checks. */
            if (!s_cfg.leds_on && !testing) {
                lit = false;
                pct = 0;
            } else if (braking_now) {
                lit = true;
                pct = z->brake_bright;
            } else {
                lit = true;
                pct = z->bright;
            }
        } else if (z->role == LIGHT_ROLE_FLASH_BRAKE) {
            /* Racer style: 10 Hz flash while braking, dark otherwise. */
            lit = s_cfg.leds_on && braking_now && (now / 50000) % 2 == 0;
            pct = z->bright;
        } else if (z->role == LIGHT_ROLE_F1) {
            /* F1 rain light v2: a static light at the idle brightness while
             * the car is moving, and an on/off rain-light blink while the
             * car is staged (at rest) - ON at the blink brightness, fully
             * OFF between flashes. Dual sliders, same pair as the brake
             * role: bright = idle level, brake_bright = blink level. */
            if (s_staged) {
                lit = s_cfg.leds_on && (now / 125000) % 2 == 0;
                pct = z->brake_bright;
            } else {
                lit = s_cfg.leds_on;
                pct = z->bright;
            }
        } else {
            /* STATIC: color x brightness whenever master power is on. */
            lit = s_cfg.leds_on;
            pct = z->bright;
        }
        if (lit) {
            scale_color(c, z->color, pct);
        } else {
            c[0] = c[1] = c[2] = 0;
        }
        for (int i = 0; i < cnt; i++) {
            colors[idx][0] = c[0];
            colors[idx][1] = c[1];
            colors[idx][2] = c[2];
            idx++;
        }
    }

    /* Change detection over the visible frame. */
    bool changed = !s_last_valid || n != s_last_len;
    if (!changed) {
        for (int i = 0; i < n && !changed; i++) {
            changed = colors[i][0] != s_last[i][0] ||
                      colors[i][1] != s_last[i][1] ||
                      colors[i][2] != s_last[i][2];
        }
    }
    if (!changed) {
        return;
    }

    build_frames(colors, n);
    if (push_frame(n) != ESP_OK) {
        ESP_LOGW(TAG, "LED frame transmit failed");
        return;   /* don't cache a frame that never reached the strip */
    }
    memcpy(s_last, colors, (size_t)n * 3);
    s_last_len = n;
    s_last_valid = true;
}

void leds_service(void)
{
    if (!s_chan) {
        return;
    }
    if (!s_mux) {          /* boot path before leds_init creates the mutex */
        leds_compose_and_push();
        return;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    leds_compose_and_push();
    xSemaphoreGive(s_mux);
}

/* Brake detector: fed at 100 Hz with the IMU axes in g. The configured
 * forward axis is EMA-smoothed so a single bump sample can't trip it, then
 * trigger/release thresholds with hold times turn hard decel into a clean
 * brake-light signal without chatter. The trigger runs on the decel signal
 * minus a quasi-static gravity projection, so a stop with the car sitting
 * nose-down (or on a slope) reads as "not braking" instead of latching the
 * light. Also hosts the F1 staged detector (car sitting still) and the
 * forward-axis calibration capture. */
void leds_feed_accel(float ax, float ay, float az)
{
    int64_t now = esp_timer_get_time();

    /* F1 staged detector: the car sits still when |a| is within 0.08 g of
     * exactly 1 g. 800 ms of stillness arms the rain light; any real
     * motion (> 0.15 g) disarms it immediately. */
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    float dev = fabsf(mag - 1.0f);
    if (dev <= 0.08f) {
        if (s_stage_since_us == 0) {
            s_stage_since_us = now;
        }
        if (!s_staged && now - s_stage_since_us >= 800000) {
            s_staged = true;
        }
    } else if (dev > 0.15f) {
        s_staged = false;
        s_stage_since_us = 0;
    }

    /* Forward-axis calibration capture */
    if (s_cal_active) {
        float vxy[2] = {ax, ay};
        if (now < s_cal_base_end_us) {
            /* Rest baseline: converge on the mean of the still period */
            for (int i = 0; i < 2; i++) {
                s_cal_base[i] += (vxy[i] - s_cal_base[i]) * 0.2f;
            }
        } else {
            for (int i = 0; i < 2; i++) {
                float d = vxy[i] - s_cal_base[i];
                if (d < s_cal_min[i]) s_cal_min[i] = d;
                if (d > s_cal_max[i]) s_cal_max[i] = d;
                if (s_cal_first[i] == 0 && fabsf(d) > 0.15f) {
                    s_cal_first[i] = (d > 0) ? 1 : -1;
                }
            }
        }
        if (now >= s_cal_end_us) {
            s_cal_active = false;
            float rx = s_cal_max[0] - s_cal_min[0];
            float ry = s_cal_max[1] - s_cal_min[1];
            if (rx < 0.25f && ry < 0.25f) {
                s_cal_result = 3;
                s_cal_result_until_us = now + 6000000;
                ESP_LOGW(TAG, "Forward cal: no push detected - try again");
            } else {
                /* Larger excursion wins the axis; the sign of the first
                 * crossing (the push) fixes the polarity. */
                int axis = (ry > rx) ? 1 : 0;
                int sign = s_cal_first[axis];
                if (sign == 0) sign = 1;
                s_cfg.light_brake_axis = axis * 2 + (sign < 0 ? 1 : 0);
                config_save();
                s_cal_result = 2;
                s_cal_result_until_us = now + 6000000;
                ESP_LOGI(TAG, "Forward cal: %c%s (range %.2f g)",
                         axis ? 'Y' : 'X', sign < 0 ? "-" : "+",
                         (double)(axis ? ry : rx));
            }
        }
        return;   /* hold the brake detector out during the capture */
    }

    int sel = s_cfg.light_brake_axis;
    if (sel < 0) sel = 0;
    if (sel > 5) sel = 5;
    float v[3] = {ax, ay, az};
    float fwd = v[sel / 2] * ((sel % 2) ? -1.0f : 1.0f);

    s_filt_fwd += (fwd - s_filt_fwd) * BRAKE_EMA_ALPHA;

    /* Track the standing gravity projection on the forward axis. While the
     * total accel magnitude stays within 0.08 g of 1 g the car is not
     * accelerating, so whatever the axis reads is gravity (nose-down rake,
     * slopes, mounting tilt) - not braking. The estimate freezes while
     * dynamic, keeping real decel intact; at a stop it re-converges and
     * the brake signal decays to zero, so the light can't latch after the
     * event ends. The first still sample snaps instead of ramps so a car
     * parked past the threshold never blips brake at power-on, and the
     * baseline re-learns if the axis is reconfigured. */
    if (sel != s_static_axis) {
        s_static_axis = sel;
        s_static_valid = false;
    }
    if (dev <= 0.08f) {
        if (!s_static_valid) {
            s_static_fwd = fwd;
            s_static_valid = true;
        } else {
            s_static_fwd += (fwd - s_static_fwd) * BRAKE_STATIC_ALPHA;
        }
    }
    float dyn = s_filt_fwd - (s_static_valid ? s_static_fwd : 0.0f);

    /* Trigger at -threshold (config in g x100); release at 40% of that
     * depth so slow roll-offs don't chatter the lights. */
    float trig = -(float)s_cfg.light_brake_g / 100.0f;
    float rel = trig * (BRAKE_RELEASE_PCT / 100.0f);

    if (!s_brake) {
        if (dyn <= trig) {
            if (s_trig_since_us == 0) {
                s_trig_since_us = now;
            } else if (now - s_trig_since_us >= BRAKE_TRIG_HOLD_MS * 1000) {
                s_brake = true;
                s_trig_since_us = 0;
                s_rel_since_us = 0;
            }
        } else {
            s_trig_since_us = 0;
        }
    } else {
        if (dyn >= rel) {
            if (s_rel_since_us == 0) {
                s_rel_since_us = now;
            } else if (now - s_rel_since_us >= BRAKE_REL_HOLD_MS * 1000) {
                s_brake = false;
                s_rel_since_us = 0;
                s_trig_since_us = 0;
            }
        } else {
            s_rel_since_us = 0;
        }
    }
}

/* Force the tail zone bright for duration_ms - a bench wiring check that
 * works with master power off. */
void leds_test_brake(uint32_t duration_ms)
{
    if (duration_ms == 0) {
        duration_ms = 1000;
    }
    s_test_until_us = esp_timer_get_time() + (int64_t)duration_ms * 1000;
    s_last_valid = false;
    leds_service();
}

float leds_brake_g(void)
{
    return s_filt_fwd - s_static_fwd;   /* decel signal, gravity removed */
}

bool leds_brake_active(void)
{
    return s_brake || esp_timer_get_time() < s_test_until_us;
}

/* Forward-axis calibration: call, then push the car forward ~1 m and let
 * it roll to a stop within the 3 s capture window. The detected axis and
 * polarity are stored in the config (light_brake_axis). */
void leds_calibrate_fwd_start(void)
{
    int64_t now = esp_timer_get_time();
    s_cal_active = true;
    s_cal_base_end_us = now + 200000;   /* 200 ms rest baseline */
    s_cal_end_us = now + 3000000;       /* 3 s total capture    */
    s_cal_result = 1;
    for (int i = 0; i < 2; i++) {
        s_cal_base[i] = 0;
        s_cal_min[i] = 0;
        s_cal_max[i] = 0;
        s_cal_first[i] = 0;
    }
}

/* 0 idle, 1 capturing, 2 calibrated, 3 no push detected (auto-clears) */
int leds_cal_state(void)
{
    if (s_cal_active) {
        return 1;
    }
    if (s_cal_result != 0 && esp_timer_get_time() < s_cal_result_until_us) {
        return s_cal_result;
    }
    return 0;
}

void leds_deinit(void)
{
    if (!s_chan) {
        return;
    }
    if (!s_mux) {
        s_mux = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    rmt_disable(s_chan);
    if (s_copy_enc) {
        rmt_del_encoder(s_copy_enc);
        s_copy_enc = NULL;
    }
    rmt_del_channel(s_chan);
    s_chan = NULL;
    xSemaphoreGive(s_mux);
    /* Hand the pad back as a plain input so the port layer can park it or
     * hand it to the next driver cleanly. */
    gpio_reset_pin(s_pin);
    s_pin = GPIO_NUM_NC;
}

bool leds_ready(void)
{
    return s_chan != NULL;
}