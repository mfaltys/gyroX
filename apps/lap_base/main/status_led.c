/* lap_base - single WS2812B status LED on GPIO6 (XIAO ESP32-S3 D5).
 *
 * Adapted from the gyroX LED rail driver (proven WS2812B timing on this
 * toolchain): 8 MHz RMT ticks, one continuous 24-bit frame + one long
 * latch, GRB color order.
 *
 * On top of the steady color (status_led_set), the LED can run one-shot
 * pulses: status_led_pulse() crossfades from the steady color to the
 * pulse color and back over duration_ms - a soft "breath" of color with
 * no hard edges, rather than a blink. Pulses are advanced by calling
 * status_led_service() from a periodic loop. Everything runs in the
 * caller's context (base_task drives both the I2C callbacks and the
 * service tick), so there is no cross-task locking. */

#include "status_led.h"

#include <math.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <driver/rmt_tx.h>
#include <driver/gpio.h>

static const char *TAG = "STATUS_LED";

#define LED_GPIO  GPIO_NUM_6   /* XIAO ESP32-S3 D5 */
#define LED_RMT_HZ 8000000     /* 125 ns ticks - WS2812B bit = 1.25 us = 10 ticks */

/* Global brightness cap: a WS2812B at full intensity is far brighter than
 * a status LED needs to be (and brutal at 2 am in a dark pit area). All
 * colors passed to status_led_set()/status_led_pulse() are scaled by this
 * percentage; a pulse peaks at exactly what status_led_set() would show. */
#define STATUS_LED_BRIGHTNESS_PCT 10

static rmt_channel_handle_t s_chan = NULL;
static rmt_encoder_handle_t s_copy_enc = NULL;
static rmt_symbol_word_t s_frame[25];   /* 24 data bits + latch */

/* Steady color - what the LED shows between pulses. */
static uint8_t s_steady[3] = {0, 0, 0};

/* One-shot pulse state: started by status_led_pulse(), advanced by
 * status_led_service(). Colors are blended full-scale; the brightness
 * cap is applied once, when the frame is built. */
static struct {
    bool active;
    uint8_t color[3];
    uint32_t duration_ms;
    int64_t started_us;
} s_pulse;

static void build_frame(uint8_t r, uint8_t g, uint8_t b)
{
    /* WS2812B wants GRB order, MSB first */
    uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
    int i = 0;
    for (int bit = 23; bit >= 0; bit--) {
        int on = (grb >> bit) & 1;
        s_frame[i].level0 = 1;
        s_frame[i].duration0 = on ? 6 : 3;   /* T1H 750 ns / T0H 375 ns */
        s_frame[i].level1 = 0;
        s_frame[i].duration1 = on ? 4 : 7;   /* T1L 500 ns / T0L 875 ns */
        i++;
    }
    /* latch: ~300 us low - safe for every WS2812x/SK6812 clone */
    s_frame[i].level0 = 0;
    s_frame[i].duration0 = 2400;
    s_frame[i].level1 = 0;
    s_frame[i].duration1 = 1;
}

static void push_frame(void)
{
    rmt_transmit_config_t tx = {
        .loop_count = 0,
        .flags.eot_level = 0,   /* end the frame low */
    };
    if (rmt_transmit(s_chan, s_copy_enc, s_frame, sizeof(s_frame), &tx) == ESP_OK) {
        rmt_tx_wait_all_done(s_chan, -1);
    }
}

/* Push one frame with the global brightness cap applied. */
static void show(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_chan) {
        return;
    }
    r = (uint8_t)(((uint32_t)r * STATUS_LED_BRIGHTNESS_PCT) / 100);
    g = (uint8_t)(((uint32_t)g * STATUS_LED_BRIGHTNESS_PCT) / 100);
    b = (uint8_t)(((uint32_t)b * STATUS_LED_BRIGHTNESS_PCT) / 100);
    build_frame(r, g, b);
    push_frame();
}

void status_led_init(void)
{
    if (s_chan) {
        return;
    }
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = LED_RMT_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 2,
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_chan) != ESP_OK) {
        ESP_LOGE(TAG, "RMT tx channel alloc failed - status LED disabled");
        s_chan = NULL;
        return;
    }

    rmt_copy_encoder_config_t copy_cfg = {};
    esp_err_t err = rmt_new_copy_encoder(&copy_cfg, &s_copy_enc);
    if (err == ESP_OK) {
        err = rmt_enable(s_chan);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Status LED init failed (%s) - disabled", esp_err_to_name(err));
        rmt_del_channel(s_chan);
        s_chan = NULL;
        return;
    }
    ESP_LOGI(TAG, "Status LED: WS2812B on GPIO %d", (int)LED_GPIO);
}

void status_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    s_steady[0] = r;
    s_steady[1] = g;
    s_steady[2] = b;
    show(r, g, b);
}

void status_led_pulse(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms)
{
    if (duration_ms == 0) {
        return;
    }
    /* Just record the request - the next service tick picks it up. A new
     * pulse preempts a running one (its window restarts). */
    s_pulse.color[0] = r;
    s_pulse.color[1] = g;
    s_pulse.color[2] = b;
    s_pulse.duration_ms = duration_ms;
    s_pulse.started_us = esp_timer_get_time();
    s_pulse.active = true;
}

void status_led_service(void)
{
    if (!s_chan || !s_pulse.active) {
        return;
    }

    int64_t elapsed_us = esp_timer_get_time() - s_pulse.started_us;
    int64_t duration_us = (int64_t)s_pulse.duration_ms * 1000;
    if (elapsed_us >= duration_us) {
        /* Window over - settle back on the steady color. */
        s_pulse.active = false;
        show(s_steady[0], s_steady[1], s_steady[2]);
        return;
    }

    /* Eased crossfade: intensity follows sin^2(pi * t), a smooth rise and
     * fall with no hard edge at either end. The LED is never off during a
     * pulse - blue breathes out while green breathes in, which is exactly
     * the "not a blink" feel. */
    float t = (float)elapsed_us / (float)duration_us;
    float s = sinf(3.14159265f * t);
    float inten = s * s;

    int r = (int)(s_steady[0] + (s_pulse.color[0] - s_steady[0]) * inten + 0.5f);
    int g = (int)(s_steady[1] + (s_pulse.color[1] - s_steady[1]) * inten + 0.5f);
    int b = (int)(s_steady[2] + (s_pulse.color[2] - s_steady[2]) * inten + 0.5f);
    show((uint8_t)r, (uint8_t)g, (uint8_t)b);
}