/* lap_base - battery voltage monitor (220k/220k divider on GPIO7 / D8). */

#include "battery.h"

#include <esp_log.h>
#include <esp_err.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "BATTERY";

#define BAT_GPIO          GPIO_NUM_7    /* XIAO ESP32-S3 D8 */
#define BAT_DIVIDER       2             /* 220k/220k = divide by 2 */
#define BAT_SAMPLES       32            /* averaged per refresh */
#define BAT_SAMPLE_GAP_MS 2             /* recharge the ADC sample cap between reads */
#define BAT_REFRESH_MS    30000         /* cached value refresh cadence */

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t s_cali = NULL;
static bool s_cali_ok = false;
static adc_channel_t s_chan;
static volatile uint32_t s_cached_mv = 0;

/* One averaged read: 32 oneshot conversions with small gaps. Returns the
 * average in millivolts AT THE PIN (un-divided). */
static int sample_pin_mv(void)
{
    int32_t sum = 0;
    int good = 0;
    for (int i = 0; i < BAT_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc, s_chan, &raw) == ESP_OK && raw > 0) {
            int mv = raw;
            if (s_cali_ok) {
                int cal = 0;
                if (adc_cali_raw_to_voltage(s_cali, raw, &cal) == ESP_OK) mv = cal;
            } else {
                /* No eFuse calibration data - rough estimate from the
                 * 12-bit range against the ~3.1 V usable span at DB12. */
                mv = raw * 3100 / 4095;
            }
            sum += mv;
            good++;
        }
        vTaskDelay(pdMS_TO_TICKS(BAT_SAMPLE_GAP_MS));
    }
    return good ? (int)(sum / good) : 0;
}

static void battery_task(void *arg)
{
    (void)arg;
    for (;;) {
        int pin_mv = sample_pin_mv();
        if (pin_mv > 0) {
            s_cached_mv = (uint32_t)pin_mv * BAT_DIVIDER;
        }
        vTaskDelay(pdMS_TO_TICKS(BAT_REFRESH_MS));
    }
}

void battery_init(void)
{
    if (s_adc) {
        return;
    }

    adc_unit_t unit = ADC_UNIT_1;
    if (adc_oneshot_io_to_channel(BAT_GPIO, &unit, &s_chan) != ESP_OK) {
        ESP_LOGE(TAG, "GPIO %d is not an ADC pin - battery monitor disabled", (int)BAT_GPIO);
        return;
    }

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = unit,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&unit_cfg, &s_adc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(ret));
        return;
    }

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ret = adc_oneshot_config_channel(s_adc, s_chan, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(ret));
        return;
    }

    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = s_chan,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali);
    s_cali_ok = (ret == ESP_OK);
    if (!s_cali_ok) {
        /* Fall back to the raw estimate above - accuracy within ~50 mV. */
        ESP_LOGW(TAG, "curve fitting calibration unavailable (%s) - using rough estimate",
                 esp_err_to_name(ret));
    }

    xTaskCreate(battery_task, "battery", 3072, NULL, 2, NULL);
    ESP_LOGI(TAG, "Battery monitor: GPIO %d, divider 1/%d, 30 s refresh", (int)BAT_GPIO, BAT_DIVIDER);
}

uint32_t battery_get_mv(void)
{
    return s_cached_mv;
}