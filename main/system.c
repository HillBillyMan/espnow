/*
 * system.c  –  Battery monitor, relay driver, and alert/trigger task
 *
 * Battery ADC channel : ADC_CHANNEL_9  (GPIO 10)
 * Relay GPIO          : GPIO 21  (active-HIGH, auto-off via FreeRTOS timer)
 *
 * The trigger_task uses state getters from i2c_sensors.h; no direct
 * access to the I2C peripheral is needed here.
 */

#include "system.h"
#include "I2C_sensor.h"
#include "gas_sensor.h"

#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "system";

/* ── Battery config ───────────────────────────────────────────────── */
#define BAT_ADC_CHANNEL    ADC_CHANNEL_9   /* GPIO 10                  */
#define R1                 150000.0f       /* upper divider arm (Ω)    */
#define R2                 100000.0f       /* lower divider arm (Ω)    */
#define BATTERY_MIN_VOLTAGE  6.0f          /* empty (2S Li-ion)        */
#define BATTERY_MAX_VOLTAGE  8.4f          /* full  (2S Li-ion)        */

/* ── Relay config ─────────────────────────────────────────────────── */
#define RELAY_GPIO         GPIO_NUM_21

/* ── Module state ─────────────────────────────────────────────────── */
static adc_oneshot_unit_handle_t s_adc_handle   = NULL;
static TimerHandle_t             s_relay_timer   = NULL;
static volatile bool             s_relay_active  = false;
static int64_t                   s_last_trigger  = 0;   /* ms timestamp */

/* ══════════════════════════════════════════════════════════════════
 * Battery – private helpers
 * ══════════════════════════════════════════════════════════════════ */

static float read_adc_voltage(adc_channel_t ch)
{
    int raw = 0;
    adc_oneshot_read(s_adc_handle, ch, &raw);
    return (raw / 4095.0f) * 3.3f;
}

/* ══════════════════════════════════════════════════════════════════
 * Battery – public API
 * ══════════════════════════════════════════════════════════════════ */

void battery_init(adc_oneshot_unit_handle_t handle)
{
    s_adc_handle = handle;

    adc_oneshot_chan_cfg_t cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle,
                                               BAT_ADC_CHANNEL, &cfg));
    ESP_LOGI(TAG, "Battery monitor initialised on ADC ch%d", BAT_ADC_CHANNEL);
}

float battery_read_voltage(void)
{
    float v_adc = read_adc_voltage(BAT_ADC_CHANNEL);
    return v_adc * ((R1 + R2) / R2);
}

float battery_read_percentage(void)
{
    float voltage = battery_read_voltage();
    if (voltage < BATTERY_MIN_VOLTAGE) return 0.0f;
    if (voltage > BATTERY_MAX_VOLTAGE) return 100.0f;
    return ((voltage - BATTERY_MIN_VOLTAGE) /
            (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE)) * 100.0f;
}

/* ══════════════════════════════════════════════════════════════════
 * Relay – private callback
 * ══════════════════════════════════════════════════════════════════ */

static void relay_off_cb(TimerHandle_t xTimer)
{
    gpio_set_level(RELAY_GPIO, 0);
    s_relay_active = false;
    ESP_LOGD(TAG, "Relay auto-off");
}

/* ══════════════════════════════════════════════════════════════════
 * Relay – public API
 * ══════════════════════════════════════════════════════════════════ */

void relay_init(void)
{
    gpio_config_t gc = {
        .pin_bit_mask  = (1ULL << RELAY_GPIO),
        .mode          = GPIO_MODE_OUTPUT,
        .pull_up_en    = GPIO_PULLUP_DISABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE,
    };
    gpio_config(&gc);
    gpio_set_level(RELAY_GPIO, 0);

    s_relay_timer = xTimerCreate("relay_off",
                                  pdMS_TO_TICKS(RELAY_ON_TIME_MS),
                                  pdFALSE, NULL, relay_off_cb);
    ESP_LOGI(TAG, "Relay initialised on GPIO %d", RELAY_GPIO);
}

void relay_trigger(void)
{
    int64_t now = esp_timer_get_time() / 1000; /* µs → ms */
    if ((now - s_last_trigger) < RELAY_DEBOUNCE_MS) return;

    gpio_set_level(RELAY_GPIO, 1);
    s_relay_active = true;
    s_last_trigger = now;
    xTimerStart(s_relay_timer, 0);
    ESP_LOGI(TAG, "Relay triggered");
}

bool relay_is_active(void)
{
    return s_relay_active;
}

/* ══════════════════════════════════════════════════════════════════
 * Alert / trigger task
 * ══════════════════════════════════════════════════════════════════ */

void trigger_task(void *pvParameter)
{
    static int movement_counter = 0;

    /* Allow I2C sensor tasks to populate their first readings          */
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* Record the resting accelerometer baseline                        */
    i2c_sensors_calibrate_baseline();

    while (1) {
        bool  should_trigger = false;

        /* ── Heart-rate BPM check (real PBA beats, not IR proxy) ─── */
        int bpm = i2c_sensors_get_bpm();

        if (bpm > HR_HIGH_BPM_THRESHOLD) {
            ESP_LOGW(TAG, "Alert: heart rate too HIGH – %d BPM", bpm);
            should_trigger = true;
        } else if (bpm > 0 && bpm < HR_LOW_BPM_THRESHOLD) {
            ESP_LOGW(TAG, "Alert: heart rate too LOW – %d BPM", bpm);
            should_trigger = true;
        }

        /* ── Gas sensor check ────────────────────────────────────── */
        float gas_ppm = gas_sensor_read_ppm();
        if (gas_ppm >= GAS_PPM_THRESHOLD) {
            ESP_LOGW(TAG, "Alert: gas level HIGH – %.2f ppm", gas_ppm);
            should_trigger = true;
        }

        /* ── Accelerometer delta check ───────────────────────────── */
        int16_t ax, ay, az;
        int16_t bx, by, bz;
        i2c_sensors_get_accel(&ax, &ay, &az);
        i2c_sensors_get_base_accel(&bx, &by, &bz);

        int dx = abs(ax - bx);
        int dy = abs(ay - by);
        int dz = abs(az - bz);

        if (dx >= ACCEL_X_THRESHOLD ||
            dy >= ACCEL_Y_THRESHOLD ||
            dz >= ACCEL_Z_THRESHOLD) {
            movement_counter++;
        } else {
            movement_counter = 0;
        }

        if (movement_counter >= 3) {
            ESP_LOGI(TAG, "Alert: sudden movement dX=%d dY=%d dZ=%d",
                     dx, dy, dz);
            should_trigger   = true;
            movement_counter = 0;
        }

        /* ── Fire relay if any alert (debounce enforced inside relay_trigger) ── */
        if (should_trigger) {
            relay_trigger();
        }

        vTaskDelay(pdMS_TO_TICKS(100)); /* 10 Hz */
    }
}