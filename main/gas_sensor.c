/*
 * gas_sensor.c  –  MQ-2 gas sensor (1188-SNS-MQ2-ND) implementation
 *
 * ADC channel : ADC_CHANNEL_0  (GPIO 1)
 * Supply rail : 5 V (GAS_VCC)
 * Load resistor: 10 kΩ (GAS_RL)
 * Baseline Ro : 10 kΩ (GAS_RO) – calibrate in clean air for best accuracy
 * Curve       : ppm = 10 ^ (A × log10(Rs/Ro) + B)
 *               with A = -0.45, B = 2.95  (LPG / smoke proxy)
 */

#include "gas_sensor.h"

#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "gas_sensor";

/* ── ADC channel ──────────────────────────────────────────────────── */
#define GAS_ADC_CHANNEL   ADC_CHANNEL_0   /* GPIO 1 */

/* ── MQ-2 electrical / curve constants ───────────────────────────── */
#define GAS_VCC   5.0f        /* sensor supply voltage (V)            */
#define GAS_RL    10000.0f    /* load resistor (Ω)                    */
#define GAS_RO    10000.0f    /* sensor resistance in clean air (Ω)   */
#define GAS_A     -0.45f      /* log-log slope                        */
#define GAS_B      2.95f      /* log-log intercept                    */

/* Shared ADC unit handle (created in main, stored here after init)   */
static adc_oneshot_unit_handle_t s_adc_handle = NULL;

/* ══════════════════════════════════════════════════════════════════
 * Public API
 * ══════════════════════════════════════════════════════════════════ */

void gas_sensor_init(adc_oneshot_unit_handle_t handle)
{
    s_adc_handle = handle;

    adc_oneshot_chan_cfg_t ch_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle,
                                               GAS_ADC_CHANNEL, &ch_cfg));
    ESP_LOGI(TAG, "MQ-2 initialised on ADC ch%d", GAS_ADC_CHANNEL);
}

float gas_sensor_read_ppm(void)
{
    if (!s_adc_handle) return 0.0f;

    int raw = 0;
    adc_oneshot_read(s_adc_handle, GAS_ADC_CHANNEL, &raw);

    /* Convert raw count → voltage (3.3 V reference, 12-bit) */
    float vout = (raw / 4095.0f) * 3.3f;
    if (vout <= 0.0f) return 0.0f;   /* guard against division by zero */

    /* Rs = ((Vcc − Vout) / Vout) × RL */
    float rs    = ((GAS_VCC - vout) / vout) * GAS_RL;
    float ratio = rs / GAS_RO;

    /* ppm = 10 ^ (A × log10(ratio) + B) */
    return powf(10.0f, GAS_A * log10f(ratio) + GAS_B);
}