// =============================================================================
// Vita-Helmet  –  Integrated Sensor + Walkie-Talkie  (app_main)
// =============================================================================
//
// This file contains only the top-level boot sequence.
// All subsystem logic lives in dedicated modules:
//
//   i2c_sensors.c / .h  –  I2C bus, MAX30102 (HR proxy), LIS3DH (accel)
//   gas_sensor.c  / .h  –  MQ-2 gas sensor (ADC)
//   system.c      / .h  –  battery ADC, relay GPIO/timer, trigger task
//   espnow_handle.c/.h  –  unified ESP-NOW layer + walkie-talkie subsystem
//   I2S_audio.c   / .h  –  I2S microphone (RX) and amplifier (TX)
//
// Initialisation order
// ────────────────────
//   1. NVS flash
//   2. relay_init()             GPIO 21, auto-off timer
//   3. ADC unit create          shared between battery and gas sensor
//   4. battery_init(adc)        configures ADC_CHANNEL_9
//   5. gas_sensor_init(adc)     configures ADC_CHANNEL_0
//   6. i2c_sensors_bus_init()   I2C_NUM_0 (SDA=47, SCL=48)
//   7. max30102_sensor_init()   writes config registers
//   8. setup_audio()            I2S0 (mic) + I2S1 (amp)
//   9. espnow_wifi_init()       WiFi STA/AP for ESP-NOW
//  10. espnow_init_shared()     ESP-NOW core + gateway peer + WT subsystem
//  11. Task creation            sensor, accel, espnow_send, trigger
//
// Task summary
// ────────────
//   Core 1  (I2C-heavy):  sensor_task (pri 10), accel_task (pri 10)
//   Core 0  (networking): espnow_send_task (pri 4), trigger_task (pri 4)
//   Core 0  (WT, started inside espnow_init_shared):
//               audio_tx_task (pri 6), button_task (pri 5),
//               espnow_wt task (pri 4)
// =============================================================================

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

#include "I2C_sensor.h"
#include "gas_sensor.h"
#include "system.h"
#include "espnow_handle.h"
#include "I2S_audio.h"

static const char *TAG = "main";

void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "=== Vita-Helmet booting (sensor + walkie-talkie) ===");

    // ── 1. NVS ───────────────────────────────────────────────────────────────
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // ── 2. Relay (GPIO 21) ───────────────────────────────────────────────────
    relay_init();

    // ── 3. Shared ADC unit (battery + gas sensor both use ADC_UNIT_1) ────────
    adc_oneshot_unit_handle_t   adc_handle;
    adc_oneshot_unit_init_cfg_t adc_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_cfg, &adc_handle));

    // ── 4. Battery monitor ───────────────────────────────────────────────────
    battery_init(adc_handle);

    // ── 5. Gas sensor (MQ-2) ─────────────────────────────────────────────────
    gas_sensor_init(adc_handle);

    // ── 6. I2C bus ───────────────────────────────────────────────────────────
    i2c_master_bus_handle_t bus_handle;
    i2c_sensors_bus_init(&bus_handle);

    // ── 7. MAX30102 configuration ────────────────────────────────────────────
    max30102_sensor_init(bus_handle);

    // ── 8. I2S audio (INMP441 mic on I2S0, MAX98357A amp on I2S1) ────────────
    setup_audio();

    // ── 9. WiFi ──────────────────────────────────────────────────────────────
    espnow_wifi_init();

    // ── 10. Shared ESP-NOW layer + WT subsystem ───────────────────────────────
    ESP_ERROR_CHECK(espnow_init_shared());

    // ── 11. Sensor tasks ─────────────────────────────────────────────────────
    xTaskCreatePinnedToCore(sensor_task,      "sensor",    4096,
                             (void *)bus_handle, 10, NULL, 1);
    xTaskCreatePinnedToCore(accel_task,       "accel",     4096,
                             (void *)bus_handle, 10, NULL, 1);
    xTaskCreatePinnedToCore(espnow_send_task, "sensorTX",  4096,
                             NULL,              4,  NULL, 0);
    xTaskCreatePinnedToCore(trigger_task,     "trigger",   4096,
                             NULL,              4,  NULL, 0);

    ESP_LOGI(TAG, "All tasks started | Gateway: " MACSTR " | PTT: GPIO %d",
             MAC2STR(g_gateway_mac), PTT_BUTTON_GPIO);
}