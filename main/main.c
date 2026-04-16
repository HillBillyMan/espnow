#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_event.h"

// Include our new headers
#include "espnow_example.h"
#include "i2s_audio.h"

void app_main(void)
{
    // 1. Initialize NVS (Required for WiFi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK( nvs_flash_erase() );
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );

    // 2. Initialize WiFi Station
    example_wifi_init();

    // 3. Initialize ESP-NOW Task
    // This function internally starts the "example_espnow_task" with 4096 stack
    example_espnow_init();

    // 4. Initialize I2S Audio Drivers
    setup_audio();

    // 5. Start the Audio Task
    // We allocate 4096 stack here as well to be safe
    xTaskCreate(i2s_audio_task, "i2s_audio_task", 4096, NULL, 5, NULL);
}