idf_component_register(SRCS "espnow_handler.c" "I2S_audio.c" "main.c"
                    REQUIRES nvs_flash esp_event esp_netif esp_wifi log driver esp_driver_gpio driver esp_driver_i2s
                    INCLUDE_DIRS ".")
