idf_component_register(SRCS "Heart_rate.c" "main.c" "espnow_handle.c" "I2S_audio.c" "gas_sensor.c" "I2C_sensor.c" "system.c" "Heart_rate.c"
                    PRIV_REQUIRES nvs_flash esp_event esp_netif esp_wifi log esp_driver_gpio driver esp_system esp_timer esp_adc
                    INCLUDE_DIRS ".")
