idf_component_register(SRCS "app_main.c" "ble_lap.c" "race.c" "i2c_slave.c" "lap_store.c" "battery.c" "status_led.c" "cJSON.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_driver_rmt esp_timer nvs_flash bt esp_app_format esp_adc app_update)