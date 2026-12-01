idf_component_register(SRCS "app_main.c" "ble_lap.c" "i2c_slave.c" "lap_store.c" "cJSON.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_timer nvs_flash bt esp_app_format)