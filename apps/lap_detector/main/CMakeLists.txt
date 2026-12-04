idf_component_register(SRCS "app_main.c" "ble_detect.c" "i2c_master.c" "lap_detection.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_timer nvs_flash bt app_update)