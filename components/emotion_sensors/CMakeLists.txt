idf_component_register(
    SRCS "emotion_sensors.cpp" "emotion_radar_web.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        esphome_runtime
        gw_helper
        emotion_event_bus
        emotion_nvs
        emotion_radar
        emotion_opt3004
        emotion_shtxx
        esp_driver_usb_serial_jtag
        esp_http_server
        esp_timer
        freertos
        log
)
