file(GLOB_RECURSE APP_SRCS
    "*.c"
    "*.cpp"
)

set(APP_INCLUDE_DIRS
    "."
    "ota_app"
    "serial_improv"
)

idf_component_register(
    SRCS ${APP_SRCS}
    INCLUDE_DIRS ${APP_INCLUDE_DIRS}
    REQUIRES
        esphome_runtime
        gw_helper
        sensor_entities
        emotion_sensors
        ha_mqtt
        ha_mqtt_transport
        ir_app
        board_pins
        board_input
        board_ir
        board_kv
        board_led
        board_network
        board_settings
        psram_ringbuf
        system_diagnostics
        url_ota
        espressif__cjson
        espressif__mqtt
        esp_wifi
        nvs_flash
)
