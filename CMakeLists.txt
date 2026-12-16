cmake_minimum_required(VERSION 3.16)

add_definitions(-D__BLINK_DEBUG__)
add_compile_options(-Wno-error=unknown-pragmas -Wno-error=nonnull-compare -Wno-error=format)

# IDF 6.0 moved wifi_provisioning out of tree.
set(EXCLUDE_COMPONENTS
    wifi_provisioning
)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/linknlink-dev-components"
)

set(LINKNLINK_BOARD "eMotion Ultra" CACHE STRING "ESPHome board model")
set(LINKNLINK_PROJECT_NAME "Linknlink.eMotionUltra" CACHE STRING "ESPHome project name")
set(LINKNLINK_VERSION_PREFIX "eMotionUltra" CACHE STRING "Default build version prefix")
set(EMOTION_RADAR_FIRMWARE_FILE "${CMAKE_CURRENT_LIST_DIR}/components/emotion_sensors/firmware/Target_flash_eeprom.bin")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(emotion_ultra_esphome)

idf_build_set_property(CXX_COMPILE_OPTIONS "-Os;-fpermissive;-Wno-overloaded-virtual" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-Wno-format-nonliteral;-Wno-format-security;-Wno-error=cpp" APPEND)
