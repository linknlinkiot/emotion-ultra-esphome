#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialize emotion_ultra hardware sensors (60 GHz radar, OPT3004, SHTxx)
 * and register their ESPHome + HA MQTT entities.
 */
void emotion_sensors_register(void);

/**
 * Returns true if SHTxx currently owns GPIO19/20 (meaning USB Serial/JTAG
 * logging should remain disabled so I2C traffic is not corrupted).
 */
bool emotion_sensors_shtxx_owns_usb_pins(void);

#ifdef __cplusplus
}
#endif
