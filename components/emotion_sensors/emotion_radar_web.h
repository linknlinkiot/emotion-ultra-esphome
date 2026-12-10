#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Register the /radar web configuration page and JSON endpoints
 * (/radar, /radar/status, /radar/save) on ESPHome's active web server.
 */
void emotion_radar_web_init(void);

#ifdef __cplusplus
}
#endif
