#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_ble_scan_set(bool enable);
bool app_ble_scan_is_idle(void);
void app_ble_scan_wait_idle(uint32_t timeout_ms);

#ifdef __cplusplus
}

void app_wifi_diag_register(void);
#endif
