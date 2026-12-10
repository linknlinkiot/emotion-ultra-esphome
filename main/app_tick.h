#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_tick_key_init(void);
bool app_tick_reset_key_read(void);
void app_tick_init(void);

#ifdef __cplusplus
}
#endif
