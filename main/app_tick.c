#include "app_tick.h"

#include "app_init.h"
#include "board_input.h"
#include "board_led.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "irda.h"
#include "network_status/network_status.h"
#include "system_diagnostics.h"

static const char *TAG = "app_tick";
static TimerHandle_t s_tick_timer;

void app_tick_key_init(void)
{
    (void) board_input_init();
}

bool app_tick_reset_key_read(void)
{
    return board_input_key_pressed(BOARD_INPUT_KEY1);
}

static void tick_timer_cb(TimerHandle_t timer_handle)
{
    (void) timer_handle;
    irda_learn_timeout_check();
    LED_Process();
    network_status_led_update();
}

void app_tick_init(void)
{
    app_tick_key_init();

    const system_diagnostics_config_t diagnostics_config = {
        .interval_ms = SYSTEM_DIAGNOSTICS_DEFAULT_INTERVAL_MS,
        .dump_complete_callback = NULL,
        .callback_context = NULL,
    };
    const esp_err_t diagnostics_err = system_diagnostics_start(&diagnostics_config);
    if (diagnostics_err != ESP_OK) {
        ESP_LOGE(TAG, "system diagnostics start failed: %s", esp_err_to_name(diagnostics_err));
    }

    s_tick_timer = xTimerCreate("app_tick", pdMS_TO_TICKS(100), pdTRUE, NULL, tick_timer_cb);
    if (s_tick_timer != NULL) {
        (void) xTimerStart(s_tick_timer, 0);
    } else {
        ESP_LOGE(TAG, "Failed to create app_tick timer");
    }
}
