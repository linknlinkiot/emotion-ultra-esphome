#include "app_init.h"

#include <stdio.h>
#include <stdlib.h>

#include "app_tick.h"
#include "app_util.h"
#include "board_kv.h"
#include "board_led.h"
#include "board_network.h"
#include "board_settings.h"
#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_psram.h"
#include "ha_mqtt_process.h"
#include "irda.h"
#include "nvs_flash.h"

static const char *TAG = "app_init";

uint8_t g_mac_addr[6];
bool g_esphome_init_done;

static void *cjson_psram_malloc(size_t sz)
{
    void *ptr = heap_caps_malloc(sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ptr == NULL) {
        ptr = malloc(sz);
    }
    return ptr;
}

static void cjson_psram_free(void *ptr)
{
    free(ptr);
}

static void cjson_hooks_init(void)
{
    cJSON_Hooks hooks = {
        .malloc_fn = cjson_psram_malloc,
        .free_fn = cjson_psram_free,
    };
    cJSON_InitHooks(&hooks);
}

static void flash_init(void)
{
    const size_t psram_size = esp_psram_get_size();
    const size_t psram_heap_size = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    printf(">>>>>>>>>>>>>>EMOTION_ULTRA_ESPHOME:V%d_%d<<<<<<<<<<<<<<<<<, build time(%s, %s)\n",
           GW_DEVTYPE, GW_VERSION_NUM, __DATE__, __TIME__);
    printf("PSRAM size: %u MBytes, psramHeap: %u bytes (%u Kbytes)\n",
           (unsigned) (psram_size / 1024U / 1024U),
           (unsigned) psram_heap_size,
           (unsigned) (psram_heap_size / 1024U));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static void board_kv_setup(void)
{
    esp_err_t err = board_kv_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "KV init failed: %s", esp_err_to_name(err));
    }

    err = board_kv_sys_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "system KV init failed: %s", esp_err_to_name(err));
        return;
    }

    size_t mac_size = BOARD_KV_SYS_MAC_SIZE;
    if (board_kv_sys_get(BOARD_KV_SYS_MAC_KEY, g_mac_addr, &mac_size) &&
        mac_size == BOARD_KV_SYS_MAC_SIZE) {
        const esp_err_t mac_err = esp_base_mac_addr_set(g_mac_addr);
        if (mac_err != ESP_OK) {
            ESP_LOGW(TAG, "stored base MAC rejected: %s", esp_err_to_name(mac_err));
        }
    }
    if (esp_base_mac_addr_get(g_mac_addr) != ESP_OK) {
        ESP_LOGW(TAG, "failed to read base MAC");
    }
    char mac_string[13] = {0};
    bin2hex(g_mac_addr, mac_string, BOARD_KV_SYS_MAC_SIZE, sizeof(mac_string));
    printf("esp32s3 start mac(%s) >>>>\n", mac_string);
}

void board_init(void)
{
    flash_init();
    cjson_hooks_init();
    board_kv_setup();
    board_network_init(NULL, NULL);

    esp_log_level_set("gpio", ESP_LOG_WARN);

    LED_init();
    if (board_settings_init() != ESP_OK) {
        ESP_LOGW(TAG, "persisted settings initialization failed");
    }
    app_tick_init();
    irda_init();
    ha_mqtt_start();
}
