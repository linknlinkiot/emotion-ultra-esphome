#include "app_bridge.h"

#include <inttypes.h>

#include "board_network.h"
#include "entity_helpers.h"
#include "esp_gap_ble_api.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esphome.h"
#include "esphome/components/button/button.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

using namespace esphome;

extern esp32_ble::ESP32BLE *esp32_ble_esp32ble_id;

static const char *TAG = "app_bridge";

template <typename T>
static void register_text_diag_sensor(const char *name, const char *id, const char *icon)
{
    auto *sensor = new T();
    App.register_text_sensor(sensor);
    EntityHelper::configure(sensor, name, id);
    EntityHelper::set_disabled_by_default(sensor, false);
    EntityHelper::set_icon(sensor, icon);
    EntityHelper::set_entity_category(sensor, ::ENTITY_CATEGORY_DIAGNOSTIC);
    EntityHelper::setup_callbacks(sensor);
    sensor->setup();
}

namespace {

class BleDelayedEnabler final : public Component {
 public:
  void loop() override {
    const bool improv_active =
        improv_ble::global_improv_component != nullptr &&
        (improv_ble::global_improv_component->is_active() ||
         improv_ble::global_improv_component->should_start());
    if (improv_active) {
      if (this->scan_started_ && esp32_ble_tracker::global_esp32_ble_tracker != nullptr) {
        esp32_ble_tracker::global_esp32_ble_tracker->set_scan_continuous(false);
        esp32_ble_tracker::global_esp32_ble_tracker->stop_scan();
        this->scan_started_ = false;
        ESP_LOGI("BleEnableSw", "BLE proxy scan paused for Improv BLE provisioning");
      }
      this->connect_start_time_ = 0;
      return;
    }

    if (this->scan_started_) {
      return;
    }

    const uint32_t now = millis();
    bool connected = false;
    if (wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected()) {
      connected = true;
    } else if (board_network_is_connected()) {
      connected = true;
    }

    if (connected) {
      if (this->connect_start_time_ == 0) {
        this->connect_start_time_ = now;
      } else if (now - this->connect_start_time_ >= 5000) {
        this->scan_started_ = true;
        if (esp32_ble_esp32ble_id != nullptr && !esp32_ble_esp32ble_id->is_active()) {
          esp32_ble_esp32ble_id->enable();
        }
        if (esp32_ble_tracker::global_esp32_ble_tracker != nullptr) {
          esp32_ble_tracker::global_esp32_ble_tracker->set_scan_continuous(true);
          esp32_ble_tracker::global_esp32_ble_tracker->start_scan_if_idle();
          ESP_LOGI("BleEnableSw", "BLE scan enabled for Bluetooth Proxy");
        }
      }
    } else {
      this->connect_start_time_ = 0;
    }
  }

 protected:
  bool scan_started_{false};
  uint32_t connect_start_time_{0};
};

#if defined(USE_API_NOISE) && !defined(USE_API_NOISE_PSK_FROM_YAML)
/** Button entity (visible on Web UI & HA) to clear the provisioned Noise PSK without wiping Wi-Fi. */
class ResetApiKeyButton : public button::Button {
 protected:
  void press_action() override {
    if (api::global_api_server == nullptr) {
      ESP_LOGW(TAG, "API server unavailable; cannot clear Noise PSK");
      return;
    }
    if (!api::global_api_server->clear_noise_psk(true)) {
      ESP_LOGW(TAG, "Failed to clear API Noise PSK");
      return;
    }
    ESP_LOGI(TAG, "API Noise PSK cleared; rebooting to re-advertise provisioning");
    App.scheduler.set_timeout(nullptr, "reset_api_key_reboot", 500, []() { App.safe_reboot(); });
  }
};
#endif

#ifdef USE_API
/** Registers zero-polling event triggers on APIServer to log client connection/disconnection and encryption mode. */
static void register_api_mode_triggers() {
  if (api::global_api_server == nullptr) {
    return;
  }

  auto api_has_psk = []() -> bool {
#ifdef USE_API_NOISE
    return api::global_api_server != nullptr && api::global_api_server->get_noise_ctx().has_psk();
#else
    return false;
#endif
  };

  App.scheduler.set_timeout(nullptr, "api_mode_init_log", 0, [api_has_psk]() {
    const bool has_psk = api_has_psk();
    ESP_LOGI(TAG, "API init: noise_psk=%s", has_psk ? "SET (Noise encrypted)" : "NONE (unprovisioned)");
  });

#ifdef USE_API_CLIENT_CONNECTED_TRIGGER
  auto *conn_auto = new Automation<std::string, std::string>(api::global_api_server->get_client_connected_trigger());
  conn_auto->add_action(new LambdaAction<std::string, std::string>(
      [api_has_psk](std::string client_info, std::string client_address) {
        const bool has_psk = api_has_psk();
        ESP_LOGI(TAG, "API client '%s' (%s) connected [%s]",
                 client_info.c_str(), client_address.c_str(),
                 has_psk ? "Noise-Encrypted" : "Plaintext/Unprovisioned");
      }));
#endif

#ifdef USE_API_CLIENT_DISCONNECTED_TRIGGER
  auto *disc_auto = new Automation<std::string, std::string>(api::global_api_server->get_client_disconnected_trigger());
  disc_auto->add_action(new LambdaAction<std::string, std::string>(
      [](std::string client_info, std::string client_address) {
        ESP_LOGI(TAG, "API client '%s' (%s) disconnected",
                 client_info.c_str(), client_address.c_str());
      }));
#endif
}
#endif

}  // namespace

extern "C" {

void app_ble_scan_set(bool enable)
{
    if (esp32_ble_tracker::global_esp32_ble_tracker == nullptr) {
        ESP_LOGE(TAG, "BLE Tracker not initialized");
        return;
    }
    if (enable) {
        esp32_ble_tracker::global_esp32_ble_tracker->set_scan_continuous(true);
        esp32_ble_tracker::global_esp32_ble_tracker->start_scan_if_idle();
    } else {
        esp32_ble_tracker::global_esp32_ble_tracker->stop_scan();
    }
}

bool app_ble_scan_is_idle(void)
{
    if (esp32_ble_tracker::global_esp32_ble_tracker == nullptr) {
        return true;
    }
    return esp32_ble_tracker::global_esp32_ble_tracker->get_scanner_state() ==
           ble_device_base::ScannerState::IDLE;
}

void app_ble_scan_wait_idle(uint32_t timeout_ms)
{
    app_ble_scan_set(false);
    (void) esp_ble_gap_stop_scanning();
    uint32_t waited = 0;
    while (!app_ble_scan_is_idle() && waited < timeout_ms) {
        vTaskDelay(pdMS_TO_TICKS(10));
        waited += 10;
    }
}

}  // extern "C"

void app_wifi_diag_register(void)
{
    static bool s_registered = false;
    if (s_registered) {
        return;
    }
    s_registered = true;

    register_text_diag_sensor<wifi_info::SSIDWiFiInfo>("Connected SSID", "connected_ssid", "mdi:signal-variant");
    register_text_diag_sensor<wifi_info::MacAddressWifiInfo>("Mac Address", "mac_address", "mdi:wifi-marker");
    register_text_diag_sensor<wifi_info::IPAddressWiFiInfo>("IP Address", "ip_address", "mdi:ip-network");

    auto *wifi_signal_sensor = new wifi_signal::WiFiSignalSensor();
    wifi_signal_sensor->set_update_interval(60000);
    App.register_sensor(wifi_signal_sensor);
    AppHelper::register_component(wifi_signal_sensor);
    EntityHelper::configure(wifi_signal_sensor, "WiFi Signal", "wifi_signal_sensor");
    EntityHelper::set_device_class(wifi_signal_sensor, "signal_strength");
    EntityHelper::set_unit_of_measurement(wifi_signal_sensor, "dBm");
    EntityHelper::set_disabled_by_default(wifi_signal_sensor, false);
    EntityHelper::set_entity_category(wifi_signal_sensor, ::ENTITY_CATEGORY_DIAGNOSTIC);
    EntityHelper::set_icon(wifi_signal_sensor, "mdi:wifi-strength-2");
    wifi_signal_sensor->set_state_class(sensor::STATE_CLASS_MEASUREMENT);
    wifi_signal_sensor->set_force_update(false);
    EntityHelper::setup_callbacks(wifi_signal_sensor);

    AppHelper::register_component(new BleDelayedEnabler());

#if defined(USE_API_NOISE) && !defined(USE_API_NOISE_PSK_FROM_YAML)
    auto *reset_api_key_btn = new ResetApiKeyButton();
    App.register_button(reset_api_key_btn);
    EntityHelper::configure(reset_api_key_btn, "Reset ESPHome Encryption Key", "reset_esphome_encryption_key");
    EntityHelper::set_disabled_by_default(reset_api_key_btn, false);
    EntityHelper::set_icon(reset_api_key_btn, "mdi:key-remove");
    EntityHelper::set_entity_category(reset_api_key_btn, ::ENTITY_CATEGORY_CONFIG);
    EntityHelper::setup_callbacks(reset_api_key_btn);
#endif

#ifdef USE_API
    register_api_mode_triggers();
#endif
}
