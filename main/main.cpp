#include "esphome.h"
#include "esphome/components/bluetooth_connection/bluetooth_connection_bluedroid.h"
#include "esphome/components/bluetooth_connection/bluetooth_connection_hub.h"
#include "esphome/components/network/network_component.h"

#include <new>

#include "app_bridge.h"
#include "app_init.h"
#include "board_network.h"
#include "emotion_sensors.h"
#include "entity_helpers.h"
#include "esp_task_wdt.h"
#include "ha_mqtt_entities.h"
#include "ha_mqtt_web.h"
#include "ir_ac.h"
#include "ir_general_entities.h"
#include "ir_pro_parse.h"
#include "ir_proxy.h"
#include "ir_send_init.h"
#include "key_entities.h"
#include "ota_app.h"
#include "serial_improv.h"

using namespace esphome;
using std::min;
using std::max;
using namespace sensor;
using namespace text_sensor;

logger::Logger *logger_logger_id;
network::NetworkComponent *network_networkcomponent_id;
web_server_base::WebServerBase *web_server_base_webserverbase_id;
captive_portal::CaptivePortal *captive_portal_captiveportal_id;
wifi::WiFiComponent *wifi_wificomponent_id;
mdns::MDNSComponent *mdns_mdnscomponent_id;
web_server::WebServerOTAComponent *web_server_webserverotacomponent_id;
api::APIServer *api_apiserver_id;
using namespace api;
web_server::WebServer *web_server_webserver_id;
using namespace json;

static auto esphome_controllers() { return std::tuple{api_apiserver_id, web_server_webserver_id}; }
#include "esphome/core/controller_dispatch.h"
preferences::IntervalSyncer *preferences_intervalsyncer_id;

bluetooth_proxy::BluetoothProxy *bluetooth_proxy_bluetoothproxy_id;
esp32_ble_tracker::ESP32BLETracker *esp32_ble_tracker_esp32bletracker_id;
esp32_ble::ESP32BLE *esp32_ble_esp32ble_id;
esp32_ble_server::BLEServer *esp32_ble_server_bleserver_id;
improv_ble::ImprovBLEComponent *improv_ble_improvblecomponent_id = nullptr;
bluetooth_connection::BluetoothConnection *bluetooth_proxy_bluetoothconnection_id;
bluetooth_connection::BluetoothConnection *bluetooth_proxy_bluetoothconnection_id_2;
bluetooth_connection::BluetoothConnection *bluetooth_proxy_bluetoothconnection_id_3;

extern "C" bool g_print_log_enabled;

extern "C" void app_log_enabled_update(bool enabled)
{
    if (logger_logger_id != nullptr) {
        logger_logger_id->set_baud_rate(enabled ? 115200 : 0);
        logger_logger_id->set_log_level(enabled ? ESPHOME_LOG_LEVEL_DEBUG : ESPHOME_LOG_LEVEL_NONE);
    }
}

static void custom_components_register(void)
{
    key_entities_register();
    app_wifi_diag_register();
    ha_mqtt_entities_register();
    ha_mqtt_web_init();

    emotion_sensors_register();
    if (!emotion_sensors_shtxx_owns_usb_pins()) {
        serial_improv_init();
    }

    ir_send_init();
    ir_proxy_init();
    ir_ac_entities_register();
    ir_proto_entities_register();
    ir_general_entities_register();
    ota_app_init();

    esp_task_wdt_reset();
}

void setup()
{
    board_init();
#if defined(USE_ESP32) || defined(USE_LIBRETINY)
    esphome_main_task_handle = xTaskGetCurrentTaskHandle();
#endif

    new (&App) Application();
    std::string *name = new std::string("emotion-ultra-" + get_mac_address().substr(8));
    std::string *friendlyName = new std::string("eMotion Ultra");
    App.pre_setup(name->c_str(), name->length(), friendlyName->c_str(), friendlyName->length());
    App.looping_components_.init(100);

    logger_logger_id = new logger::Logger(115200);
    logger_logger_id->create_pthread_key();
    logger_logger_id->set_uart_selection(logger::UART_SELECTION_USB_SERIAL_JTAG);
    logger_logger_id->pre_setup();
    if (!g_print_log_enabled) {
        logger_logger_id->set_baud_rate(0);
        logger_logger_id->set_log_level(ESPHOME_LOG_LEVEL_NONE);
    }
    App.register_component_(logger_logger_id);

    web_server_base_webserverbase_id = new web_server_base::WebServerBase();
    web_server_base::global_web_server_base = web_server_base_webserverbase_id;

    captive_portal_captiveportal_id = new captive_portal::CaptivePortal(web_server_base_webserverbase_id);
    App.register_component_(captive_portal_captiveportal_id);

    wifi_wificomponent_id = new wifi::WiFiComponent();
    std::string *use_address = new std::string(*name + ".local");
    wifi_wificomponent_id->set_use_address(use_address->c_str());
    {
        wifi::WiFiAP wifi_wifiap_id = wifi::WiFiAP();
        wifi_wifiap_id.set_ssid(*name);
        wifi_wifiap_id.set_password("");
        wifi_wificomponent_id->set_ap(wifi_wifiap_id);
    }
    wifi_wificomponent_id->set_keep_scan_results(true);
    wifi_wificomponent_id->set_ap_timeout(60000);
    wifi_wificomponent_id->set_reboot_timeout(0);
    wifi_wificomponent_id->set_power_save_mode(wifi::WIFI_POWER_SAVE_NONE);
    wifi_wificomponent_id->set_passive_scan(false);
    wifi_wificomponent_id->set_enable_on_boot(true);

    network_networkcomponent_id = new network::NetworkComponent();
    App.register_component_(network_networkcomponent_id);
    App.register_component_(wifi_wificomponent_id);

    mdns_mdnscomponent_id = new mdns::MDNSComponent();
    App.register_component_(mdns_mdnscomponent_id);

    web_server_webserverotacomponent_id = new web_server::WebServerOTAComponent();
    App.register_component_(web_server_webserverotacomponent_id);

    api_apiserver_id = new api::APIServer();
    App.register_component_(api_apiserver_id);
    api_apiserver_id->set_port(6053);
    api_apiserver_id->set_reboot_timeout(900000);
    api_apiserver_id->set_batch_delay(100);

    web_server_webserver_id = new web_server::WebServer(web_server_base_webserverbase_id);
    App.register_component_(web_server_webserver_id);
    web_server_base_webserverbase_id->set_port(80);
    web_server_webserver_id->set_expose_log(false);
    web_server_webserver_id->set_include_internal(false);

    preferences_intervalsyncer_id = new preferences::IntervalSyncer();
    preferences_intervalsyncer_id->set_update_interval(60000);
    App.register_component_(preferences_intervalsyncer_id);

    // Bluetooth Proxy & BLE Tracker
    bluetooth_proxy_bluetoothproxy_id = new bluetooth_proxy::BluetoothProxy();
    App.register_component_(bluetooth_proxy_bluetoothproxy_id);
    bluetooth_proxy_bluetoothproxy_id->set_active(true);

    esp32_ble_tracker_esp32bletracker_id = new esp32_ble_tracker::ESP32BLETracker();
    App.register_component_(esp32_ble_tracker_esp32bletracker_id);

    esp32_ble_esp32ble_id = new esp32_ble::ESP32BLE();
    esp32_ble_esp32ble_id->set_enable_on_boot(true);
    esp32_ble_esp32ble_id->set_io_capability(esp32_ble::IO_CAP_NONE);
    esp32_ble_esp32ble_id->set_advertising_cycle_time(10000);
    App.register_component_(esp32_ble_esp32ble_id);

    bluetooth_proxy_bluetoothproxy_id->set_ble_hub(esp32_ble_tracker_esp32bletracker_id);

    auto *backend1 = new bluetooth_connection::BluedroidGattClient();
    App.register_component_(backend1);
    esp32_ble_tracker_esp32bletracker_id->register_client(backend1);
    bluetooth_proxy_bluetoothconnection_id = new bluetooth_connection::BluetoothConnection();
    bluetooth_proxy_bluetoothconnection_id->set_backend(backend1);
    bluetooth_proxy_bluetoothproxy_id->register_connection(bluetooth_proxy_bluetoothconnection_id);

    auto *backend2 = new bluetooth_connection::BluedroidGattClient();
    App.register_component_(backend2);
    esp32_ble_tracker_esp32bletracker_id->register_client(backend2);
    bluetooth_proxy_bluetoothconnection_id_2 = new bluetooth_connection::BluetoothConnection();
    bluetooth_proxy_bluetoothconnection_id_2->set_backend(backend2);
    bluetooth_proxy_bluetoothproxy_id->register_connection(bluetooth_proxy_bluetoothconnection_id_2);

    auto *backend3 = new bluetooth_connection::BluedroidGattClient();
    App.register_component_(backend3);
    esp32_ble_tracker_esp32bletracker_id->register_client(backend3);
    bluetooth_proxy_bluetoothconnection_id_3 = new bluetooth_connection::BluetoothConnection();
    bluetooth_proxy_bluetoothconnection_id_3->set_backend(backend3);
    bluetooth_proxy_bluetoothproxy_id->register_connection(bluetooth_proxy_bluetoothconnection_id_3);

    esp32_ble_tracker_esp32bletracker_id->set_parent(esp32_ble_esp32ble_id);
    { auto *h = esp32_ble_tracker_esp32bletracker_id; esp32_ble_esp32ble_id->add_gap_event_callback([h](esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) { h->gap_event_handler(event, param); }); }
    { auto *h = esp32_ble_tracker_esp32bletracker_id; esp32_ble_esp32ble_id->add_gap_scan_event_callback([h](const esp32_ble::BLEScanResult &scan_result) { h->gap_scan_event_handler(scan_result); }); }
    { auto *h = esp32_ble_tracker_esp32bletracker_id; esp32_ble_esp32ble_id->add_gattc_event_callback([h](esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if, esp_ble_gattc_cb_param_t *param) { h->gattc_event_handler(event, gattc_if, param); }); }
    { auto *h = esp32_ble_tracker_esp32bletracker_id; esp32_ble_esp32ble_id->add_ble_status_event_callback([h]() { h->ble_before_disabled_event_handler(); }); }

    esp32_ble_server_bleserver_id = new esp32_ble_server::BLEServer();
    App.register_component_(esp32_ble_server_bleserver_id);
    esp32_ble_server_bleserver_id->set_parent(esp32_ble_esp32ble_id);
    esp32_ble_server_bleserver_id->set_max_clients(1);
    esp32_ble_server_bleserver_id->set_advertising_required(false);
    { auto *h = esp32_ble_server_bleserver_id; esp32_ble_esp32ble_id->add_gatts_event_callback([h](esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) { h->gatts_event_handler(event, gatts_if, param); }); }
    { auto *h = esp32_ble_server_bleserver_id; esp32_ble_esp32ble_id->add_ble_status_event_callback([h]() { h->ble_before_disabled_event_handler(); }); }

    auto *dis_service = esp32_ble_server_bleserver_id->create_service(esp32_ble::ESPBTUUID::from_uint32(0x180A), false, 7);
    auto *mfr_char = dis_service->create_characteristic(esp32_ble::ESPBTUUID::from_uint32(0x2A29), esp32_ble_server::BLECharacteristic::PROPERTY_READ);
    mfr_char->set_value(std::vector<uint8_t>{'L', 'i', 'n', 'k', 'n', 'L', 'i', 'n', 'k'});
    auto *model_char = dis_service->create_characteristic(esp32_ble::ESPBTUUID::from_uint32(0x2A24), esp32_ble_server::BLECharacteristic::PROPERTY_READ);
    model_char->set_value(std::vector<uint8_t>{'e', 'M', 'o', 't', 'i', 'o', 'n', ' ', 'U', 'l', 't', 'r', 'a'});
    auto *ver_char = dis_service->create_characteristic(esp32_ble::ESPBTUUID::from_uint32(0x2A26), esp32_ble_server::BLECharacteristic::PROPERTY_READ);
    static const char s_ble_dis_ver[] = ESPHOME_PROJECT_VERSION;
    ver_char->set_value(std::vector<uint8_t>(s_ble_dis_ver, s_ble_dis_ver + sizeof(s_ble_dis_ver) - 1));
    esp32_ble_server_bleserver_id->set_device_information_service(dis_service);

    improv_ble_improvblecomponent_id = new improv_ble::ImprovBLEComponent();
    App.register_component_(improv_ble_improvblecomponent_id);
    improv_ble_improvblecomponent_id->set_identify_duration(10000);
    improv_ble_improvblecomponent_id->set_authorized_duration(60000);
    improv_ble_improvblecomponent_id->set_wifi_timeout(90000);

    esp32_ble_tracker_esp32bletracker_id->set_scan_duration(300);
    esp32_ble_tracker_esp32bletracker_id->set_scan_interval(512);
    esp32_ble_tracker_esp32bletracker_id->set_scan_window(48);
    esp32_ble_tracker_esp32bletracker_id->set_scan_active(true);
    esp32_ble_tracker_esp32bletracker_id->set_scan_continuous(false);
    esp32_ble_tracker_esp32bletracker_id->set_connection_scan_window(48);

    custom_components_register();

    App.setup();
    g_esphome_init_done = true;
}

void loop()
{
    App.loop();
}
