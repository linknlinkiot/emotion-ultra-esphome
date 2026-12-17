#include "emotion_sensors.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <inttypes.h>
#include <limits.h>

#include <driver/usb_serial_jtag.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <sdkconfig.h>

#include "emotion_event_bus.h"
#include "emotion_nvs.h"
#include "emotion_opt3004.h"
#include "emotion_radar.h"
#include "emotion_radar_web.h"
#include "emotion_shtxx.h"

#include "entity_helpers.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"

extern "C" void app_log_enabled_update(bool enabled);

using namespace esphome;

namespace {

constexpr char kTag[] = "emotion_sensors";
constexpr uint32_t kMaxRadarTargets = EMOTION_RADAR_MAX_TARGETS;
constexpr uint32_t kMaxRadarZones = 4;
constexpr uint32_t kCoordPublishMinIntervalMs = 500;
constexpr float kCoordPublishDeltaM = 0.05F;
constexpr uint32_t kWorkerTickMs = 200;

struct RadarEntities {
  binary_sensor::BinarySensor *presence = nullptr;
  binary_sensor::BinarySensor *zone_presence[kMaxRadarZones] = {};
  sensor::Sensor *target_count = nullptr;
  sensor::Sensor *zone_target_count[kMaxRadarZones] = {};
  sensor::Sensor *target_x[kMaxRadarTargets] = {};
  sensor::Sensor *target_y[kMaxRadarTargets] = {};
  sensor::Sensor *target_z[kMaxRadarTargets] = {};
  text_sensor::TextSensor *firmware_version = nullptr;
  select::Select *sensitivity = nullptr;
  select::Select *trigger_speed = nullptr;
  select::Select *install_mode = nullptr;
  number::Number *absence_delay = nullptr;
  button::Button *reset_presence_btn = nullptr;
  button::Button *query_version_btn = nullptr;
  sensor::Sensor *enter_count = nullptr;
  sensor::Sensor *exit_count = nullptr;
  sensor::Sensor *net_count = nullptr;
  button::Button *reset_count_btn = nullptr;
  switch_::Switch *invert_direction_sw = nullptr;
  number::Number *door_center_x = nullptr;
  number::Number *door_threshold_width = nullptr;
  number::Number *fft_gate_db = nullptr;
};

static RadarEntities s_radar;
static char s_zone_names[kMaxRadarZones][20];
static char s_zone_target_names[kMaxRadarZones][28];
static char s_target_x_names[kMaxRadarTargets][24];
static char s_target_y_names[kMaxRadarTargets][24];
static char s_target_z_names[kMaxRadarTargets][24];
static sensor::Sensor *s_lux_sensor = nullptr;
static sensor::Sensor *s_temp_sensor = nullptr;
static sensor::Sensor *s_hum_sensor = nullptr;

static bool s_registered = false;
static bool s_opt3004_ready = false;
static volatile bool s_shtxx_owns_usb_pins = false;
static TaskHandle_t s_worker_task = nullptr;

class RadarSensitivitySelect final : public select::Select {
 public:
  void control(const std::string &value) override {
    emotion_radar_config_t cfg = {};
    if (emotion_radar_get_config(&cfg) != ESP_OK) return;
    if (value == "Low") cfg.sensitivity = 0;
    else if (value == "Medium") cfg.sensitivity = 1;
    else if (value == "High") cfg.sensitivity = 2;
    else return;
    if (emotion_radar_apply_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

class RadarTriggerSpeedSelect final : public select::Select {
 public:
  void control(const std::string &value) override {
    emotion_radar_config_t cfg = {};
    if (emotion_radar_get_config(&cfg) != ESP_OK) return;
    if (value == "Low") cfg.trigger_speed = 0;
    else if (value == "Medium") cfg.trigger_speed = 1;
    else if (value == "High") cfg.trigger_speed = 2;
    else return;
    if (emotion_radar_apply_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

class RadarInstallModeSelect final : public select::Select {
 public:
  void control(const std::string &value) override {
    emotion_radar_config_t cfg = {};
    if (emotion_radar_get_config(&cfg) != ESP_OK) return;
    if (value == "Ceiling") cfg.install_mode = 0;
    else if (value == "Wall") cfg.install_mode = 1;
    else return;
    if (emotion_radar_apply_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

class RadarDelayNumber final : public number::Number {
 public:
  void control(float value) override {
    if (std::isnan(value) || value < 0.0F || value > 3600.0F) return;
    emotion_radar_config_t cfg = {};
    if (emotion_radar_get_config(&cfg) != ESP_OK) return;
    const uint16_t sec = static_cast<uint16_t>(value + 0.5F);
    cfg.delay_seconds = sec;
    cfg.delay_seconds1 = sec;
    cfg.delay_seconds2 = sec;
    cfg.delay_seconds3 = sec;
    for (size_t i = 0; i < 4; ++i) {
      cfg.duration_seconds[i] = sec;
    }
    if (emotion_radar_apply_config(&cfg) == ESP_OK) {
      this->publish_state(static_cast<float>(sec));
    }
  }
};

class RadarResetButton final : public button::Button {
 public:
  void press_action() override {
    const esp_err_t err = emotion_radar_reset_presence();
    ESP_LOGI(kTag, "Radar reset presence -> %s", esp_err_to_name(err));
  }
};

class RadarQueryVersionButton final : public button::Button {
 public:
  void press_action() override {
    const esp_err_t err = emotion_radar_request_version(2000);
    ESP_LOGI(kTag, "Radar version query -> %s", esp_err_to_name(err));
    emotion_radar_version_t ver = {};
    if (emotion_radar_get_version(&ver) == ESP_OK && ver.valid && s_radar.firmware_version != nullptr) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%u.%u.%u (P%u)",
                    ver.major, ver.minor, ver.patch, ver.project);
      s_radar.firmware_version->publish_state(buf);
    }
  }
};

class RadarResetCountButton final : public button::Button {
 public:
  void press_action() override {
    const esp_err_t err = emotion_radar_counter_reset();
    ESP_LOGI(kTag, "Radar reset people count -> %s", esp_err_to_name(err));
    if (err == ESP_OK) {
      if (s_radar.enter_count != nullptr) s_radar.enter_count->publish_state(0.0F);
      if (s_radar.exit_count != nullptr) s_radar.exit_count->publish_state(0.0F);
      if (s_radar.net_count != nullptr) s_radar.net_count->publish_state(0.0F);
    }
  }
};

class RadarInvertDirectionSwitch final : public switch_::Switch {
 public:
  void write_state(bool state) override {
    emotion_radar_counter_config_t cfg = {};
    if (emotion_radar_counter_get_config(&cfg) != ESP_OK) return;
    cfg.invert_x = state;
    if (emotion_radar_counter_set_config(&cfg) == ESP_OK) {
      this->publish_state(state);
    }
  }
};

class RadarDoorCenterXNumber final : public number::Number {
 public:
  void control(float value) override {
    if (std::isnan(value) || value < -2.0F || value > 2.0F) return;
    emotion_radar_counter_config_t cfg = {};
    if (emotion_radar_counter_get_config(&cfg) != ESP_OK) return;
    cfg.door_x_center_m = value;
    if (emotion_radar_counter_set_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

class RadarDoorWidthNumber final : public number::Number {
 public:
  void control(float value) override {
    if (std::isnan(value) || value < 0.10F || value > 1.50F) return;
    emotion_radar_counter_config_t cfg = {};
    if (emotion_radar_counter_get_config(&cfg) != ESP_OK) return;
    cfg.hysteresis_half_m = value;
    if (emotion_radar_counter_set_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

class RadarFftGateNumber final : public number::Number {
 public:
  void control(float value) override {
    if (std::isnan(value) || value < 0.0F || value > 30.0F) return;
    emotion_radar_counter_config_t cfg = {};
    if (emotion_radar_counter_get_config(&cfg) != ESP_OK) return;
    cfg.fft_gate_db = value;
    if (emotion_radar_counter_set_config(&cfg) == ESP_OK) {
      this->publish_state(value);
    }
  }
};

sensor::Sensor *register_numeric_sensor(const char *name, const char *object_id,
                                        const char *unit, const char *device_class,
                                        const char *icon, int8_t accuracy_decimals,
                                        EntityCategory category = ENTITY_CATEGORY_NONE)
{
  auto *s = new sensor::Sensor();
  App.register_sensor(s);
  EntityHelper::configure(s, name, object_id);
  EntityHelper::set_disabled_by_default(s, false);
  if (unit != nullptr && unit[0] != '\0') {
    EntityHelper::set_unit_of_measurement(s, unit);
  }
  if (device_class != nullptr && device_class[0] != '\0') {
    EntityHelper::set_device_class(s, device_class);
  }
  if (icon != nullptr && icon[0] != '\0') {
    EntityHelper::set_icon(s, icon);
  }
  EntityHelper::set_entity_category(s, category);
  s->set_accuracy_decimals(accuracy_decimals);
  s->set_state_class(sensor::STATE_CLASS_MEASUREMENT);
  s->set_force_update(false);
  EntityHelper::setup_callbacks(s);
  return s;
}

binary_sensor::BinarySensor *register_occupancy_sensor(const char *name, const char *object_id,
                                                       const char *icon)
{
  auto *b = new binary_sensor::BinarySensor();
  App.register_binary_sensor(b);
  EntityHelper::configure(b, name, object_id);
  EntityHelper::set_disabled_by_default(b, false);
  EntityHelper::set_device_class(b, "occupancy");
  EntityHelper::set_icon(b, icon);
  EntityHelper::set_entity_category(b, ENTITY_CATEGORY_NONE);
  EntityHelper::setup_callbacks(b);
  return b;
}

void register_shtxx_entities()
{
  if (s_temp_sensor == nullptr) {
    s_temp_sensor = register_numeric_sensor(
        "Temperature", "temperature", "°C", "temperature", "mdi:thermometer", 2);
  }
  if (s_hum_sensor == nullptr) {
    s_hum_sensor = register_numeric_sensor(
        "Humidity", "humidity", "%", "humidity", "mdi:water-percent", 2);
  }
}

const char *level_to_text(uint8_t level)
{
  if (level == 0) return "Low";
  if (level == 1) return "Medium";
  return "High";
}

void sync_radar_config_entities()
{
  emotion_radar_config_t cfg = {};
  if (emotion_radar_get_config(&cfg) != ESP_OK) {
    return;
  }
  if (s_radar.sensitivity != nullptr) {
    s_radar.sensitivity->publish_state(level_to_text(cfg.sensitivity));
  }
  if (s_radar.trigger_speed != nullptr) {
    s_radar.trigger_speed->publish_state(level_to_text(cfg.trigger_speed));
  }
  if (s_radar.install_mode != nullptr) {
    s_radar.install_mode->publish_state(cfg.install_mode == 0 ? "Ceiling" : "Wall");
  }
  if (s_radar.absence_delay != nullptr) {
    s_radar.absence_delay->publish_state(static_cast<float>(cfg.delay_seconds));
  }
  emotion_radar_counter_config_t cnt_cfg = {};
  if (emotion_radar_counter_get_config(&cnt_cfg) == ESP_OK) {
    if (s_radar.invert_direction_sw != nullptr) {
      s_radar.invert_direction_sw->publish_state(cnt_cfg.invert_x);
    }
    if (s_radar.door_center_x != nullptr) {
      s_radar.door_center_x->publish_state(cnt_cfg.door_x_center_m);
    }
    if (s_radar.door_threshold_width != nullptr) {
      s_radar.door_threshold_width->publish_state(cnt_cfg.hysteresis_half_m);
    }
    if (s_radar.fft_gate_db != nullptr) {
      s_radar.fft_gate_db->publish_state(cnt_cfg.fft_gate_db);
    }
  }
}

void sync_radar_version_entity(char *last_ver, size_t last_ver_size)
{
  emotion_radar_version_t ver = {};
  if (emotion_radar_get_version(&ver) != ESP_OK || !ver.valid || s_radar.firmware_version == nullptr) {
    return;
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%u.%u.%u (P%u)",
                ver.major, ver.minor, ver.patch, ver.project);
  if (std::strcmp(buf, last_ver) != 0) {
    std::snprintf(last_ver, last_ver_size, "%s", buf);
    std::string ver_str(buf);
    App.scheduler.set_timeout(nullptr, "radar_ver", 0, [ver_str]() {
      if (s_radar.firmware_version != nullptr) {
        s_radar.firmware_version->publish_state(ver_str);
      }
    });
  }
}

void publish_radar_state_to_esphome(const emotion_radar_state_t &st,
                                    const emotion_radar_state_t &prev_occ,
                                    bool force_occ,
                                    emotion_radar_state_t &last_coords,
                                    bool force_coords)
{
  auto *copy = new emotion_radar_state_t(st);
  const bool update_occ = force_occ ||
      st.occupied != prev_occ.occupied ||
      st.target_count != prev_occ.target_count ||
      std::memcmp(st.area_occupied, prev_occ.area_occupied, sizeof(st.area_occupied)) != 0 ||
      std::memcmp(st.area_target_count, prev_occ.area_target_count, sizeof(st.area_target_count)) != 0;

  bool update_coords = force_coords || st.target_count != last_coords.target_count;
  if (!update_coords) {
    for (uint32_t i = 0; i < kMaxRadarTargets; ++i) {
      const float x = (i < st.target_count) ? st.target_x[i] : 0.0F;
      const float y = (i < st.target_count) ? st.target_y[i] : 0.0F;
      const float z = (i < st.target_count) ? st.target_z[i] : 0.0F;
      if (std::fabs(x - last_coords.target_x[i]) >= kCoordPublishDeltaM ||
          std::fabs(y - last_coords.target_y[i]) >= kCoordPublishDeltaM ||
          std::fabs(z - last_coords.target_z[i]) >= kCoordPublishDeltaM) {
        update_coords = true;
        break;
      }
    }
  }
  if (update_coords) {
    last_coords = st;
    for (uint32_t i = st.target_count; i < kMaxRadarTargets; ++i) {
      last_coords.target_x[i] = 0.0F;
      last_coords.target_y[i] = 0.0F;
      last_coords.target_z[i] = 0.0F;
    }
  }

  if (!update_occ && !update_coords) {
    delete copy;
    return;
  }

  App.scheduler.set_timeout(nullptr, "radar_pub", 0, [copy, update_occ, update_coords]() {
    if (update_occ) {
      if (s_radar.presence != nullptr) {
        s_radar.presence->publish_state(copy->occupied);
      }
      if (s_radar.target_count != nullptr) {
        s_radar.target_count->publish_state(static_cast<float>(copy->target_count));
      }
      for (uint32_t z = 0; z < kMaxRadarZones; ++z) {
        if (s_radar.zone_presence[z] != nullptr) {
          s_radar.zone_presence[z]->publish_state(copy->area_occupied[z]);
        }
        if (s_radar.zone_target_count[z] != nullptr) {
          s_radar.zone_target_count[z]->publish_state(static_cast<float>(copy->area_target_count[z]));
        }
      }
    }
    if (update_coords) {
      for (uint32_t i = 0; i < kMaxRadarTargets; ++i) {
        const bool active = i < copy->target_count;
        const float x = active ? copy->target_x[i] : 0.0F;
        const float y = active ? copy->target_y[i] : 0.0F;
        const float z = active ? copy->target_z[i] : 0.0F;
        if (s_radar.target_x[i] != nullptr) s_radar.target_x[i]->publish_state(x);
        if (s_radar.target_y[i] != nullptr) s_radar.target_y[i]->publish_state(y);
        if (s_radar.target_z[i] != nullptr) s_radar.target_z[i]->publish_state(z);
      }
    }
    delete copy;
  });
}

void sensor_worker_task(void *)
{
  const TickType_t opt_period = pdMS_TO_TICKS(CONFIG_EMOTION_OPT3004_SAMPLE_INTERVAL_MS);
  const TickType_t sht_period = pdMS_TO_TICKS(CONFIG_EMOTION_SHTXX_SAMPLE_INTERVAL_MS);
  const TickType_t coord_period = pdMS_TO_TICKS(kCoordPublishMinIntervalMs);
  const TickType_t ver_period = pdMS_TO_TICKS(5000);

  TickType_t next_opt = 0;
  TickType_t next_sht = 0;
  TickType_t next_coord = 0;
  TickType_t next_ver = 0;

  int32_t last_lux = -1;
  uint32_t opt_errors = 0;
  int32_t last_temp_centi = INT32_MIN;
  int32_t last_hum_centi = INT32_MIN;
  uint8_t sht_errors = 0;
  bool sht_usb_released = false;

  emotion_radar_state_t prev_radar_occ = {};
  emotion_radar_state_t last_radar_coords = {};
  bool radar_initialized = false;
  bool counter_initialized = false;
  uint32_t last_counter_seq = 0;
  char last_radar_ver[32] = {};

  while (true) {
    const TickType_t now = xTaskGetTickCount();

    /* 1. Radar state, coordinates, people counter & firmware version */
    emotion_radar_counter_tick();
    emotion_radar_counter_state_t cnt_st = {};
    if (emotion_radar_counter_get_state(&cnt_st) == ESP_OK &&
        (!counter_initialized || cnt_st.seq != last_counter_seq)) {
      counter_initialized = true;
      last_counter_seq = cnt_st.seq;
      App.scheduler.set_timeout(nullptr, "radar_cnt", 0, [cnt_st]() {
        if (s_radar.enter_count != nullptr) {
          s_radar.enter_count->publish_state(static_cast<float>(cnt_st.enter_count));
        }
        if (s_radar.exit_count != nullptr) {
          s_radar.exit_count->publish_state(static_cast<float>(cnt_st.exit_count));
        }
        if (s_radar.net_count != nullptr) {
          s_radar.net_count->publish_state(static_cast<float>(cnt_st.net_count));
        }
      });
    }

    emotion_radar_state_t radar_st = {};
    if (emotion_radar_get_state(&radar_st) == ESP_OK) {
      const bool coord_due = !radar_initialized || static_cast<int32_t>(now - next_coord) >= 0;
      publish_radar_state_to_esphome(radar_st, prev_radar_occ, !radar_initialized,
                                     last_radar_coords, !radar_initialized);
      prev_radar_occ = radar_st;
      radar_initialized = true;
      if (coord_due) {
        next_coord = now + coord_period;
      }
    }
    if (static_cast<int32_t>(now - next_ver) >= 0) {
      sync_radar_version_entity(last_radar_ver, sizeof(last_radar_ver));
      next_ver = now + ver_period;
    }

    /* 2. OPT3004 illuminance */
    if (s_opt3004_ready && static_cast<int32_t>(now - next_opt) >= 0) {
      next_opt = now + opt_period;
      int32_t lux = 0;
      const esp_err_t err = emotion_opt3004_read_lux(&lux);
      if (err == ESP_OK) {
        opt_errors = 0;
        if (lux != last_lux) {
          last_lux = lux;
          App.scheduler.set_timeout(nullptr, "opt_lux", 0, [lux]() {
            if (s_lux_sensor != nullptr) {
              s_lux_sensor->publish_state(static_cast<float>(lux));
            }
          });
        }
      } else {
        ++opt_errors;
        if ((opt_errors % 10U) == 0U) {
          ESP_LOGW(kTag, "OPT3004 read failed (%" PRIu32 "): %s; reconfiguring",
                   opt_errors, esp_err_to_name(err));
          (void) emotion_opt3004_reconfigure();
        }
      }
    }

    /* 3. SHTxx temperature/humidity (coexisting with USB Serial/JTAG on GPIO19/20) */
    if (!sht_usb_released && static_cast<int32_t>(now - next_sht) >= 0) {
      next_sht = now + sht_period;
      if (emotion_shtxx_type() == EMOTION_SHTXX_UNKNOWN) {
        const esp_err_t init_err = emotion_shtxx_init();
        if (init_err == ESP_OK) {
          s_shtxx_owns_usb_pins = true;
          app_log_enabled_update(false);
          App.scheduler.set_timeout(nullptr, "sht_reg", 0, []() {
            const bool need_api_sync = (s_temp_sensor == nullptr || s_hum_sensor == nullptr);
            register_shtxx_entities();
#ifdef USE_API
            if (need_api_sync && App.is_setup_complete() && api::global_api_server != nullptr) {
              ApiHelper::force_client_reconnect(api::global_api_server);
            }
#endif
          });
        } else if (init_err == ESP_ERR_NOT_FOUND) {
          s_shtxx_owns_usb_pins = false;
          emotion_shtxx_release_pins();
          sht_usb_released = true;
        }
      }

      if (emotion_shtxx_type() != EMOTION_SHTXX_UNKNOWN) {
        int32_t temp_centi = 0;
        int32_t hum_centi = 0;
        const esp_err_t err = emotion_shtxx_read(&temp_centi, &hum_centi);
        if (err == ESP_OK) {
          sht_errors = 0;
          if (std::abs(temp_centi - last_temp_centi) >= 5 ||
              std::abs(hum_centi - last_hum_centi) >= 10) {
            last_temp_centi = temp_centi;
            last_hum_centi = hum_centi;
            const float temp_c = static_cast<float>(temp_centi) / 100.0F;
            const float hum_pct = static_cast<float>(hum_centi) / 100.0F;
            App.scheduler.set_timeout(nullptr, "sht_pub", 0, [temp_c, hum_pct]() {
              if (s_temp_sensor != nullptr) s_temp_sensor->publish_state(temp_c);
              if (s_hum_sensor != nullptr) s_hum_sensor->publish_state(hum_pct);
            });
          }
        } else if (++sht_errors >= 3) {
          sht_errors = 0;
          emotion_shtxx_mark_disconnected();
          s_shtxx_owns_usb_pins = false;
          emotion_shtxx_release_pins();
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(kWorkerTickMs));
  }
}

}  // namespace

extern "C" bool emotion_sensors_shtxx_owns_usb_pins(void)
{
  return s_shtxx_owns_usb_pins;
}

extern "C" void emotion_sensors_register(void)
{
  if (s_registered) {
    return;
  }
  s_registered = true;

  ESP_ERROR_CHECK_WITHOUT_ABORT(emotion_event_bus_init());
  ESP_ERROR_CHECK_WITHOUT_ABORT(emotion_nvs_init());

  /* Register OPT3004 illuminance entity */
  s_lux_sensor = register_numeric_sensor(
      "Illuminance", "illuminance", "lx", "illuminance", "mdi:brightness-6", 0);

  /* Probe SHTxx early so Temperature & Humidity are only registered when present */
  const esp_err_t sht_err = emotion_shtxx_init();
  if (sht_err == ESP_OK) {
    s_shtxx_owns_usb_pins = true;
    app_log_enabled_update(false);
    register_shtxx_entities();
  } else if (sht_err == ESP_ERR_NOT_FOUND) {
    s_shtxx_owns_usb_pins = false;
    emotion_shtxx_release_pins();
  } else {
    ESP_LOGW(kTag, "SHTxx probe deferred (%s); GPIO19/20 kept for USB Serial/JTAG",
             esp_err_to_name(sht_err));
  }

  /* Register 60 GHz Radar Presence & Target Count entities */
  s_radar.presence = register_occupancy_sensor("Radar Presence", "radar_presence", "mdi:motion-sensor");
  s_radar.target_count = register_numeric_sensor(
      "Radar Target Count", "radar_target_count", "", "", "mdi:account-multiple", 0);

  for (uint32_t z = 0; z < kMaxRadarZones; ++z) {
    char id_buf[32];
    std::snprintf(s_zone_names[z], sizeof(s_zone_names[z]), "Radar Zone %u", static_cast<unsigned>(z + 1));
    std::snprintf(id_buf, sizeof(id_buf), "radar_zone_%u", static_cast<unsigned>(z + 1));
    s_radar.zone_presence[z] = register_occupancy_sensor(s_zone_names[z], id_buf, "mdi:radar");

    std::snprintf(s_zone_target_names[z], sizeof(s_zone_target_names[z]), "Radar Zone %u Targets",
                  static_cast<unsigned>(z + 1));
    std::snprintf(id_buf, sizeof(id_buf), "radar_zone_%u_targets", static_cast<unsigned>(z + 1));
    s_radar.zone_target_count[z] = register_numeric_sensor(
        s_zone_target_names[z], id_buf, "", "", "mdi:account-group", 0);
  }

  /* Register Target X/Y/Z Coordinates */
  for (uint32_t i = 0; i < kMaxRadarTargets; ++i) {
    const unsigned idx = static_cast<unsigned>(i + 1);
    char id_x[32], id_y[32], id_z[32];
    std::snprintf(s_target_x_names[i], sizeof(s_target_x_names[i]), "Radar Target %u X", idx);
    std::snprintf(id_x, sizeof(id_x), "radar_target_%u_x", idx);
    std::snprintf(s_target_y_names[i], sizeof(s_target_y_names[i]), "Radar Target %u Y", idx);
    std::snprintf(id_y, sizeof(id_y), "radar_target_%u_y", idx);
    std::snprintf(s_target_z_names[i], sizeof(s_target_z_names[i]), "Radar Target %u Z", idx);
    std::snprintf(id_z, sizeof(id_z), "radar_target_%u_z", idx);
    s_radar.target_x[i] = register_numeric_sensor(s_target_x_names[i], id_x, "m", "distance", "mdi:axis-x-arrow", 2);
    s_radar.target_y[i] = register_numeric_sensor(s_target_y_names[i], id_y, "m", "distance", "mdi:axis-y-arrow", 2);
    s_radar.target_z[i] = register_numeric_sensor(s_target_z_names[i], id_z, "m", "distance", "mdi:axis-z-arrow", 2);
  }

  /* Radar Version (Diagnostic) */
  s_radar.firmware_version = new text_sensor::TextSensor();
  App.register_text_sensor(s_radar.firmware_version);
  EntityHelper::configure(s_radar.firmware_version, "Radar Firmware", "radar_firmware_info");
  EntityHelper::set_disabled_by_default(s_radar.firmware_version, false);
  EntityHelper::set_icon(s_radar.firmware_version, "mdi:chip");
  EntityHelper::set_entity_category(s_radar.firmware_version, ENTITY_CATEGORY_DIAGNOSTIC);
  EntityHelper::setup_callbacks(s_radar.firmware_version);

  /* Radar Configuration Entities */
  s_radar.sensitivity = new RadarSensitivitySelect();
  App.register_select(s_radar.sensitivity);
  EntityHelper::configure(s_radar.sensitivity, "Radar Sensitivity", "radar_sensitivity");
  EntityHelper::set_icon(s_radar.sensitivity, "mdi:tune");
  EntityHelper::set_entity_category(s_radar.sensitivity, ENTITY_CATEGORY_CONFIG);
  s_radar.sensitivity->traits.set_options({"Low", "Medium", "High"});
  EntityHelper::setup_callbacks(s_radar.sensitivity);

  s_radar.trigger_speed = new RadarTriggerSpeedSelect();
  App.register_select(s_radar.trigger_speed);
  EntityHelper::configure(s_radar.trigger_speed, "Radar Trigger Speed", "radar_trigger_speed");
  EntityHelper::set_icon(s_radar.trigger_speed, "mdi:speedometer");
  EntityHelper::set_entity_category(s_radar.trigger_speed, ENTITY_CATEGORY_CONFIG);
  s_radar.trigger_speed->traits.set_options({"Low", "Medium", "High"});
  EntityHelper::setup_callbacks(s_radar.trigger_speed);

  s_radar.install_mode = new RadarInstallModeSelect();
  App.register_select(s_radar.install_mode);
  EntityHelper::configure(s_radar.install_mode, "Radar Install Mode", "radar_install_mode");
  EntityHelper::set_icon(s_radar.install_mode, "mdi:ceiling-light");
  EntityHelper::set_entity_category(s_radar.install_mode, ENTITY_CATEGORY_CONFIG);
  s_radar.install_mode->traits.set_options({"Ceiling", "Wall"});
  EntityHelper::setup_callbacks(s_radar.install_mode);

  s_radar.absence_delay = new RadarDelayNumber();
  App.register_number(s_radar.absence_delay);
  EntityHelper::configure(s_radar.absence_delay, "Radar Absence Delay", "radar_absence_delay");
  EntityHelper::set_icon(s_radar.absence_delay, "mdi:timer-outline");
  EntityHelper::set_unit_of_measurement(s_radar.absence_delay, "s");
  EntityHelper::set_entity_category(s_radar.absence_delay, ENTITY_CATEGORY_CONFIG);
  s_radar.absence_delay->traits.set_min_value(0.0F);
  s_radar.absence_delay->traits.set_max_value(3600.0F);
  s_radar.absence_delay->traits.set_step(1.0F);
  EntityHelper::setup_callbacks(s_radar.absence_delay);

  s_radar.reset_presence_btn = new RadarResetButton();
  App.register_button(s_radar.reset_presence_btn);
  EntityHelper::configure(s_radar.reset_presence_btn, "Radar Reset Presence", "radar_reset_presence");
  EntityHelper::set_icon(s_radar.reset_presence_btn, "mdi:account-off-outline");
  EntityHelper::set_entity_category(s_radar.reset_presence_btn, ENTITY_CATEGORY_CONFIG);
  EntityHelper::setup_callbacks(s_radar.reset_presence_btn);

  s_radar.query_version_btn = new RadarQueryVersionButton();
  App.register_button(s_radar.query_version_btn);
  EntityHelper::configure(s_radar.query_version_btn, "Radar Query Version", "radar_query_version");
  EntityHelper::set_icon(s_radar.query_version_btn, "mdi:refresh");
  EntityHelper::set_entity_category(s_radar.query_version_btn, ENTITY_CATEGORY_DIAGNOSTIC);
  EntityHelper::setup_callbacks(s_radar.query_version_btn);

  /* People Counting Entities (Enter / Exit / Net + Controls) */
  s_radar.enter_count = register_numeric_sensor(
      "Radar Enter Count", "radar_enter_count", "", "", "mdi:account-arrow-right", 0);
  s_radar.enter_count->set_state_class(sensor::STATE_CLASS_TOTAL_INCREASING);

  s_radar.exit_count = register_numeric_sensor(
      "Radar Exit Count", "radar_exit_count", "", "", "mdi:account-arrow-left", 0);
  s_radar.exit_count->set_state_class(sensor::STATE_CLASS_TOTAL_INCREASING);

  s_radar.net_count = register_numeric_sensor(
      "Radar Net Count", "radar_net_count", "", "", "mdi:account-group", 0);

  s_radar.reset_count_btn = new RadarResetCountButton();
  App.register_button(s_radar.reset_count_btn);
  EntityHelper::configure(s_radar.reset_count_btn, "Radar Reset People Count", "radar_reset_people_count");
  EntityHelper::set_icon(s_radar.reset_count_btn, "mdi:counter");
  EntityHelper::set_entity_category(s_radar.reset_count_btn, ENTITY_CATEGORY_CONFIG);
  EntityHelper::setup_callbacks(s_radar.reset_count_btn);

  s_radar.invert_direction_sw = new RadarInvertDirectionSwitch();
  App.register_switch(s_radar.invert_direction_sw);
  EntityHelper::configure(s_radar.invert_direction_sw, "Radar Invert Direction", "radar_invert_direction");
  EntityHelper::set_icon(s_radar.invert_direction_sw, "mdi:swap-horizontal");
  EntityHelper::set_entity_category(s_radar.invert_direction_sw, ENTITY_CATEGORY_CONFIG);
  EntityHelper::setup_callbacks(s_radar.invert_direction_sw);

  s_radar.door_center_x = new RadarDoorCenterXNumber();
  App.register_number(s_radar.door_center_x);
  EntityHelper::configure(s_radar.door_center_x, "Radar Door Center X", "radar_door_center_x");
  EntityHelper::set_icon(s_radar.door_center_x, "mdi:door");
  EntityHelper::set_unit_of_measurement(s_radar.door_center_x, "m");
  EntityHelper::set_entity_category(s_radar.door_center_x, ENTITY_CATEGORY_CONFIG);
  s_radar.door_center_x->traits.set_min_value(-2.0F);
  s_radar.door_center_x->traits.set_max_value(2.0F);
  s_radar.door_center_x->traits.set_step(0.05F);
  EntityHelper::setup_callbacks(s_radar.door_center_x);

  s_radar.door_threshold_width = new RadarDoorWidthNumber();
  App.register_number(s_radar.door_threshold_width);
  EntityHelper::configure(s_radar.door_threshold_width, "Radar Door Threshold Width", "radar_door_threshold_width");
  EntityHelper::set_icon(s_radar.door_threshold_width, "mdi:arrow-left-right");
  EntityHelper::set_unit_of_measurement(s_radar.door_threshold_width, "m");
  EntityHelper::set_entity_category(s_radar.door_threshold_width, ENTITY_CATEGORY_CONFIG);
  s_radar.door_threshold_width->traits.set_min_value(0.10F);
  s_radar.door_threshold_width->traits.set_max_value(1.50F);
  s_radar.door_threshold_width->traits.set_step(0.05F);
  EntityHelper::setup_callbacks(s_radar.door_threshold_width);

  s_radar.fft_gate_db = new RadarFftGateNumber();
  App.register_number(s_radar.fft_gate_db);
  EntityHelper::configure(s_radar.fft_gate_db, "Radar FFT Gate Threshold", "radar_fft_gate_db");
  EntityHelper::set_icon(s_radar.fft_gate_db, "mdi:sine-wave");
  EntityHelper::set_unit_of_measurement(s_radar.fft_gate_db, "dB");
  EntityHelper::set_entity_category(s_radar.fft_gate_db, ENTITY_CATEGORY_CONFIG);
  s_radar.fft_gate_db->traits.set_min_value(0.0F);
  s_radar.fft_gate_db->traits.set_max_value(30.0F);
  s_radar.fft_gate_db->traits.set_step(1.0F);
  EntityHelper::setup_callbacks(s_radar.fft_gate_db);

  /* Probe remaining hardware drivers */
  const esp_err_t opt_err = emotion_opt3004_init();
  s_opt3004_ready = (opt_err == ESP_OK);
  if (!s_opt3004_ready) {
    ESP_LOGW(kTag, "OPT3004 probe failed: %s", esp_err_to_name(opt_err));
  }

  const esp_err_t radar_err = emotion_radar_start();
  if (radar_err != ESP_OK) {
    ESP_LOGE(kTag, "emotion_radar_start failed: %s", esp_err_to_name(radar_err));
  } else {
    sync_radar_config_entities();
  }

  if (xTaskCreate(sensor_worker_task, "emotion_sensors", 4096, nullptr, 3, &s_worker_task) != pdPASS) {
    ESP_LOGE(kTag, "Failed to create emotion_sensors worker task");
  }
  emotion_radar_web_init();
}
