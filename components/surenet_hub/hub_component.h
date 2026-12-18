#pragma once

#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/event/event.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/task_util/task_util.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/time/real_time_clock.h"
#ifdef USE_ESP32
#include "esphome/components/wifi/wifi_component.h"
#endif
#include "esphome/core/component.h"
#include "hub_entities.h"
#include "hub_messages.h"
#include "hub_task.h"

namespace esphome::surenet_hub {

#ifdef USE_ESP32
using NetworkListener = wifi::WiFiConnectStateListener;
#else
struct NetworkListener {};
#endif

/// 2025-01-01 as unix time. Earlier clock values mean that the clock is not set.
static constexpr int64_t CLOCK_VALID_FROM = 1735689600;

/// On the ESP32 the radio only runs while Wi-Fi is connected. Wi-Fi cannot scan or associate while 802.15.4 listens.
/// Other targets start the radio at setup.
class SurenetHub : public Component, public NetworkListener {
 public:
  SurenetHub();

  void setup() override;
  void loop() override;
  void dump_config() override;
#ifdef USE_ESP32
  void on_wifi_connect_state(StringRef ssid, std::span<const uint8_t, 6> bssid) override;
#endif
  void on_shutdown() override;

  void set_time(time::RealTimeClock *time) { this->time_ = time; }
  void set_channel(uint8_t channel) { this->channel_ = channel; }
  /// Order: unlocked, keep in, keep out, locked.
  void set_lock_mode_option(size_t index, const char *option) { this->lock_mode_options_[index] = option; }
  void add_pet(Pet *pet) { this->pets_.push_back(pet); }

  void set_provisioned_sensor(binary_sensor::BinarySensor *sensor) { this->provisioned_ = sensor; }
  void set_flap_connected_sensor(binary_sensor::BinarySensor *sensor) { this->flap_connected_ = sensor; }
  void set_lock_mode_select(LockModeSelect *select) { this->lock_mode_ = select; }
  void set_active_lock_mode_sensor(text_sensor::TextSensor *sensor) { this->active_lock_mode_ = sensor; }
  void set_battery_voltage_sensor(sensor::Sensor *sensor) { this->battery_voltage_ = sensor; }
  void set_flap_signal_sensor(sensor::Sensor *sensor) { this->flap_signal_ = sensor; }
  void set_hub_signal_sensor(sensor::Sensor *sensor) { this->hub_signal_ = sensor; }
  void set_unknown_animal_event(event::Event *event) { this->unknown_animal_ = event; }
  void set_unknown_visits_sensor(sensor::Sensor *sensor) { this->unknown_visits_ = sensor; }
  void set_curfew_enabled_switch(switch_::Switch *sw) { this->curfew_enabled_ = sw; }
  void set_pairing_mode_switch(switch_::Switch *sw) { this->pairing_mode_ = sw; }
  void set_fast_polling_switch(switch_::Switch *sw) { this->fast_polling_ = sw; }
#ifdef USE_DATETIME_TIME
  void set_curfew_lock_time(CurfewTime *time) { this->curfew_lock_time_ = time; }
  void set_curfew_unlock_time(CurfewTime *time) { this->curfew_unlock_time_ = time; }
#endif

  bool provisioned() const { return this->provisioned_state_; }
  /// Stores the identity and restarts. The EUIs are hex strings, most significant byte first.
  bool provision(const std::string &hub_eui, int32_t pan_id, const std::string &key_mask, const std::string &flap_eui,
                 int32_t hub_counter);
  /// Erases the identity and restarts.
  void clear_provisioning();

  void send_lock_mode(size_t index);
  void send_tag(const Pet &pet);
  void send_remove_tag(const Pet &pet);
  void send_curfew();
  void set_curfew_enabled(bool enabled);
  void set_pairing(bool on);
  void set_fast_polling(bool on);
  void unpair();
  /// Call this for every state of the prey sensor. Only the change from off to on counts.
  void on_prey_state(bool state);
  /// Call this at every full hour. It sends the curfew again when the UTC offset changed.
  void check_utc_offset();

  /// Returns the current unix time, or 0 while the clock is not valid.
  int64_t unix_time() const;
  int64_t unix_time_min() const { return CLOCK_VALID_FROM; }

  const char *lock_mode_option(size_t index) const { return this->lock_mode_options_[index]; }

 protected:
  bool post_(const TaskItem &item);
  void handle_event_(Event &event);
  void handle_pet_event_(const Event &event);
  void on_time_sync_();
  int32_t utc_offset_() const;
  void save_counter_();
  void hold_unknown_visit_(int64_t time);
  void record_unknown_visit_();
  void on_pet_outside_(Pet *pet);
  void restart_();

  time::RealTimeClock *time_{nullptr};
  uint8_t channel_{15};
  std::array<const char *, 4> lock_mode_options_{"unlocked", "keep in", "keep out", "locked"};
  std::vector<Pet *> pets_;

  binary_sensor::BinarySensor *provisioned_{nullptr};
  binary_sensor::BinarySensor *flap_connected_{nullptr};
  LockModeSelect *lock_mode_{nullptr};
  text_sensor::TextSensor *active_lock_mode_{nullptr};
  sensor::Sensor *battery_voltage_{nullptr};
  sensor::Sensor *flap_signal_{nullptr};
  sensor::Sensor *hub_signal_{nullptr};
  event::Event *unknown_animal_{nullptr};
  sensor::Sensor *unknown_visits_{nullptr};
  ESPPreferenceObject unknown_visits_pref_;
  uint32_t unknown_visit_count_{0};
  std::optional<int64_t> unknown_pending_time_;
  std::optional<bool> prey_state_;
  bool prey_pending_{false};
  Pet *last_outside_pet_{nullptr};
  uint32_t last_outside_at_{0};
  switch_::Switch *curfew_enabled_{nullptr};
  switch_::Switch *pairing_mode_{nullptr};
  switch_::Switch *fast_polling_{nullptr};
#ifdef USE_DATETIME_TIME
  CurfewTime *curfew_lock_time_{nullptr};
  CurfewTime *curfew_unlock_time_{nullptr};
#endif

  task_util::LoopInbox<Event> events_;
  std::unique_ptr<HubTask> task_;
  bool provisioned_state_{false};
  bool time_valid_{false};
  bool curfew_dirty_{false};
  int32_t utc_offset_s_{0};
  uint16_t counter_{0};
  bool counter_dirty_{false};
  bool restarting_{false};
  bool counter_saved_{false};
  uint32_t counter_saved_at_{0};
};

using CurfewSwitch = HubSwitch<&SurenetHub::set_curfew_enabled>;
using PairingSwitch = HubSwitch<&SurenetHub::set_pairing>;
using FastPollingSwitch = HubSwitch<&SurenetHub::set_fast_polling>;

}  // namespace esphome::surenet_hub

#endif
