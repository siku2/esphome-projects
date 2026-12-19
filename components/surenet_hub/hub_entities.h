#pragma once

#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include <optional>
#include <string>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/datetime/time_entity.h"
#include "esphome/components/select/select.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text/text.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "flap_codec.h"

namespace esphome::surenet_hub {

class SurenetHub;
class Pet;

/// Preferences keyed by a fixed name, so that renaming an entity keeps its value.
template<typename T> ESPPreferenceObject make_stable_preference(const std::string &key) {
  return global_preferences->make_preference<T>(fnv1_hash("surenet_hub." + key));
}

class LockModeSelect : public select::Select, public Parented<SurenetHub> {
 public:
  void restore();
  /// Shows the mode that the flap reports.
  void show(size_t index);
  /// Goes back to the last mode that the flap reported.
  void revert();

 protected:
  void control(size_t index) override;
  ESPPreferenceObject pref_;
  std::optional<size_t> confirmed_;
};

class PetProfileSelect : public select::Select, public Parented<Pet> {
 public:
  void restore();

 protected:
  void control(size_t index) override;
  ESPPreferenceObject pref_;
};

class PetChipText : public text::Text, public Parented<Pet> {
 public:
  void restore();
  void show(const std::string &value);

 protected:
  void control(const std::string &value) override;
  ESPPreferenceObject pref_;
};

class UnpairButton : public button::Button, public Parented<SurenetHub> {
 protected:
  void press_action() override;
};

class PetToggleButton : public button::Button, public Parented<Pet> {
 protected:
  void press_action() override;
};

template<void (SurenetHub::*Handler)(bool)> class HubSwitch : public switch_::Switch, public Parented<SurenetHub> {
 protected:
  void write_state(bool state) override { (this->parent_->*Handler)(state); }
};

#ifdef USE_DATETIME_TIME
class CurfewTime : public datetime::TimeEntity, public Parented<SurenetHub> {
 public:
  void restore(const char *key, uint8_t hour, uint8_t minute);

 protected:
  void control(const datetime::TimeCall &call) override;
  ESPPreferenceObject pref_;
};
#endif

/// One pet with its entities and chip number.
class Pet {
 public:
  void set_hub(SurenetHub *hub) { this->hub_ = hub; }
  void set_name(const char *name) { this->name_ = name; }
  void set_slot(uint8_t slot) { this->slot_ = slot; }
  void set_chip(PetChipText *chip) { this->chip_ = chip; }
  void set_profile(PetProfileSelect *profile) { this->profile_ = profile; }
  void set_inside(binary_sensor::BinarySensor *inside) { this->inside_ = inside; }
  void set_last_entry(text_sensor::TextSensor *sensor) { this->last_entry_.sensor = sensor; }
  void set_last_exit(text_sensor::TextSensor *sensor) { this->last_exit_.sensor = sensor; }
  void set_time_inside(sensor::Sensor *sensor) { this->time_inside_ = sensor; }
  void set_time_outside(sensor::Sensor *sensor) { this->time_outside_ = sensor; }
  void set_entries(sensor::Sensor *sensor) { this->entries_ = sensor; }
  void set_exits(sensor::Sensor *sensor) { this->exits_ = sensor; }
  void set_trips(sensor::Sensor *sensor) { this->trips_ = sensor; }
  void set_hesitations(sensor::Sensor *sensor) { this->hesitations_ = sensor; }
  void set_prey(sensor::Sensor *sensor) { this->prey_ = sensor; }

  const char *name() const { return this->name_; }
  std::string key(const char *what) const { return "pet" + std::to_string(this->slot_) + "." + what; }
  uint8_t slot() const { return this->slot_; }
  bool has_tag() const { return this->has_tag_; }
  const surenet::TagCode &tag() const { return this->tag_; }
  uint8_t profile_byte() const;

  void setup();
  void set_chip_text(const std::string &text);
  void set_profile_index(size_t index);
  void on_movement(bool inside, int64_t time);
  void on_hesitation();
  void on_prey();
  void toggle();
  /// Publishes the time sensors and saves the counters now and then.
  void tick();

 protected:
  SurenetHub *hub_{nullptr};
  const char *name_{""};
  uint8_t slot_{0};
  PetChipText *chip_{nullptr};
  PetProfileSelect *profile_{nullptr};
  binary_sensor::BinarySensor *inside_{nullptr};
  struct Movement {
    text_sensor::TextSensor *sensor{nullptr};
    ESPPreferenceObject pref;
    void restore(const std::string &key);
    void show(int64_t time);
  };
  Movement last_entry_;
  Movement last_exit_;
  struct Stats {
    int64_t since;
    uint32_t seconds_inside;
    uint32_t seconds_outside;
    uint32_t entries;
    uint32_t exits;
    uint32_t hesitations;
    uint32_t prey;
  };
  void accrue_(int64_t now);
  void publish_stats_(int64_t now);
  void save_stats_();
  sensor::Sensor *time_inside_{nullptr};
  sensor::Sensor *time_outside_{nullptr};
  sensor::Sensor *entries_{nullptr};
  sensor::Sensor *exits_{nullptr};
  sensor::Sensor *trips_{nullptr};
  sensor::Sensor *hesitations_{nullptr};
  sensor::Sensor *prey_{nullptr};
  ESPPreferenceObject stats_pref_;
  Stats stats_{};
  uint32_t stats_saved_at_{0};
  void count_trip_();
  ESPPreferenceObject trips_pref_;
  uint32_t trip_count_{0};
  ESPPreferenceObject inside_pref_;
  surenet::TagCode tag_{};
  bool has_tag_{false};
  size_t profile_index_{0};
};

}  // namespace esphome::surenet_hub

#endif
