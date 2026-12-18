#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include "hub_entities.h"

#include <cstring>
#include <ctime>

#include "esphome/core/log.h"
#include "hub_component.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub";

static constexpr size_t CHIP_TEXT_SIZE = 24;

struct ChipPreference {
  char text[CHIP_TEXT_SIZE];
};

void LockModeSelect::restore() {
  this->pref_ = this->make_entity_preference<size_t>();
  size_t index;
  if (this->pref_.load(&index) && this->has_index(index)) {
    this->confirmed_ = index;
    this->publish_state(index);
  }
}

void LockModeSelect::show(size_t index) {
  if (this->confirmed_ != index) {
    this->confirmed_ = index;
    this->pref_.save(&index);
  }
  if (this->active_index() != index)
    this->publish_state(index);
}

void LockModeSelect::revert() {
  if (this->confirmed_.has_value() && this->active_index() != *this->confirmed_)
    this->publish_state(*this->confirmed_);
}

void LockModeSelect::control(size_t index) {
  this->publish_state(index);
  this->parent_->send_lock_mode(index);
}

void PetProfileSelect::restore() {
  this->pref_ = this->make_entity_preference<size_t>();
  size_t index = 0;
  if (!this->pref_.load(&index) || !this->has_index(index))
    index = 0;
  this->publish_state(index);
}

void PetProfileSelect::control(size_t index) {
  this->publish_state(index);
  this->pref_.save(&index);
  this->parent_->set_profile_index(index);
}

void PetChipText::restore() {
  this->pref_ = this->make_entity_preference<ChipPreference>();
  ChipPreference stored;
  if (this->pref_.load(&stored) && stored.text[CHIP_TEXT_SIZE - 1] == '\0')
    this->publish_state(stored.text);
}

void PetChipText::show(const std::string &value) {
  this->publish_state(value);
  ChipPreference stored{};
  strncpy(stored.text, value.c_str(), CHIP_TEXT_SIZE - 1);
  this->pref_.save(&stored);
}

void PetChipText::control(const std::string &value) { this->parent_->set_chip_text(value); }

void UnpairButton::press_action() { this->parent_->unpair(); }

#ifdef USE_DATETIME_TIME
void CurfewTime::restore(uint8_t hour, uint8_t minute) {
  this->pref_ = this->make_entity_preference<datetime::TimeEntityRestoreState>();
  datetime::TimeEntityRestoreState stored;
  if (this->pref_.load(&stored)) {
    stored.apply(this);
    return;
  }
  this->hour_ = hour;
  this->minute_ = minute;
  this->second_ = 0;
  this->publish_state();
}

void CurfewTime::control(const datetime::TimeCall &call) {
  if (call.get_hour().has_value())
    this->hour_ = *call.get_hour();
  if (call.get_minute().has_value())
    this->minute_ = *call.get_minute();
  this->second_ = 0;
  this->publish_state();
  datetime::TimeEntityRestoreState stored = {this->hour_, this->minute_, this->second_};
  this->pref_.save(&stored);
  this->parent_->send_curfew();
}
#endif

uint8_t Pet::profile_byte() const {
  return this->profile_index_ == 1 ? surenet::PROFILE_INDOOR_ONLY : surenet::PROFILE_NORMAL;
}

void Pet::setup() {
  this->profile_->restore();
  this->profile_index_ = this->profile_->active_index().value_or(0);
  this->chip_->restore();
  surenet::TagId id;
  if (!this->chip_->state.empty() && surenet::parse_tag_text(this->chip_->state, id)) {
    this->tag_ = surenet::encode_tag(id);
    this->has_tag_ = true;
  }
  this->inside_pref_ = this->inside_->make_entity_preference<bool>();
  bool inside;
  if (this->inside_pref_.load(&inside))
    this->inside_->publish_state(inside);
  this->last_entry_.restore();
  this->last_exit_.restore();
}

void Pet::Movement::restore() {
  this->pref = this->sensor->make_entity_preference<int64_t>();
  int64_t time;
  if (this->pref.load(&time))
    this->show(time);
}

void Pet::Movement::show(int64_t time) {
  const time_t seconds = static_cast<time_t>(time);
  struct tm utc;
  gmtime_r(&seconds, &utc);
  char text[sizeof("2000-01-01T00:00:00+00:00")];
  strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%S+00:00", &utc);
  this->sensor->publish_state(text);
}

void Pet::set_chip_text(const std::string &text) {
  if (text.empty()) {
    if (this->has_tag_) {
      this->hub_->send_remove_tag(*this);
      this->has_tag_ = false;
      ESP_LOGI(TAG, "Removed the tag of %s", this->name_);
    }
    this->chip_->show("");
    return;
  }
  surenet::TagId id;
  if (!surenet::parse_tag_text(text, id)) {
    ESP_LOGW(TAG, "The chip number of %s is not valid", this->name_);
    return;
  }
  this->tag_ = surenet::encode_tag(id);
  this->has_tag_ = true;
  this->hub_->send_tag(*this);
  this->chip_->show(surenet::format_tag(id));
  ESP_LOGI(TAG, "Set the tag of %s in slot %u", this->name_, this->slot_);
}

void Pet::set_profile_index(size_t index) {
  this->profile_index_ = index;
  if (this->has_tag_)
    this->hub_->send_tag(*this);
}

void Pet::on_movement(bool inside, int64_t time) {
  ESP_LOGI(TAG, "%s went %s", this->name_, inside ? "in" : "out");
  this->inside_->publish_state(inside);
  this->inside_pref_.save(&inside);
  Movement &movement = inside ? this->last_entry_ : this->last_exit_;
  movement.show(time);
  movement.pref.save(&time);
}

}  // namespace esphome::surenet_hub

#endif
