#ifdef USE_ZEPHYR

#include "hub_entities.h"

#include <cstring>
#include <ctime>

#include "esphome/core/log.h"
#include "hub_component.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub";

static constexpr size_t CHIP_TEXT_SIZE = 24;
static constexpr uint32_t STATS_SAVE_INTERVAL_MS = 15 * 60 * 1000;

struct ChipPreference {
  char text[CHIP_TEXT_SIZE];
};

void LockModeSelect::restore() {
  this->pref_ = make_stable_preference<size_t>("lock_mode");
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
  if (!this->parent_->send_lock_mode(index)) {
    ESP_LOGW(TAG, "The lock mode was not sent");
    return;
  }
  this->publish_state(index);
}

void PetProfileSelect::restore() {
  this->pref_ = make_stable_preference<size_t>(this->parent_->key("profile"));
  size_t index = 0;
  if (!this->pref_.load(&index) || !this->has_index(index))
    index = 0;
  this->publish_state(index);
}

void PetProfileSelect::control(size_t index) {
  if (!this->parent_->set_profile_index(index))
    return;
  this->publish_state(index);
  this->pref_.save(&index);
}

void PetChipText::restore() {
  this->pref_ = make_stable_preference<ChipPreference>(this->parent_->key("chip"));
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

void PetToggleButton::press_action() { this->parent_->toggle(); }

#ifdef USE_DATETIME_TIME
void CurfewTime::restore(const char *key, uint8_t hour, uint8_t minute) {
  this->pref_ = make_stable_preference<datetime::TimeEntityRestoreState>(key);
  datetime::TimeEntityRestoreState stored;
  if (this->pref_.load(&stored) && stored.hour < 24 && stored.minute < 60) {
    this->hour_ = stored.hour;
    this->minute_ = stored.minute;
    this->second_ = 0;
    this->publish_state();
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
  this->inside_pref_ = make_stable_preference<bool>(this->key("inside"));
  bool inside;
  if (this->inside_pref_.load(&inside))
    this->inside_->publish_state(inside);
  this->last_entry_.restore(this->key("last_entry"));
  this->last_exit_.restore(this->key("last_exit"));
  this->stats_pref_ = make_stable_preference<Stats>(this->key("stats"));
  this->stats_pref_.load(&this->stats_);
  this->trips_pref_ = make_stable_preference<uint32_t>(this->key("trips"));
  this->trips_pref_.load(&this->trip_count_);
  this->publish_stats_(this->hub_->unix_time());
}

void Pet::accrue_(int64_t now) {
  if (now == 0)
    return;
  if (this->inside_->has_state() && this->stats_.since > 0 && now > this->stats_.since) {
    const uint32_t elapsed = static_cast<uint32_t>(now - this->stats_.since);
    if (this->inside_->state)
      this->stats_.seconds_inside += elapsed;
    else
      this->stats_.seconds_outside += elapsed;
  }
  if (now > this->stats_.since)
    this->stats_.since = now;
}

void Pet::publish_stats_(int64_t now) {
  uint32_t inside = this->stats_.seconds_inside;
  uint32_t outside = this->stats_.seconds_outside;
  if (now != 0 && this->inside_->has_state() && this->stats_.since > 0 && now > this->stats_.since) {
    const uint32_t elapsed = static_cast<uint32_t>(now - this->stats_.since);
    if (this->inside_->state)
      inside += elapsed;
    else
      outside += elapsed;
  }
  this->time_inside_->publish_state(inside / 3600.0f);
  this->time_outside_->publish_state(outside / 3600.0f);
  this->entries_->publish_state(this->stats_.entries);
  this->exits_->publish_state(this->stats_.exits);
  this->trips_->publish_state(this->trip_count_);
  this->hesitations_->publish_state(this->stats_.hesitations);
  this->prey_->publish_state(this->stats_.prey);
}

void Pet::save_stats_() {
  this->stats_pref_.save(&this->stats_);
  this->stats_saved_at_ = millis();
}

void Pet::tick() {
  const int64_t now = this->hub_->unix_time();
  this->accrue_(now);
  this->publish_stats_(now);
  if (millis() - this->stats_saved_at_ >= STATS_SAVE_INTERVAL_MS)
    this->save_stats_();
}

void Pet::Movement::restore(const std::string &key) {
  this->pref = make_stable_preference<int64_t>(key);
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
      if (!this->hub_->send_remove_tag(*this)) {
        ESP_LOGW(TAG, "The tag removal of %s was not sent", this->name_);
        return;
      }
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
  const surenet::TagCode previous_tag = this->tag_;
  const bool had_tag = this->has_tag_;
  this->tag_ = surenet::encode_tag(id);
  this->has_tag_ = true;
  if (!this->hub_->send_tag(*this)) {
    this->tag_ = previous_tag;
    this->has_tag_ = had_tag;
    ESP_LOGW(TAG, "The tag of %s was not sent", this->name_);
    return;
  }
  this->chip_->show(surenet::format_tag(id));
  ESP_LOGI(TAG, "Set the tag of %s in slot %u", this->name_, this->slot_);
}

bool Pet::set_profile_index(size_t index) {
  const size_t previous = this->profile_index_;
  this->profile_index_ = index;
  if (this->has_tag_ && !this->hub_->send_tag(*this)) {
    this->profile_index_ = previous;
    ESP_LOGW(TAG, "The profile of %s was not sent", this->name_);
    return false;
  }
  return true;
}

void Pet::on_movement(bool inside, int64_t time) {
  ESP_LOGI(TAG, "%s went %s", this->name_, inside ? "in" : "out");
  int64_t now = this->hub_->unix_time();
  if (time >= this->hub_->unix_time_min())
    now = time;
  this->accrue_(now);
  const bool was_inside = this->inside_->has_state() && this->inside_->state;
  if (!inside || was_inside)
    this->count_trip_();
  this->inside_->publish_state(inside);
  this->inside_pref_.save(&inside);
  if (now == 0)
    this->stats_.since = 0;
  if (inside)
    this->stats_.entries++;
  else
    this->stats_.exits++;
  this->publish_stats_(now);
  this->save_stats_();
  Movement &movement = inside ? this->last_entry_ : this->last_exit_;
  movement.show(time);
  movement.pref.save(&time);
}

void Pet::count_trip_() {
  this->trip_count_++;
  this->trips_->publish_state(this->trip_count_);
  this->trips_pref_.save(&this->trip_count_);
}

void Pet::on_hesitation() {
  ESP_LOGI(TAG, "%s looked through the flap", this->name_);
  this->stats_.hesitations++;
  this->hesitations_->publish_state(this->stats_.hesitations);
  this->save_stats_();
}

void Pet::on_prey() {
  ESP_LOGI(TAG, "%s brought prey", this->name_);
  this->stats_.prey++;
  this->prey_->publish_state(this->stats_.prey);
  this->save_stats_();
}

void Pet::toggle() {
  const bool inside = this->inside_->has_state() ? !this->inside_->state : true;
  ESP_LOGI(TAG, "%s is now %s", this->name_, inside ? "inside" : "outside");
  const int64_t now = this->hub_->unix_time();
  this->accrue_(now);
  if (!inside && this->inside_->has_state())
    this->count_trip_();
  this->inside_->publish_state(inside);
  this->inside_pref_.save(&inside);
  if (now == 0)
    this->stats_.since = 0;
  this->publish_stats_(now);
  this->save_stats_();
}

}  // namespace esphome::surenet_hub

#endif
