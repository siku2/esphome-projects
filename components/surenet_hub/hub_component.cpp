#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include "hub_component.h"

#include <algorithm>
#include <ctime>

#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"
#include "hub_storage.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub";

static constexpr size_t EVENT_QUEUE_LENGTH = 64;
static constexpr uint32_t COUNTER_SAVE_INTERVAL_MS = 60000;
static constexpr uint32_t STATS_PUBLISH_INTERVAL_MS = 60000;
static constexpr uint32_t PREY_WINDOW_MS = 60000;
// The flap often reports a garbled tag outside just before a known pet's tag is read.
static constexpr int64_t UNKNOWN_FOLLOW_S = 10;
static constexpr uint32_t UNKNOWN_HOLD_MS = 30000;
static constexpr uint32_t RESTART_DELAY_MS = 1000;
// The counter is saved at most once per interval, so a power loss can lose up to this many values.
static constexpr uint16_t COUNTER_RESTORE_MARGIN = 64;
static constexpr uint32_t FAST_POLL_MS = 500;
static constexpr uint32_t SLOW_POLL_MS = 5000;
static constexpr uint32_t MINUTES_PER_DAY = 24 * 60;
static constexpr uint8_t LOCK_MODE_BYTES[] = {
    static_cast<uint8_t>(surenet::LockMode::UNLOCKED),
    static_cast<uint8_t>(surenet::LockMode::KEEP_IN),
    static_cast<uint8_t>(surenet::LockMode::KEEP_OUT),
    static_cast<uint8_t>(surenet::LockMode::LOCKED),
};

static bool lock_mode_index(uint8_t mode, size_t &index) {
  for (size_t i = 0; i < sizeof(LOCK_MODE_BYTES); i++) {
    if (LOCK_MODE_BYTES[i] == mode) {
      index = i;
      return true;
    }
  }
  return false;
}

SurenetHub::SurenetHub() : events_(this, EVENT_QUEUE_LENGTH) {}

void SurenetHub::setup() {
  StoredProvisioning stored;
  this->provisioned_state_ = load_provisioning(stored);
  if (this->provisioned_ != nullptr)
    this->provisioned_->publish_state(this->provisioned_state_);

  if (this->lock_mode_ != nullptr)
    this->lock_mode_->restore();
  for (Pet *pet : this->pets_)
    pet->setup();
  if (this->unknown_visits_ != nullptr) {
    this->unknown_visits_pref_ = make_stable_preference<uint32_t>("unknown_visits");
    this->unknown_visits_pref_.load(&this->unknown_visit_count_);
    this->unknown_visits_->publish_state(this->unknown_visit_count_);
  }
  this->set_interval(STATS_PUBLISH_INTERVAL_MS, [this]() {
    for (Pet *pet : this->pets_)
      pet->tick();
  });
  if (this->curfew_enabled_ != nullptr)
    this->curfew_enabled_->publish_state(this->curfew_enabled_->get_initial_state_with_restore_mode().value_or(false));
  if (this->pairing_mode_ != nullptr)
    this->pairing_mode_->publish_state(false);
  if (this->fast_polling_ != nullptr)
    this->fast_polling_->publish_state(false);
  if (this->flap_connected_ != nullptr)
    this->flap_connected_->publish_state(false);
#ifdef USE_DATETIME_TIME
  if (this->curfew_lock_time_ != nullptr)
    this->curfew_lock_time_->restore("curfew_lock", 22, 0);
  if (this->curfew_unlock_time_ != nullptr)
    this->curfew_unlock_time_->restore("curfew_unlock", 6, 0);
#endif

  this->disable_loop();
  if (!this->provisioned_state_) {
    ESP_LOGW(TAG, "Not provisioned, the radio stays off");
    return;
  }

  HubSettings settings;
  settings.hub = stored.hub;
  settings.flap_eui = stored.flap_eui;
  settings.hub_counter = stored.hub_counter + COUNTER_RESTORE_MARGIN;
  settings.channel = this->channel_;
  settings.devices = std::move(stored.devices);
  this->counter_ = settings.hub_counter;
  store_counter(this->counter_);
  this->counter_saved_ = true;
  this->counter_saved_at_ = millis();
  this->task_ = std::make_unique<HubTask>(settings, this->events_);
  if (!this->task_->start()) {
    ESP_LOGE(TAG, "Failed to start the hub task");
    this->task_.reset();
    this->mark_failed();
    return;
  }
#ifdef USE_ESP32
  wifi::global_wifi_component->add_connect_state_listener(this);
#endif
  this->time_->add_on_time_sync_callback([this]() { this->on_time_sync_(); });
  if (this->time_->now().is_valid())
    this->on_time_sync_();
#ifdef USE_ESP32
  ESP_LOGI(TAG, "Provisioned, the radio starts on channel %u once Wi-Fi is connected", this->channel_);
#else
  TaskItem radio;
  radio.kind = ItemKind::RADIO;
  radio.value = 1;
  this->post_(radio);
  ESP_LOGI(TAG, "Provisioned, the radio starts on channel %u", this->channel_);
#endif
}

void SurenetHub::loop() {
  this->events_.drain([this](Event event) { this->handle_event_(event); });
  this->disable_loop();
}

void SurenetHub::dump_config() {
  ESP_LOGCONFIG(TAG,
                "SureNet Hub:\n"
                "  Provisioned: %s\n"
                "  Channel: %u\n"
                "  Pets: %u\n"
                "  Radio: %s",
                YESNO(this->provisioned_state_), this->channel_, static_cast<unsigned>(this->pets_.size()),
                ONOFF(this->task_ != nullptr && this->task_->radio().running()));
  LOG_BINARY_SENSOR("  ", "Provisioned", this->provisioned_);
  LOG_BINARY_SENSOR("  ", "Flap Connected", this->flap_connected_);
  LOG_SENSOR("  ", "Battery Voltage", this->battery_voltage_);
  LOG_SENSOR("  ", "Flap Signal", this->flap_signal_);
  LOG_SENSOR("  ", "Hub Signal", this->hub_signal_);
}

void SurenetHub::on_shutdown() {
  if (!this->restarting_ && this->counter_dirty_ && store_counter(this->counter_))
    this->counter_dirty_ = false;
#ifdef USE_ESP32
  // A soft reset with 802.15.4 still on leaves Wi-Fi unable to scan until the next power cycle.
  if (this->task_ != nullptr && this->task_->radio().running()) {
    TaskItem item;
    item.kind = ItemKind::RADIO;
    this->post_(item);
    for (int i = 0; i < 20 && this->task_->radio().running(); i++)
      delay(5);
  }
#endif
}

bool SurenetHub::provision(const std::string &hub_eui, int32_t pan_id, const std::string &key_mask,
                           const std::string &flap_eui, int32_t hub_counter) {
  StoredProvisioning stored;
  if (!parse_hex_bytes(hub_eui, stored.hub.eui.data(), stored.hub.eui.size()) ||
      !parse_hex_bytes(flap_eui, stored.flap_eui.data(), stored.flap_eui.size())) {
    ESP_LOGE(TAG, "An EUI is not 16 hex characters");
    return false;
  }
  if (!parse_hex_bytes(key_mask, stored.hub.key_mask.data(), stored.hub.key_mask.size())) {
    ESP_LOGE(TAG, "The key mask is not 32 hex characters");
    return false;
  }
  if (pan_id < 0 || pan_id > 0xfffe || hub_counter < 0 || hub_counter > 0xffff) {
    ESP_LOGE(TAG, "The PAN id or the counter is out of range");
    return false;
  }
  // The EUIs arrive most significant byte first. The radio uses the reverse order.
  std::reverse(stored.hub.eui.begin(), stored.hub.eui.end());
  std::reverse(stored.flap_eui.begin(), stored.flap_eui.end());
  stored.hub.pan_id = static_cast<uint16_t>(pan_id);
  stored.hub_counter = static_cast<uint16_t>(hub_counter);
  if (!store_provisioning(stored))
    return false;
  this->restarting_ = true;
  this->counter_dirty_ = false;
  ESP_LOGI(TAG, "Provisioning stored, restarting");
  this->restart_();
  return true;
}

void SurenetHub::clear_provisioning() {
  if (!surenet_hub::clear_provisioning())
    return;
  this->restarting_ = true;
  this->counter_dirty_ = false;
  ESP_LOGI(TAG, "Provisioning cleared, restarting");
  this->restart_();
}

void SurenetHub::restart_() {
  global_preferences->sync();
  this->set_timeout(RESTART_DELAY_MS, []() { App.safe_reboot(); });
}

#ifdef USE_ESP32
void SurenetHub::on_wifi_connect_state(StringRef ssid, std::span<const uint8_t, 6> bssid) {
  TaskItem item;
  item.kind = ItemKind::RADIO;
  item.value = ssid.empty() ? 0 : 1;
  this->post_(item);
}
#endif

bool SurenetHub::post_(const TaskItem &item) {
  if (this->task_ == nullptr)
    return false;
  if (!this->task_->post(item)) {
    ESP_LOGW(TAG, "The command queue is full");
    return false;
  }
  return true;
}

void SurenetHub::send_lock_mode(size_t index) {
  if (index >= sizeof(LOCK_MODE_BYTES))
    return;
  TaskItem item;
  item.kind = ItemKind::LOCK_MODE;
  item.value = LOCK_MODE_BYTES[index];
  this->post_(item);
}

void SurenetHub::send_tag(const Pet &pet) {
  TaskItem item;
  item.kind = ItemKind::SET_TAG;
  item.slot = pet.slot();
  item.value = pet.profile_byte();
  item.tag = pet.tag();
  this->post_(item);
}

void SurenetHub::send_remove_tag(const Pet &pet) {
  TaskItem item;
  item.kind = ItemKind::REMOVE_TAG;
  item.slot = pet.slot();
  item.value = pet.profile_byte();
  item.tag = pet.tag();
  this->post_(item);
}

void SurenetHub::send_curfew() {
#ifdef USE_DATETIME_TIME
  if (this->curfew_lock_time_ == nullptr || this->curfew_unlock_time_ == nullptr || this->task_ == nullptr)
    return;
  if (!this->time_valid_) {
    this->curfew_dirty_ = true;
    return;
  }
  const int32_t offset_minutes = this->utc_offset_() / 60;
  auto to_utc = [offset_minutes](uint8_t hour, uint8_t minute, uint8_t &utc_hour, uint8_t &utc_minute) {
    int32_t minutes = (hour * 60 + minute - offset_minutes) % static_cast<int32_t>(MINUTES_PER_DAY);
    if (minutes < 0)
      minutes += MINUTES_PER_DAY;
    utc_hour = minutes / 60;
    utc_minute = minutes % 60;
  };
  TaskItem item;
  item.kind = ItemKind::CURFEW;
  to_utc(this->curfew_lock_time_->hour, this->curfew_lock_time_->minute, item.curfew.lock_hour,
         item.curfew.lock_minute);
  to_utc(this->curfew_unlock_time_->hour, this->curfew_unlock_time_->minute, item.curfew.unlock_hour,
         item.curfew.unlock_minute);
  item.curfew.enabled = this->curfew_enabled_ != nullptr && this->curfew_enabled_->state;
  ESP_LOGI(TAG, "Sending the curfew, %s", item.curfew.enabled ? "on" : "off");
  this->post_(item);
#endif
}

void SurenetHub::set_curfew_enabled(bool enabled) {
  this->curfew_enabled_->publish_state(enabled);
  this->send_curfew();
}

void SurenetHub::set_pairing(bool on) {
  TaskItem item;
  item.kind = ItemKind::PAIRING;
  item.value = on;
  if (this->post_(item))
    this->pairing_mode_->publish_state(on);
}

void SurenetHub::set_fast_polling(bool on) {
  TaskItem item;
  item.kind = ItemKind::POLL_INTERVAL;
  item.number = on ? FAST_POLL_MS : SLOW_POLL_MS;
  if (this->post_(item))
    this->fast_polling_->publish_state(on);
}

void SurenetHub::unpair() {
  TaskItem item;
  item.kind = ItemKind::UNPAIR;
  this->post_(item);
}

int32_t SurenetHub::utc_offset_() const {
  ESPTime local = this->time_->now();
  const time_t now = local.timestamp;
  local.recalc_timestamp_utc();
  return static_cast<int32_t>(local.timestamp - now);
}

void SurenetHub::on_time_sync_() {
  if (!this->time_valid_) {
    this->time_valid_ = true;
    this->utc_offset_s_ = this->utc_offset_();
    TaskItem item;
    item.kind = ItemKind::TIME_VALID;
    this->post_(item);
  }
  if (this->curfew_dirty_) {
    this->curfew_dirty_ = false;
    this->send_curfew();
  }
}

void SurenetHub::check_utc_offset() {
  if (!this->time_valid_)
    return;
  const int32_t offset = this->utc_offset_();
  if (offset == this->utc_offset_s_)
    return;
  ESP_LOGI(TAG, "The UTC offset changed from %d to %d s", static_cast<int>(this->utc_offset_s_),
           static_cast<int>(offset));
  this->utc_offset_s_ = offset;
  if (this->curfew_enabled_ != nullptr && this->curfew_enabled_->state)
    this->send_curfew();
}

void SurenetHub::save_counter_() {
  if (this->restarting_)
    return;
  const uint32_t now = millis();
  const uint32_t elapsed = now - this->counter_saved_at_;
  if (this->counter_saved_ && elapsed < COUNTER_SAVE_INTERVAL_MS) {
    this->set_timeout("save_counter", COUNTER_SAVE_INTERVAL_MS - elapsed, [this]() { this->save_counter_(); });
    return;
  }
  this->counter_saved_ = true;
  this->counter_saved_at_ = now;
  if (store_counter(this->counter_))
    this->counter_dirty_ = false;
}

void SurenetHub::handle_event_(Event &event) {
  switch (event.kind) {
    case EventKind::ONLINE:
      if (this->flap_connected_ != nullptr)
        this->flap_connected_->publish_state(event.flag);
      break;
    case EventKind::AWAKE:
      if (this->battery_voltage_ != nullptr)
        this->battery_voltage_->publish_state(event.number / 1000.0f);
      if (this->flap_signal_ != nullptr)
        this->flap_signal_->publish_state(event.device_rssi);
      if (this->hub_signal_ != nullptr)
        this->hub_signal_->publish_state(event.rssi);
      break;
    case EventKind::BATTERY:
      if (this->battery_voltage_ != nullptr)
        this->battery_voltage_->publish_state(event.number / 1000.0f);
      break;
    case EventKind::PET_EVENT:
      this->handle_pet_event_(event);
      break;
    case EventKind::LOCK_STATUS: {
      size_t index;
      if (this->lock_mode_ != nullptr && lock_mode_index(event.set_mode, index))
        this->lock_mode_->show(index);
      if (this->active_lock_mode_ != nullptr) {
        // The active mode is the curfew mode, unlocked while no curfew runs.
        const uint8_t effective = event.active_mode == static_cast<uint8_t>(surenet::LockMode::UNLOCKED)
                                      ? event.set_mode
                                      : event.active_mode;
        if (lock_mode_index(effective, index))
          this->active_lock_mode_->publish_state(this->lock_mode_options_[index]);
        else {
          char unknown[8];
          snprintf(unknown, sizeof(unknown), "0x%02x", effective);
          this->active_lock_mode_->publish_state(unknown);
        }
      }
      break;
    }
    case EventKind::POLL_INTERVAL:
      if (this->fast_polling_ != nullptr)
        this->fast_polling_->publish_state(event.number < SLOW_POLL_MS);
      break;
    case EventKind::PAIRING:
      if (this->pairing_mode_ != nullptr)
        this->pairing_mode_->publish_state(event.flag);
      break;
    case EventKind::DEVICES:
      if (!this->restarting_)
        store_devices(event.blob);
      break;
    case EventKind::LOCK_MODE_FAILED:
      if (this->lock_mode_ != nullptr)
        this->lock_mode_->revert();
      break;
    case EventKind::FLAP_EUI: {
      surenet::Eui64 flap_eui;
      std::copy_n(event.blob.begin(), flap_eui.size(), flap_eui.begin());
      if (!this->restarting_)
        store_flap_eui(flap_eui);
      break;
    }
    case EventKind::COUNTER:
      if (this->restarting_)
        break;
      this->counter_ = static_cast<uint16_t>(event.number);
      this->counter_dirty_ = true;
      this->save_counter_();
      break;
  }
}

void SurenetHub::handle_pet_event_(const Event &event) {
  Pet *match = nullptr;
  for (Pet *pet : this->pets_) {
    if (pet->has_tag() && pet->tag() == event.tag) {
      match = pet;
      break;
    }
  }
  if (event.side == 1 && match != nullptr) {
    this->on_pet_outside_(match);
    if (this->unknown_pending_time_.has_value() && event.time - *this->unknown_pending_time_ <= UNKNOWN_FOLLOW_S) {
      this->unknown_pending_time_.reset();
      this->cancel_timeout("unknown_visit");
    }
  }
  if (event.action <= 1 && match != nullptr)
    match->on_movement(event.action == 1, event.time);
  else if (event.action == 2 && event.side == 0 && match != nullptr)
    match->on_hesitation();
  else if (event.action == 2 && event.side == 1 && match == nullptr)
    this->hold_unknown_visit_(event.time);
}

void SurenetHub::hold_unknown_visit_(int64_t time) {
  if (this->unknown_pending_time_.has_value())
    this->record_unknown_visit_();
  this->unknown_pending_time_ = time;
  this->set_timeout("unknown_visit", UNKNOWN_HOLD_MS, [this]() {
    this->unknown_pending_time_.reset();
    this->record_unknown_visit_();
  });
}

void SurenetHub::on_pet_outside_(Pet *pet) {
  this->last_outside_pet_ = pet;
  this->last_outside_at_ = millis();
  if (this->prey_pending_) {
    this->prey_pending_ = false;
    this->cancel_timeout("prey_pending");
    pet->on_prey();
  }
}

void SurenetHub::on_prey_state(bool state) {
  const bool edge = this->prey_state_.has_value() && !*this->prey_state_ && state;
  this->prey_state_ = state;
  if (!edge)
    return;
  if (this->last_outside_pet_ != nullptr && millis() - this->last_outside_at_ <= PREY_WINDOW_MS) {
    this->last_outside_pet_->on_prey();
    return;
  }
  this->prey_pending_ = true;
  this->set_timeout("prey_pending", PREY_WINDOW_MS, [this]() {
    this->prey_pending_ = false;
    ESP_LOGW(TAG, "Prey without a cat at the flap");
  });
}

void SurenetHub::record_unknown_visit_() {
  if (this->unknown_animal_ != nullptr)
    this->unknown_animal_->trigger("detected");
  if (this->unknown_visits_ != nullptr) {
    this->unknown_visit_count_++;
    this->unknown_visits_->publish_state(this->unknown_visit_count_);
    this->unknown_visits_pref_.save(&this->unknown_visit_count_);
  }
}

int64_t SurenetHub::unix_time() const {
  const ESPTime now = this->time_->now();
  return now.is_valid() && now.timestamp >= CLOCK_VALID_FROM ? static_cast<int64_t>(now.timestamp) : 0;
}

}  // namespace esphome::surenet_hub

#endif
