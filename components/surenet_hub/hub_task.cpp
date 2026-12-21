#ifdef USE_ZEPHYR

#include "hub_task.h"

#include <algorithm>
#include <ctime>

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "hub_records.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub";

static constexpr int64_t MIN_VALID_TIME = 1735689600;  // 2025-01-01
static constexpr uint8_t AWAKE_NEEDS_KEY = 3;
static constexpr uint8_t FLAP_PRODUCT_TYPE = 6;
static constexpr uint64_t RADIO_RETRY_US = 5000000;

static int64_t unix_now() { return static_cast<int64_t>(::time(nullptr)); }
static bool time_valid() { return unix_now() >= MIN_VALID_TIME; }

static void log_record(const char *direction, const surenet::Record &record) {
  char hex[2 * 48 + 1];
  ESP_LOGD(TAG, "%s record %02x, counter %u, time %+lld s: %s", direction, record.kind, record.counter,
           static_cast<long long>(surenet::unpack_time(record.time) - unix_now()),
           format_hex_to(hex, record.data.data(), std::min<size_t>(record.data.size(), 48)));
}

HubTask::HubTask(const HubSettings &settings, task_util::LoopInbox<Event> &events)
    : settings_(settings),
      events_(events),
      hub_(settings.hub, *this, *this, *this),
      flap_(
          [this](uint16_t cmd, std::vector<uint8_t> body) {
            surenet::Record record;
            if (surenet::decode_record(body.data(), body.size(), record))
              log_record("TX", record);
            return this->hub_.queue_app_message(this->settings_.flap_eui, cmd, body);
          },
          []() { return unix_now(); }, this) {
  this->flap_.set_hub_counter(settings.hub_counter);
  this->reported_counter_ = settings.hub_counter;
  this->hub_.restore_devices(settings.devices);
  for (const surenet::KnownDevice &device : settings.devices) {
    if (device.product_type == FLAP_PRODUCT_TYPE && device.mac != settings.flap_eui)
      this->adopt_flap_(device.mac);
  }
  if (has_flap(this->settings_.flap_eui) && !this->hub_.is_known(this->settings_.flap_eui))
    this->hub_.add_device(this->settings_.flap_eui, FLAP_PRODUCT_TYPE);
}

bool HubTask::start() {
  if (!this->queue_.init())
    return false;
  return start_thread(&HubTask::task_entry_, this);
}

bool HubTask::post(const TaskItem &item) { return this->queue_.send(item); }

void HubTask::task_entry_(void *arg) { static_cast<HubTask *>(arg)->run_(); }

void HubTask::run_() {
  TaskItem item;
  while (true) {
    if (this->queue_.receive(item, this->wait_ms_()))
      this->handle_(item);
    this->run_due_work_();
  }
}

int64_t HubTask::wait_ms_() {
  int64_t wait_ms = -1;
  const uint64_t deadline = this->hub_.next_deadline();
  if (deadline != UINT64_MAX) {
    const uint64_t now = monotonic_us();
    wait_ms = deadline > now ? static_cast<int64_t>((deadline - now + 999) / 1000) : 0;
  }
  const auto flap_deadline = this->flap_.next_deadline();
  if (flap_deadline && time_valid()) {
    const int64_t flap_ms = std::max<int64_t>(*flap_deadline - unix_now(), 0) * 1000;
    wait_ms = wait_ms < 0 ? flap_ms : std::min(wait_ms, flap_ms);
  }
  if (this->radio_wanted_ && !this->radio_.running()) {
    const uint64_t now = monotonic_us();
    const int64_t retry_ms = this->radio_retry_at_us_ > now ? (this->radio_retry_at_us_ - now + 999) / 1000 : 0;
    wait_ms = wait_ms < 0 ? retry_ms : std::min(wait_ms, retry_ms);
  }
  if (wait_ms < 0)
    return -1;
  return std::max<int64_t>(wait_ms, 1);
}

void HubTask::run_due_work_() {
  if (this->radio_wanted_ && !this->radio_.running() && monotonic_us() >= this->radio_retry_at_us_)
    this->start_radio_();
  const uint64_t now = std::max(monotonic_us(), this->last_now_us_);
  if (now >= this->hub_.next_deadline()) {
    this->last_now_us_ = now;
    this->hub_.poll(now);
  }
  const auto flap_deadline = this->flap_.next_deadline();
  if (flap_deadline && time_valid() && unix_now() >= *flap_deadline)
    this->flap_.poll();

  const uint16_t counter = this->flap_.hub_counter();
  if (counter != this->reported_counter_) {
    this->reported_counter_ = counter;
    Event event;
    event.kind = EventKind::COUNTER;
    event.number = counter;
    this->post_event_(std::move(event));
  }
}

void HubTask::handle_(const TaskItem &item) {
  switch (item.kind) {
    case ItemKind::FRAME: {
      char hex[49];
      ESP_LOGD(TAG, "RX %u bytes, rssi %d, lqi %u: %s", item.length, item.rssi, item.lqi,
               format_hex_to(hex, item.data, std::min<size_t>(item.length, 24)));
      this->last_now_us_ = std::max(item.timestamp_us, this->last_now_us_);
      this->hub_.receive(this->last_now_us_, item.data, item.length, item.rssi, item.lqi);
      break;
    }
    case ItemKind::PAIRING:
      this->last_now_us_ = std::max(monotonic_us(), this->last_now_us_);
      this->hub_.set_pairing(item.value != 0, this->last_now_us_);
      break;
    case ItemKind::UNPAIR:
      this->last_now_us_ = std::max(monotonic_us(), this->last_now_us_);
      if (!has_flap(this->settings_.flap_eui)) {
        ESP_LOGW(TAG, "No flap is paired");
        break;
      }
      ESP_LOGI(TAG, "Unpairing the flap at its next awake report");
      this->hub_.unpair_device(this->settings_.flap_eui, this->last_now_us_);
      break;
    case ItemKind::RADIO:
      this->radio_wanted_ = item.value != 0;
      if (!this->radio_wanted_) {
        this->radio_.stop();
        ESP_LOGI(TAG, "Radio off");
      } else {
        this->start_radio_();
      }
      break;
    case ItemKind::TIME_VALID: {
      std::vector<TaskItem> deferred;
      deferred.swap(this->deferred_);
      for (const TaskItem &queued : deferred)
        this->run_flap_command_(queued);
      if (this->connect_pending_)
        this->send_connected_();
      break;
    }
    default:
      if (time_valid())
        this->run_flap_command_(item);
      else
        this->deferred_.push_back(item);
      break;
  }
}

void HubTask::start_radio_() {
  if (this->radio_.start(this->queue_.handle(), this->settings_.hub.eui, this->settings_.hub.pan_id,
                         this->settings_.channel)) {
    ESP_LOGI(TAG, "Radio on, channel %u", this->settings_.channel);
    return;
  }
  ESP_LOGE(TAG, "Radio start failed, retrying in %u s", static_cast<unsigned>(RADIO_RETRY_US / 1000000));
  this->radio_retry_at_us_ = monotonic_us() + RADIO_RETRY_US;
}

void HubTask::run_flap_command_(const TaskItem &item) {
  if (!has_flap(this->settings_.flap_eui)) {
    ESP_LOGW(TAG, "No flap is paired, the command is dropped");
    return;
  }
  switch (item.kind) {
    case ItemKind::LOCK_MODE:
      this->lock_mode_counter_ = this->flap_.set_lock_mode(static_cast<surenet::LockMode>(item.value));
      break;
    case ItemKind::SET_TAG:
      this->flap_.set_tag(item.slot, item.tag, item.value);
      break;
    case ItemKind::REMOVE_TAG:
      this->flap_.remove_tag(item.slot, item.tag, item.value);
      break;
    case ItemKind::CURFEW:
      this->flap_.set_curfew({item.curfew});
      break;
    case ItemKind::POLL_INTERVAL:
      this->poll_interval_ms_ = item.number;
      this->flap_.set_poll_interval(item.number);
      break;
    default:
      break;
  }
}

void HubTask::reset_flap_state_() {
  this->flap_.reset();
  this->deferred_.clear();
  this->lock_mode_counter_.reset();
  this->connect_pending_ = false;
  this->seen_since_boot_ = false;
}

void HubTask::adopt_flap_(const surenet::Eui64 &mac) {
  if (mac == this->settings_.flap_eui)
    return;
  ESP_LOGI(TAG, "A new flap is paired, it replaces the old one");
  const surenet::Eui64 old_eui = this->settings_.flap_eui;
  this->settings_.flap_eui = mac;
  this->hub_.remove_device(old_eui);
  this->reset_flap_state_();
  this->post_flap_eui_(mac);
  Event offline;
  offline.kind = EventKind::ONLINE;
  this->post_event_(std::move(offline));
}

void HubTask::post_flap_eui_(const surenet::Eui64 &mac) {
  Event event;
  event.kind = EventKind::FLAP_EUI;
  event.blob.assign(mac.begin(), mac.end());
  this->post_event_(std::move(event));
}

void HubTask::request_connected_() {
  this->seen_since_boot_ = true;
  this->connect_pending_ = true;
  if (time_valid())
    this->send_connected_();
}

void HubTask::send_connected_() {
  this->connect_pending_ = false;
  this->flap_.on_connected();
  this->flap_.set_poll_interval(this->poll_interval_ms_);
}

void HubTask::post_event_(Event &&event) {
  if (!this->events_.post(std::move(event)))
    ESP_LOGW(TAG, "Event queue is full");
}

void HubTask::transmit(const uint8_t *psdu, size_t len) { this->radio_.transmit(psdu, len); }

void HubTask::random_key(surenet::Key16 &out) {
  if (!fill_random(out.data(), out.size()))
    ESP_LOGE(TAG, "No entropy for a key");
}

bool HubTask::on_app_message(const surenet::Eui64 &device, uint16_t cmd, const uint8_t *body, size_t len) {
  if (device != this->settings_.flap_eui)
    return false;
  std::vector<surenet::Record> records;
  surenet::parse_chain(body, len, records);
  for (const surenet::Record &record : records)
    log_record("RX", record);
  if (cmd == surenet::CMD_FLAP_TO_HUB && !time_valid()) {
    std::vector<surenet::Record> records;
    surenet::parse_chain(body, len, records);
    for (const surenet::Record &record : records) {
      if (record.kind == surenet::kind::READ && !record.data.empty() && record.data[0] == surenet::kind::TIME) {
        ESP_LOGW(TAG, "Refusing the time request, the clock is not set yet");
        return false;
      }
    }
  }
  this->flap_.handle_message(cmd, body, len);
  return true;
}

void HubTask::on_associated(const surenet::Eui64 &mac, uint8_t product_type, uint8_t device_rssi) {
  ESP_LOGI(TAG, "Associated: type %u, device RSSI %u", product_type, device_rssi);
  if (product_type == FLAP_PRODUCT_TYPE)
    this->adopt_flap_(mac);
  if (mac == this->settings_.flap_eui)
    this->request_connected_();
}

void HubTask::on_awake(const surenet::Eui64 &mac, const surenet::AwakeReport &report) {
  if (mac != this->settings_.flap_eui)
    return;
  if (report.mode == AWAKE_NEEDS_KEY)
    ESP_LOGI(TAG, "The flap asks for a new key");
  Event event;
  event.kind = EventKind::AWAKE;
  event.number = report.battery_mv;
  event.device_rssi = report.device_rssi;
  event.rssi = report.hub_rssi;
  this->post_event_(std::move(event));
}

void HubTask::on_device_online(const surenet::Eui64 &mac, bool online) {
  if (mac != this->settings_.flap_eui)
    return;
  ESP_LOGI(TAG, "The flap is %s", online ? "online" : "offline");
  Event event;
  event.kind = EventKind::ONLINE;
  event.flag = online;
  this->post_event_(std::move(event));
  if (online && !this->seen_since_boot_)
    this->request_connected_();
}

void HubTask::on_device_unpaired(const surenet::Eui64 &mac) {
  if (mac != this->settings_.flap_eui)
    return;
  ESP_LOGI(TAG, "The flap was unpaired");
  this->settings_.flap_eui = {};
  this->reset_flap_state_();
  this->on_devices_changed();
  this->post_flap_eui_(this->settings_.flap_eui);
  Event event;
  event.kind = EventKind::ONLINE;
  this->post_event_(std::move(event));
}

void HubTask::on_pairing_changed(bool active) {
  ESP_LOGI(TAG, "Pairing mode %s", active ? "on" : "off");
  Event event;
  event.kind = EventKind::PAIRING;
  event.flag = active;
  this->post_event_(std::move(event));
}

void HubTask::on_devices_changed() {
  Event event;
  event.kind = EventKind::DEVICES;
  for (const surenet::KnownDevice &device : this->hub_.known_devices()) {
    event.blob.insert(event.blob.end(), device.mac.begin(), device.mac.end());
    event.blob.push_back(device.product_type);
  }
  this->post_event_(std::move(event));
}

void HubTask::on_pet_event(const surenet::PetEvent &pet) {
  ESP_LOGI(TAG, "Pet event: action %u, side %u", pet.action, pet.side);
  Event event;
  event.kind = EventKind::PET_EVENT;
  event.time = pet.time;
  event.action = pet.action;
  event.side = pet.side;
  event.tag = pet.tag;
  this->post_event_(std::move(event));
}

void HubTask::on_lock_status(const surenet::LockStatus &status) {
  Event event;
  event.kind = EventKind::LOCK_STATUS;
  event.set_mode = status.set_mode;
  event.active_mode = status.active_mode;
  this->post_event_(std::move(event));
}

void HubTask::on_battery(const surenet::Battery &battery) {
  Event event;
  event.kind = EventKind::BATTERY;
  event.number = battery.battery_mv;
  this->post_event_(std::move(event));
}

void HubTask::on_param(const surenet::ParamEcho &param) {
  if (param.param != surenet::PARAM_POLL_INTERVAL)
    return;
  Event event;
  event.kind = EventKind::POLL_INTERVAL;
  event.number = param.value;
  this->post_event_(std::move(event));
}

void HubTask::on_tag_entry(const surenet::TagEntry &entry) {
  ESP_LOGD(TAG, "Tag table echo: slot %u, op %u, profile %u", entry.slot, entry.op, entry.profile);
}

void HubTask::on_device_info(const surenet::DeviceInfo &info) {
  ESP_LOGI(TAG, "Flap firmware %u.%u", static_cast<unsigned>(info.fw_major), static_cast<unsigned>(info.fw_minor));
}

void HubTask::on_record_failed(uint8_t kind, uint16_t counter) {
  ESP_LOGW(TAG, "The flap did not acknowledge record %02x (counter %u)", kind, counter);
  if (kind == surenet::kind::TAG && this->lock_mode_counter_ == counter) {
    this->lock_mode_counter_.reset();
    Event event;
    event.kind = EventKind::LOCK_MODE_FAILED;
    this->post_event_(std::move(event));
  }
}

}  // namespace esphome::surenet_hub

#endif
