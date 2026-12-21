#pragma once

#ifdef USE_ZEPHYR

#include <cstdint>
#include <optional>
#include <vector>

#include "esphome/components/task_util/task_util.h"
#include "flap.h"
#include "hub_messages.h"
#include "hub_radio.h"
#include "hub_rtos.h"
#include "surenet_link.h"

namespace esphome::surenet_hub {

struct HubSettings {
  surenet::HubConfig hub;
  surenet::Eui64 flap_eui{};
  uint16_t hub_counter{0};
  uint8_t channel{15};
  std::vector<surenet::KnownDevice> devices;
};

/// Runs the SureNet link and the flap application on their own task so that replies never wait for the main loop.
class HubTask : public surenet::Transmit,
                public surenet::RandomSource,
                public surenet::Listener,
                public surenet::FlapListener {
 public:
  HubTask(const HubSettings &settings, task_util::LoopInbox<Event> &events);

  bool start();
  /// Queues a command. Returns false when the queue is full.
  bool post(const TaskItem &item);

  const Radio &radio() const { return this->radio_; }

  void transmit(const uint8_t *psdu, size_t len) override;
  void random_key(surenet::Key16 &out) override;

  bool on_app_message(const surenet::Eui64 &device, uint16_t cmd, const uint8_t *body, size_t len) override;
  void on_associated(const surenet::Eui64 &mac, uint8_t product_type, uint8_t device_rssi) override;
  void on_awake(const surenet::Eui64 &mac, const surenet::AwakeReport &report) override;
  void on_device_online(const surenet::Eui64 &mac, bool online) override;
  void on_device_unpaired(const surenet::Eui64 &mac) override;
  void on_pairing_changed(bool active) override;
  void on_devices_changed() override;

  void on_pet_event(const surenet::PetEvent &event) override;
  void on_lock_status(const surenet::LockStatus &status) override;
  void on_battery(const surenet::Battery &battery) override;
  void on_param(const surenet::ParamEcho &param) override;
  void on_tag_entry(const surenet::TagEntry &entry) override;
  void on_device_info(const surenet::DeviceInfo &info) override;
  void on_record_failed(uint8_t kind, uint16_t counter) override;

 protected:
  static void task_entry_(void *arg);
  void run_();
  int64_t wait_ms_();
  void handle_(const TaskItem &item);
  void run_flap_command_(const TaskItem &item);
  void run_due_work_();
  void start_radio_();
  void reset_flap_state_();
  void adopt_flap_(const surenet::Eui64 &mac);
  void request_connected_();
  void send_connected_();
  void post_event_(Event &&event);
  void post_flap_eui_(const surenet::Eui64 &mac);

  HubSettings settings_;
  task_util::LoopInbox<Event> &events_;
  TaskQueue queue_;
  Radio radio_;
  surenet::Hub hub_;
  surenet::Flap flap_;
  std::vector<TaskItem> deferred_;
  uint64_t last_now_us_{0};
  uint64_t radio_retry_at_us_{0};
  uint16_t reported_counter_{0};
  bool seen_since_boot_{false};
  bool connect_pending_{false};
  bool radio_wanted_{false};
  std::optional<uint16_t> lock_mode_counter_;
  uint32_t poll_interval_ms_{SLOW_POLL_MS};
};

}  // namespace esphome::surenet_hub

#endif
