#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include "flap_codec.h"

namespace surenet {

constexpr uint16_t CMD_HUB_TO_FLAP = 0x13;
constexpr uint16_t CMD_FLAP_TO_HUB = 0x14;

enum class LockMode : uint8_t {
  UNLOCKED = 0x06,
  KEEP_IN = 0x03,
  LOCKED = 0x04,
  KEEP_OUT = 0x05,
};

constexpr uint8_t PROFILE_NORMAL = 2;
constexpr uint8_t PROFILE_INDOOR_ONLY = 3;

struct CurfewSlot {
  uint8_t lock_hour;  // UTC
  uint8_t lock_minute;
  uint8_t unlock_hour;
  uint8_t unlock_minute;
  bool enabled;
};

constexpr size_t CURFEW_SLOTS = 4;

class FlapListener {
 public:
  virtual ~FlapListener() = default;
  virtual void on_pet_event(const PetEvent &) {}
  virtual void on_lock_status(const LockStatus &) {}
  virtual void on_battery(const Battery &) {}
  virtual void on_param(const ParamEcho &) {}
  virtual void on_tag_entry(const TagEntry &) {}
  virtual void on_device_info(const DeviceInfo &) {}
  virtual void on_unknown_10(const std::vector<uint8_t> &) {}
  // A hub record was not acknowledged after all resends.
  virtual void on_record_failed(uint8_t, uint16_t) {}
};

class Flap {
 public:
  using SendFn = std::function<bool(uint16_t cmd, std::vector<uint8_t> body)>;
  using ClockFn = std::function<int64_t()>;  // unix seconds, UTC

  static constexpr int64_t RESEND_AFTER_S = 30;
  static constexpr int MAX_RESENDS = 5;

  Flap(SendFn send, ClockFn clock, FlapListener *listener)
      : send_(std::move(send)), clock_(std::move(clock)), listener_(listener) {}

  void handle_message(uint16_t cmd, const uint8_t *body, size_t len);
  void on_connected();
  void poll();
  // Unix time at which poll() has work, or nothing if no record is pending.
  std::optional<int64_t> next_deadline() const;

  // The last counter used. The next hub record uses one more.
  uint16_t hub_counter() const { return counter_; }
  void set_hub_counter(uint16_t counter) { counter_ = counter; }

  // Each command returns the counter of the hub record it queued.
  uint16_t set_lock_mode(LockMode mode);
  uint16_t set_tag(uint8_t slot, const TagCode &tag, uint8_t profile);
  uint16_t remove_tag(uint8_t slot, const TagCode &tag, uint8_t profile);
  // Slots beyond CURFEW_SLOTS are ignored. Missing slots are sent empty.
  uint16_t set_curfew(const std::vector<CurfewSlot> &slots);
  uint16_t set_poll_interval(uint32_t ms);
  uint16_t request_read(uint8_t kind);

  // Forgets the unacknowledged records and the duplicate filter. The counter stays.
  void reset();

  size_t pending_count() const { return pending_.size(); }

 private:
  struct Pending {
    uint8_t kind;
    uint16_t counter;
    std::vector<uint8_t> bytes;
    int64_t sent_at;
    int resends;
  };

  uint16_t send_record(uint8_t kind, std::vector<uint8_t> data);
  void send_ack(const Record &rec);
  void handle_record(const Record &rec);
  bool seen_before(const Record &rec);
  void dispatch(const Record &rec);

  SendFn send_;
  ClockFn clock_;
  FlapListener *listener_;
  uint16_t counter_{0};
  std::vector<Pending> pending_;
  std::deque<std::pair<uint8_t, uint16_t>> seen_;
};

}  // namespace surenet
