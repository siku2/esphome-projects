#pragma once

#ifdef USE_ZEPHYR

#include <cstdint>
#include <vector>

#include "flap.h"
#include "flap_codec.h"

namespace esphome::surenet_hub {

constexpr size_t MAX_PSDU_LENGTH = 127;
constexpr uint32_t FAST_POLL_MS = 500;
constexpr uint32_t SLOW_POLL_MS = 5000;

enum class ItemKind : uint8_t {
  FRAME,
  LOCK_MODE,
  SET_TAG,
  REMOVE_TAG,
  CURFEW,
  POLL_INTERVAL,
  PAIRING,
  UNPAIR,
  TIME_VALID,
  RADIO,
};

/// An item for the hub task. Radio frames and commands share one queue so that the task has one place to wait.
struct TaskItem {
  ItemKind kind{ItemKind::FRAME};
  uint8_t slot{0};
  uint8_t value{0};
  uint32_t number{0};
  surenet::TagCode tag{};
  surenet::CurfewSlot curfew{};
  uint64_t timestamp_us{0};
  int8_t rssi{0};
  uint8_t lqi{0};
  uint8_t length{0};
  uint8_t data[MAX_PSDU_LENGTH]{};
};

enum class EventKind : uint8_t {
  ONLINE,
  AWAKE,
  PET_EVENT,
  LOCK_STATUS,
  BATTERY,
  POLL_INTERVAL,
  PAIRING,
  DEVICES,
  COUNTER,
  FLAP_EUI,
  LOCK_MODE_FAILED,
};

/// An event from the hub task for the main loop.
struct Event {
  EventKind kind{EventKind::ONLINE};
  bool flag{false};
  uint8_t action{0};
  uint8_t side{0};
  uint8_t set_mode{0};
  uint8_t active_mode{0};
  int8_t rssi{0};
  uint8_t device_rssi{0};
  uint32_t number{0};
  int64_t time{0};
  surenet::TagCode tag{};
  std::vector<uint8_t> blob;
};

}  // namespace esphome::surenet_hub

#endif
