#pragma once

#ifdef USE_ZEPHYR

#include <zephyr/kernel.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "hub_messages.h"
#include "surenet_types.h"

namespace esphome::surenet_hub {

using RxQueue = k_msgq *;

/// The 802.15.4 radio as a PAN coordinator. Received frames go to a queue from the driver callback.
class Radio {
 public:
  /// The EUI is in air order. Queue items have the kind FRAME.
  bool start(RxQueue rx_queue, const surenet::Eui64 &eui, uint16_t pan_id, uint8_t channel);
  void stop();
  bool running() const { return this->running_.load(std::memory_order_relaxed); }
  /// Blocks until the driver reports the result. Call it from one task only.
  bool transmit(const uint8_t *psdu, size_t length);

  uint32_t received() const;
  uint32_t dropped() const;
  uint32_t transmit_failures() const { return this->transmit_failures_; }

 protected:
  uint32_t transmit_failures_{0};
  std::atomic<bool> running_{false};
};

}  // namespace esphome::surenet_hub

#endif
