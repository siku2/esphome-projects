#pragma once

#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#ifdef USE_ESP32
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#else
#include <zephyr/kernel.h>
#endif

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "hub_messages.h"
#include "surenet_types.h"

namespace esphome::surenet_hub {

#ifdef USE_ESP32
using RxQueue = QueueHandle_t;
#else
using RxQueue = k_msgq *;
#endif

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
#ifdef USE_ESP32
  SemaphoreHandle_t transmit_done_{nullptr};
  uint8_t frame_[1 + MAX_PSDU_LENGTH];
#endif
  uint32_t transmit_failures_{0};
  std::atomic<bool> running_{false};
};

}  // namespace esphome::surenet_hub

#endif
