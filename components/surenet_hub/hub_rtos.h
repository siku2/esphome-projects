#pragma once

#ifdef USE_ZEPHYR

#include <zephyr/kernel.h>

#include <cstddef>
#include <cstdint>

#include "hub_messages.h"
#include "hub_radio.h"

namespace esphome::surenet_hub {

/// Microseconds since boot. It never goes back.
uint64_t monotonic_us();

/// Fills the buffer from a source that is safe for key material. Returns false when it has no entropy.
bool fill_random(uint8_t *out, size_t length);

/// A fixed size queue of task items. Sending never blocks.
class TaskQueue {
 public:
  static constexpr size_t LENGTH = 48;

  bool init();
  /// The handle for code that sends from an interrupt or a driver thread.
  RxQueue handle();
  bool send(const TaskItem &item);
  /// A negative timeout waits forever.
  bool receive(TaskItem &item, int64_t timeout_ms);

 protected:
  k_msgq queue_;
  alignas(8) uint8_t storage_[LENGTH * sizeof(TaskItem)];
};

/// Starts the one hub thread. On Zephyr the stack is static, so call it once.
bool start_thread(void (*entry)(void *), void *arg);

}  // namespace esphome::surenet_hub

#endif
