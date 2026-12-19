#ifdef USE_ZEPHYR

#include "hub_rtos.h"

#include <zephyr/random/random.h>

namespace esphome::surenet_hub {

static constexpr uint32_t STACK_SIZE = 8192;

// The lowest cooperative priority. It runs ahead of the main thread and never waits for it.
static constexpr int PRIORITY = K_PRIO_COOP(CONFIG_NUM_COOP_PRIORITIES - 1);

static K_THREAD_STACK_DEFINE(thread_stack, STACK_SIZE);
static k_thread thread_data;

uint64_t monotonic_us() { return k_ticks_to_us_floor64(k_uptime_ticks()); }

bool fill_random(uint8_t *out, size_t length) { return sys_csrand_get(out, length) == 0; }

bool TaskQueue::init() {
  k_msgq_init(&this->queue_, reinterpret_cast<char *>(this->storage_), sizeof(TaskItem), LENGTH);
  return true;
}

RxQueue TaskQueue::handle() { return &this->queue_; }

bool TaskQueue::send(const TaskItem &item) { return k_msgq_put(&this->queue_, &item, K_NO_WAIT) == 0; }

bool TaskQueue::receive(TaskItem &item, int64_t timeout_ms) {
  const k_timeout_t timeout = timeout_ms < 0 ? K_FOREVER : K_MSEC(timeout_ms);
  return k_msgq_get(&this->queue_, &item, timeout) == 0;
}

bool start_thread(void (*entry)(void *), void *arg) {
  auto trampoline = [](void *a, void *b, void *) { reinterpret_cast<void (*)(void *)>(b)(a); };
  const k_tid_t tid = k_thread_create(&thread_data, thread_stack, K_THREAD_STACK_SIZEOF(thread_stack), trampoline, arg,
                                      reinterpret_cast<void *>(entry), nullptr, PRIORITY, 0, K_NO_WAIT);
  if (tid == nullptr)
    return false;
  k_thread_name_set(tid, "surenet_hub");
  return true;
}

}  // namespace esphome::surenet_hub

#endif
