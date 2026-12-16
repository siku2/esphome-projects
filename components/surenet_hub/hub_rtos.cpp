#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include "hub_rtos.h"

#ifdef USE_ESP32
#include <esp_random.h>
#include <esp_timer.h>
#else
#include <zephyr/random/random.h>
#endif

namespace esphome::surenet_hub {

static constexpr uint32_t STACK_SIZE = 8192;

#ifdef USE_ESP32

static constexpr UBaseType_t PRIORITY = 12;

uint64_t monotonic_us() { return static_cast<uint64_t>(esp_timer_get_time()); }

bool fill_random(uint8_t *out, size_t length) {
  esp_fill_random(out, length);
  return true;
}

bool TaskQueue::init() {
  this->queue_ = xQueueCreate(LENGTH, sizeof(TaskItem));
  return this->queue_ != nullptr;
}

RxQueue TaskQueue::handle() { return this->queue_; }

bool TaskQueue::send(const TaskItem &item) { return xQueueSend(this->queue_, &item, 0) == pdTRUE; }

bool TaskQueue::receive(TaskItem &item, int64_t timeout_ms) {
  const TickType_t ticks = timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
  return xQueueReceive(this->queue_, &item, ticks) == pdTRUE;
}

bool start_thread(void (*entry)(void *), void *arg) {
  return xTaskCreate(entry, "surenet_hub", STACK_SIZE, arg, PRIORITY, nullptr) == pdPASS;
}

#else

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

#endif

}  // namespace esphome::surenet_hub

#endif
