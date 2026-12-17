#include "imxrt_component.h"
#ifdef USE_IMXRT

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/components/network/util.h"
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>

namespace esphome::imxrt {

ESPHOME_LOG_TAG(TAG, "imxrt");

// WDOG1 of the i.MX RT1021. The enable bit can be set once per reset.
static constexpr uintptr_t WDOG1_ADDR = 0x400B8000;
static constexpr uintptr_t WDOG_WCR = WDOG1_ADDR + 0x0;
static constexpr uintptr_t WDOG_WSR = WDOG1_ADDR + 0x2;
static constexpr uint16_t WCR_WDE = 1U << 2;
static constexpr uint16_t WCR_SRS = 1U << 4;
static constexpr uint16_t WCR_WDA = 1U << 5;
static constexpr uint16_t WCR_WT_SHIFT = 8;
static constexpr uint16_t WSR_KEY1 = 0x5555;
static constexpr uint16_t WSR_KEY2 = 0xAAAA;

// A loop pass that comes later than this restarts the clean run time.
static constexpr uint32_t MAX_LOOP_GAP_MS = 5000;
static constexpr uint32_t CONFIRM_RETRY_MS = 5000;

void ImxrtComponent::setup_watchdog_() {
  uint16_t wcr = sys_read16(WDOG_WCR);
  if (!(wcr & WCR_WDE)) {
    // Timeout is (WT + 1) * 0.5 s
    const uint32_t wt = this->watchdog_timeout_s_ * 2 - 1;
    sys_write16(static_cast<uint16_t>((wt << WCR_WT_SHIFT) | WCR_WDE | WCR_SRS | WCR_WDA), WDOG_WCR);
    wcr = sys_read16(WDOG_WCR);
  }
  this->watchdog_running_ = (wcr & WCR_WDE) != 0;
  this->feed_watchdog_();
}

void ImxrtComponent::feed_watchdog_() {
  if (!this->watchdog_running_) {
    return;
  }
  sys_write16(WSR_KEY1, WDOG_WSR);
  sys_write16(WSR_KEY2, WDOG_WSR);
}

// Workaround: without a periodic kernel timer the hub locks up after the first main loop
// sleep. The root cause is not known yet.
static struct k_timer keepalive_timer;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static volatile uint32_t keepalive_count;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static void keepalive_tick(struct k_timer * /*timer*/) { keepalive_count = keepalive_count + 1; }

void ImxrtComponent::setup() {
  k_timer_init(&keepalive_timer, keepalive_tick, nullptr);
  k_timer_start(&keepalive_timer, K_SECONDS(1), K_SECONDS(1));
#ifdef USE_IMXRT_MDNS
  update_mdns_mac();
#endif
  this->setup_watchdog_();
  this->last_loop_ms_ = millis();
  this->confirmed_ = boot_is_img_confirmed();
  if (this->confirmed_) {
    ESP_LOGD(TAG, "Image is confirmed");
  } else {
    ESP_LOGI(TAG, "Image is not confirmed. It is confirmed after %us and reverted after %us",
             static_cast<unsigned>(this->confirm_after_ms_ / 1000),
             static_cast<unsigned>(this->revert_after_ms_ / 1000));
  }
}

bool ImxrtComponent::is_ready_to_confirm_() const {
  if (!network::is_connected()) {
    return false;
  }
#ifdef USE_API
  if (api::global_api_server == nullptr || !api::global_api_server->is_in_loop_state() ||
      api::global_api_server->status_has_error()) {
    return false;
  }
#endif
  return true;
}

void ImxrtComponent::try_confirm_(uint32_t now) {
  if (now < this->next_confirm_try_ms_) {
    return;
  }
  const int err = boot_write_img_confirmed();
  if (err == 0) {
    this->confirmed_ = true;
    ESP_LOGI(TAG, "Image confirmed");
    return;
  }
  ESP_LOGE(TAG, "Confirming the image failed: %d", err);
  this->next_confirm_try_ms_ = now + CONFIRM_RETRY_MS;
}

void ImxrtComponent::loop() {
  this->feed_watchdog_();
  if (this->confirmed_) {
    return;
  }
  const uint32_t now = millis();
  const bool late = now - this->last_loop_ms_ > MAX_LOOP_GAP_MS;
  this->last_loop_ms_ = now;
  const bool ready = this->is_ready_to_confirm_();
  if (!ready || late) {
    this->ready_ = false;
  }
  if (ready && !this->ready_ && !late) {
    this->ready_ = true;
    this->ready_since_ms_ = now;
  }
  if (this->ready_ && now - this->ready_since_ms_ >= this->confirm_after_ms_) {
    this->try_confirm_(now);
  }
  if (!this->confirmed_ && now >= this->revert_after_ms_) {
    ESP_LOGE(TAG, "Image not confirmed in time, rebooting to revert");
    arch_restart();
  }
}

void ImxrtComponent::dump_config() {
  ESP_LOGCONFIG(TAG,
                "i.MX RT:\n"
                "  Watchdog: %s, %us\n"
                "  Image confirmed: %s",
                YESNO(this->watchdog_running_), static_cast<unsigned>(this->watchdog_timeout_s_),
                YESNO(this->confirmed_));
}

}  // namespace esphome::imxrt
#endif
