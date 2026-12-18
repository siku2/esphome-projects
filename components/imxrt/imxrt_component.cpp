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

namespace esphome::imxrt {

ESPHOME_LOG_TAG(TAG, "imxrt");

// A loop pass that comes later than this restarts the clean run time.
static constexpr uint32_t MAX_LOOP_GAP_MS = 5000;
static constexpr uint32_t CONFIRM_RETRY_MS = 5000;

void ImxrtComponent::setup() {
#ifdef USE_IMXRT_MDNS
  // The Ethernet component can still change the MAC address in its setup
  this->defer([]() { update_mdns_mac(); });
#endif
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
                "  Image confirmed: %s",
                YESNO(this->confirmed_));
}

}  // namespace esphome::imxrt
#endif
