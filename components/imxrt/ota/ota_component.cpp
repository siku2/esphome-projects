#include "ota_component.h"
#ifdef USE_IMXRT
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <zephyr/sys/math_extras.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/mgmt/mcumgr/grp/img_mgmt/img_mgmt_callbacks.h>
#include <zephyr/mgmt/mcumgr/mgmt/mgmt_defines.h>

// The mcumgr headers leave these two types incomplete for applications.
// NOLINTBEGIN(readability-identifier-naming,google-runtime-int)
struct img_mgmt_upload_action {
  unsigned long long size;
};

struct img_mgmt_upload_req {
  uint32_t image;
  size_t off;
};
// NOLINTEND(readability-identifier-naming,google-runtime-int)

namespace esphome::imxrt {

static_assert(sizeof(struct img_mgmt_upload_action) == 8, "ABI mismatch");
static_assert(sizeof(struct img_mgmt_upload_req) == 8, "ABI mismatch");

ESPHOME_LOG_TAG(TAG, "imxrt.ota");
static McumgrOTAComponent *global_ota_component;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

static enum mgmt_cb_return mcumgr_img_mgmt_cb(uint32_t event, enum mgmt_cb_return prev_status, int32_t *rc,
                                              uint16_t *group, bool *abort_more, void *data, size_t data_size) {
  if (MGMT_EVT_OP_IMG_MGMT_DFU_CHUNK == event) {
    global_ota_component->update_chunk(*static_cast<img_mgmt_upload_check *>(data));
  } else if (MGMT_EVT_OP_IMG_MGMT_DFU_STARTED == event) {
    global_ota_component->update_started();
  } else if (MGMT_EVT_OP_IMG_MGMT_DFU_CHUNK_WRITE_COMPLETE == event) {
    global_ota_component->update_chunk_wrote();
  } else if (MGMT_EVT_OP_IMG_MGMT_DFU_PENDING == event) {
    global_ota_component->update_pending();
  } else if (MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED == event) {
    global_ota_component->update_stopped();
  } else {
    ESP_LOGD(TAG, "MCUmgr Image Management Event with the %d ID", u32_count_trailing_zeros(MGMT_EVT_GET_ID(event)));
  }
  return MGMT_CB_OK;
}

// Reset through ESPHome so the shutdown hooks save the preferences. Otherwise the safe mode
// boot counter is never cleared and a few quick updates in a row start safe mode.
static enum mgmt_cb_return mcumgr_os_reset_cb(uint32_t event, enum mgmt_cb_return prev_status, int32_t *rc,
                                              uint16_t *group, bool *abort_more, void *data, size_t data_size) {
  global_ota_component->reset_requested();
  *rc = MGMT_ERR_EOK;
  return MGMT_CB_ERROR_RC;
}

McumgrOTAComponent::McumgrOTAComponent() { global_ota_component = this; }

void McumgrOTAComponent::reset_requested() {
  this->defer([this]() {
    ESP_LOGI(TAG, "Reset requested over mcumgr");
    // Leave time for the reply to go out
    this->set_timeout(RESET_DELAY_MS, []() { App.safe_reboot(); });
  });
}

void McumgrOTAComponent::setup() {
  this->img_mgmt_callback_.callback = mcumgr_img_mgmt_cb;
  this->img_mgmt_callback_.event_id = MGMT_EVT_OP_IMG_MGMT_ALL;
  mgmt_callback_register(&this->img_mgmt_callback_);
  this->os_reset_callback_.callback = mcumgr_os_reset_cb;
  this->os_reset_callback_.event_id = MGMT_EVT_OP_OS_MGMT_RESET;
  mgmt_callback_register(&this->os_reset_callback_);
}

void McumgrOTAComponent::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Over-The-Air Updates:\n"
                "  Protocol: mcumgr SMP over UDP, port %d\n"
                "  Image confirmed: %s",
                CONFIG_MCUMGR_TRANSPORT_UDP_PORT, YESNO(boot_is_img_confirmed()));
}

void McumgrOTAComponent::update_chunk(const img_mgmt_upload_check &upload) {
  float percentage = (upload.req->off * 100.0f) / upload.action->size;
  this->defer([this, percentage]() { this->percentage_ = percentage; });
}

void McumgrOTAComponent::update_started() {
  this->defer([this]() {
    ESP_LOGD(TAG, "Starting update");
#ifdef USE_OTA_STATE_LISTENER
    this->notify_state_(ota::OTA_STARTED, 0.0f, 0);
#endif
  });
}

void McumgrOTAComponent::update_chunk_wrote() {
  uint32_t now = millis();
  if (now - this->last_progress_ > 1000) {
    this->last_progress_ = now;
    this->defer([this]() {
      ESP_LOGD(TAG, "OTA in progress: %0.1f%%", this->percentage_);
#ifdef USE_OTA_STATE_LISTENER
      this->notify_state_(ota::OTA_IN_PROGRESS, this->percentage_, 0);
#endif
    });
  }
}

void McumgrOTAComponent::update_pending() {
  this->defer([this]() {
    ESP_LOGD(TAG, "OTA pending");
#ifdef USE_OTA_STATE_LISTENER
    this->notify_state_(ota::OTA_COMPLETED, 100.0f, 0);
#endif
  });
}

void McumgrOTAComponent::update_stopped() {
  this->defer([this]() {
    ESP_LOGD(TAG, "OTA stopped");
#ifdef USE_OTA_STATE_LISTENER
    this->notify_state_(ota::OTA_ERROR, 0.0f, static_cast<uint8_t>(ota::OTA_RESPONSE_ERROR_UNKNOWN));
#endif
  });
}

}  // namespace esphome::imxrt
#endif
