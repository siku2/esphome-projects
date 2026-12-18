#pragma once
#include "esphome/core/defines.h"
#ifdef USE_IMXRT
#include "esphome/components/ota/ota_backend.h"
#include <zephyr/mgmt/mcumgr/mgmt/callbacks.h>

struct img_mgmt_upload_check;

namespace esphome::imxrt {

static constexpr uint32_t RESET_DELAY_MS = 250;

/// Reports the progress of mcumgr image uploads. The image is confirmed by ImxrtComponent.
class McumgrOTAComponent : public ota::OTAComponent {
 public:
  McumgrOTAComponent();
  void setup() override;
  void dump_config() override;
  void update_chunk(const img_mgmt_upload_check &upload);
  void update_started();
  void update_chunk_wrote();
  void update_pending();
  void update_stopped();
  void reset_requested();

 protected:
  uint32_t last_progress_ = 0;
  float percentage_ = 0;
  mgmt_callback img_mgmt_callback_{};
  mgmt_callback os_reset_callback_{};
};

}  // namespace esphome::imxrt
#endif
