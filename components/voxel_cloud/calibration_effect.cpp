#include "calibration_effect.h"

#include "calibration_code.h"
#include "esphome/components/light/light_state.h"
#include "esphome/core/hal.h"

#include <cmath>

namespace esphome::voxel_cloud {

void CalibrationEffect::start() {
  this->start_ms_ = millis();
  this->last_slot_ = UINT32_MAX;
  // The light applies gamma correction afterwards, so undo it to get the physical level.
  const float gamma = this->state_->get_gamma_correct();
  const float scale = gamma > 0 ? std::pow(this->dim_level_, 1.0f / gamma) : this->dim_level_;
  this->dim_scale_ = static_cast<uint8_t>(std::lround(scale * 255.0f));
}

void CalibrationEffect::apply(light::AddressableLight &it, const Color &current_color) {
  const uint32_t slot = (millis() - this->start_ms_) / this->slot_duration_ms_;
  if (slot == this->last_slot_) {
    return;
  }
  this->last_slot_ = slot;

  const Color dim = current_color * this->dim_scale_;
  for (int32_t i = 0; i < it.size(); i++) {
    const bool on = voxel_cloud_calibration::led_on(static_cast<uint16_t>(i), slot);
    it[i] = on ? current_color : dim;
  }
  it.schedule_show();
}

}  // namespace esphome::voxel_cloud
