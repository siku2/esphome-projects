#include "calibration_effect.h"

#include "calibration_code.h"
#include "esphome/core/hal.h"

namespace esphome::voxel_cloud {

void CalibrationEffect::start() {
  this->start_ms_ = millis();
  this->last_slot_ = UINT32_MAX;
}

void CalibrationEffect::apply(light::AddressableLight &it, const Color &current_color) {
  const uint32_t slot = (millis() - this->start_ms_) / this->slot_duration_ms_;
  if (slot == this->last_slot_) {
    return;
  }
  this->last_slot_ = slot;

  for (int32_t i = 0; i < it.size(); i++) {
    const bool on = voxel_cloud_calibration::led_on(static_cast<uint16_t>(i), slot);
    it[i] = on ? current_color : Color::BLACK;
  }
  it.schedule_show();
}

}  // namespace esphome::voxel_cloud
