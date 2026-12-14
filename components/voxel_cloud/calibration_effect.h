#pragma once

#include "esphome/components/light/addressable_light_effect.h"

namespace esphome::voxel_cloud {

/// Plays the calibration pattern from `calibration_code.h` in the current color.
class CalibrationEffect : public light::AddressableLightEffect {
 public:
  explicit CalibrationEffect(const char *name) : AddressableLightEffect(name) {}

  void set_slot_duration(uint32_t slot_duration_ms) { this->slot_duration_ms_ = slot_duration_ms; }

  void start() override;
  void apply(light::AddressableLight &it, const Color &current_color) override;

 protected:
  uint32_t slot_duration_ms_{100};
  uint32_t start_ms_{0};
  uint32_t last_slot_{UINT32_MAX};
};

}  // namespace esphome::voxel_cloud
