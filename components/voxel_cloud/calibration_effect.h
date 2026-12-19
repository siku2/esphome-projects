#pragma once

#include "esphome/components/light/addressable_light_effect.h"

namespace esphome::voxel_cloud {

/// Plays the calibration pattern from `calibration_code.h` in the current color.
/// Off slots stay lit at `dim_level` of the light output so the camera never loses an LED.
class CalibrationEffect : public light::AddressableLightEffect {
 public:
  explicit CalibrationEffect(const char *name) : AddressableLightEffect(name) {}

  void set_slot_duration(uint32_t slot_duration_ms) { this->slot_duration_ms_ = slot_duration_ms; }

  void set_dim_level(float dim_level) { this->dim_level_ = dim_level; }

  void start() override;
  void apply(light::AddressableLight &it, const Color &current_color) override;

 protected:
  uint32_t slot_duration_ms_{100};
  float dim_level_{0.25f};
  uint8_t dim_scale_{0};
  uint32_t start_ms_{0};
  uint32_t last_slot_{UINT32_MAX};
};

}  // namespace esphome::voxel_cloud
