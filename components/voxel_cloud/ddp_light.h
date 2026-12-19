#pragma once

#ifdef USE_HOST

#include <string>

#include "esphome/components/light/addressable_light.h"
#include "esphome/core/component.h"

namespace esphome::voxel_cloud {

/// Addressable light for host builds that sends every frame as DDP over UDP.
class DdpLightOutput : public light::AddressableLight {
 public:
  void setup() override;
  void write_state(light::LightState *state) override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  int32_t size() const override { return this->num_leds_; }
  light::LightTraits get_traits() override { return this->internal_accessor_.channel_colors.traits(); }
  void clear_effect_data() override { this->internal_accessor_.clear_effect_data(this->num_leds_); }

  void set_num_leds(uint16_t num_leds) { this->num_leds_ = num_leds; }
  void set_offset(uint32_t offset) { this->offset_ = offset; }
  void set_target(const std::string &address, uint16_t port) {
    this->address_ = address;
    this->port_ = port;
  }
  void set_max_refresh_rate(uint32_t interval_us) { this->max_refresh_rate_ = interval_us; }

 protected:
  uint16_t num_leds_{0};
  uint16_t port_{4048};
  uint32_t offset_{0};
  uint32_t max_refresh_rate_{20000};
  uint32_t last_refresh_{0};
  uint8_t sequence_{0};
  int socket_{-1};
  std::string address_;
  light::CorrectedBufferColorAccessor internal_accessor_{nullptr, nullptr, {0, 1, 2}, &this->correction_};
};

}  // namespace esphome::voxel_cloud

#endif  // USE_HOST
