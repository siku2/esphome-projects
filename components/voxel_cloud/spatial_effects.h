#pragma once

#include "esphome/components/light/addressable_light_effect.h"
#include "voxel_cloud.h"

namespace esphome::voxel_cloud {

/// Base for effects that color each LED from its 3D position. LEDs without a position stay off.
class SpatialEffect : public light::AddressableLightEffect {
 public:
  explicit SpatialEffect(const char *name) : AddressableLightEffect(name) {}

  void set_parent(VoxelCloud *parent) { this->parent_ = parent; }
  void set_period(uint32_t period_ms) { this->period_ms_ = period_ms; }

  void start() override;
  void apply(light::AddressableLight &it, const Color &current_color) override;

 protected:
  /// Called once per frame. `phase` runs from 0 to 1 over one period, `pass` counts the periods.
  virtual void begin_frame(float phase, uint32_t pass) {}
  /// Brightness of the LED at `p` from 0 to 1, or a color if `color_pixel` is overridden.
  virtual float intensity(const Vec3 &p) { return 0; }
  virtual Color color_pixel(const Vec3 &p, const Color &base);

  VoxelCloud *parent_{nullptr};
  uint32_t period_ms_{3000};
  uint32_t start_ms_{0};
  uint32_t last_frame_ms_{0};
  uint32_t last_pass_{UINT32_MAX};
};

/// Rainbow along the height that scrolls upwards.
class GradientEffect : public SpatialEffect {
 public:
  explicit GradientEffect(const char *name) : SpatialEffect(name) {}
  void set_bands(float bands) { this->bands_ = bands; }

 protected:
  void begin_frame(float phase, uint32_t pass) override { this->phase_ = phase; }
  Color color_pixel(const Vec3 &p, const Color &base) override;

  float bands_{1};
  float phase_{0};
};

/// A plane that sweeps through the LEDs in a new random direction on every pass.
class PlaneEffect : public SpatialEffect {
 public:
  explicit PlaneEffect(const char *name) : SpatialEffect(name) {}
  void set_thickness(float thickness) { this->thickness_ = thickness; }

 protected:
  void begin_frame(float phase, uint32_t pass) override;
  float intensity(const Vec3 &p) override;

  float thickness_{0.1f};
  Vec3 normal_{0, 0, 1};
  float offset_{0};
};

/// A sphere that grows from a random LED on every pass.
class RippleEffect : public SpatialEffect {
 public:
  explicit RippleEffect(const char *name) : SpatialEffect(name) {}
  void set_thickness(float thickness) { this->thickness_ = thickness; }

 protected:
  void begin_frame(float phase, uint32_t pass) override;
  float intensity(const Vec3 &p) override;

  float thickness_{0.1f};
  Vec3 origin_{0, 0, 0};
  float radius_{0};
};

}  // namespace esphome::voxel_cloud
