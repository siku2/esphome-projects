#pragma once

#include <cstdint>
#include <vector>

#include "particle_effects.h"

namespace esphome::voxel_cloud {

/// Candles on a sparse set of LEDs. The flames sway along the strip. Gusts sweep along
/// the long horizontal axis of the volume, push the flames downwind and can blow them out.
/// Fireflies can wander between the candles.
class CandleEffect : public ParticleEffect {
 public:
  explicit CandleEffect(const char *name) : ParticleEffect(name) {}

  void set_count(uint32_t count) { this->count_ = count; }
  void set_spacing(float spacing) { this->spacing_ = spacing; }
  void set_fireflies(uint32_t count) { this->fireflies_ = count; }

 protected:
  struct Candle {
    uint16_t led;
    /// +1 or -1, the index direction along the strip that points downwind.
    int8_t downwind;
    /// LEDs the flame can move downwind and upwind.
    uint8_t reach_down;
    uint8_t reach_up;
    /// Flame offset from `led` in LEDs, positive downwind, and its speed.
    float offset;
    float speed;
    /// Position along the wind axis in meters.
    float along;
    float seed;
    /// Seconds since the candle went out, or negative while it burns.
    float out_age;
    /// Seconds until a blown out candle lights again.
    float relight;
    /// Seconds since the candle was lit.
    float lit_age;
  };
  struct Gust {
    float along;
    float strength;
  };

  void reset() override;
  void step(light::AddressableLight &it, float dt) override;
  /// Along-wind distance from LED `a` to LED `b`, or NAN if one has no position.
  float downwind_(int32_t a, int32_t b) const;

  uint32_t count_{24};
  float spacing_{0.35f};
  uint32_t fireflies_{0};
  /// Horizontal direction the wind blows in.
  float dir_x_{1};
  float dir_y_{0};
  float start_{0};
  float end_{0};
  std::vector<Candle> candles_;
  std::vector<Gust> gusts_;
  float time_{0};
  float next_gust_{0};
};

}  // namespace esphome::voxel_cloud
