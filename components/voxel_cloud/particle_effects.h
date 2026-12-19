#pragma once

#include <cstdint>
#include <vector>

#include "esphome/components/light/addressable_light_effect.h"
#include "voxel_cloud.h"

namespace esphome::voxel_cloud {

/// Finds the LED nearest to a point. The search covers at most one cell in every direction.
class LedGrid {
 public:
  void build(const VoxelCloud &cloud, float cell);
  /// The LED nearest to `p` that is at most `reach` away, or -1. `reach` must not exceed the cell size.
  int32_t nearest(const Vec3 &p, float reach) const;

 protected:
  int cell_index_(int x, int y, int z) const { return (z * this->ny_ + y) * this->nx_ + x; }
  int coord_(float v, float origin, int n) const;

  const VoxelCloud *cloud_{nullptr};
  Vec3 origin_{0, 0, 0};
  float cell_{1};
  int nx_{0}, ny_{0}, nz_{0};
  std::vector<uint16_t> start_;
  std::vector<uint16_t> items_;
};

/// Base for effects where each particle lights only the LED nearest to it, so the strip never shows as a line.
class ParticleEffect : public light::AddressableLightEffect {
 public:
  explicit ParticleEffect(const char *name) : AddressableLightEffect(name) {}

  void set_parent(VoxelCloud *parent) { this->parent_ = parent; }

  void start() override;
  void apply(light::AddressableLight &it, const Color &current_color) override;

 protected:
  /// Starts the simulation over.
  virtual void reset() {}
  /// Advances the simulation by `dt` seconds and draws into `it`, which is black before.
  virtual void step(light::AddressableLight &it, float dt) = 0;

  /// Lights the LED nearest to `p` within `reach`, keeping the brighter value of every channel.
  void light_nearest(light::AddressableLight &it, const Vec3 &p, float reach, Color color);
  /// A random LED with a position above `min_z`, or -1.
  int32_t random_led(float min_z) const;
  /// Replaces the fireflies with `count` new ones.
  void spawn_fireflies(uint32_t count);
  /// Moves the fireflies and draws their flashes.
  void step_fireflies(light::AddressableLight &it, float dt);

  struct Firefly {
    Vec3 p;
    Vec3 v;
    float rest;
    float age;
    int32_t led;
  };

  VoxelCloud *parent_{nullptr};
  LedGrid grid_;
  uint32_t last_frame_ms_{0};
  std::vector<Firefly> flies_;
};

/// Fireflies wander through the volume and flash on an LED they pass, then rest for a while.
class FirefliesEffect : public ParticleEffect {
 public:
  explicit FirefliesEffect(const char *name) : ParticleEffect(name) {}

 protected:
  void reset() override;
  void step(light::AddressableLight &it, float dt) override;
};

/// Rockets rise to a random height and burst into sparks that spread, fall and fade.
class FireworksEffect : public ParticleEffect {
 public:
  explicit FireworksEffect(const char *name) : ParticleEffect(name) {}

 protected:
  struct Rocket {
    Vec3 p;
    float top;
  };
  struct Spark {
    Vec3 p;
    Vec3 v;
    float age;
    Color color;
  };

  void reset() override;
  void step(light::AddressableLight &it, float dt) override;
  void burst_(const Vec3 &p);

  std::vector<Rocket> rockets_;
  std::vector<Spark> sparks_;
  float next_launch_{0};
};

/// A branching bolt strikes from the top down through the volume, flashes twice and fades.
class LightningEffect : public ParticleEffect {
 public:
  explicit LightningEffect(const char *name) : ParticleEffect(name) {}

 protected:
  void reset() override;
  void step(light::AddressableLight &it, float dt) override;
  struct Branch {
    Vec3 p;
    float drift_x;
    float drift_y;
  };

  /// Adds the LEDs nearest to the line from `from` to `to`.
  void trace_(const Vec3 &from, const Vec3 &to);
  /// Adds a jagged path that runs down from `p` until it leaves the volume or has `segments` segments.
  void path_(Vec3 p, uint32_t segments, float drift_x, float drift_y);

  std::vector<uint16_t> bolt_;
  std::vector<Branch> branches_;
  float age_{10};
  float next_strike_{0};
};

}  // namespace esphome::voxel_cloud
