#pragma once

#include <cstdint>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

namespace esphome::voxel_cloud {

/// A position in millimeters.
struct Position {
  int16_t x;
  int16_t y;
  int16_t z;
};

struct Vec3 {
  float x;
  float y;
  float z;
};

/// Holds the 3D position of every LED and keeps it in flash.
class VoxelCloud : public Component {
 public:
  static constexpr int16_t UNKNOWN = INT16_MIN;

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_num_leds(uint16_t num_leds) { this->num_leds_ = num_leds; }

  /// Sets the positions of the LEDs from `offset` on, in millimeters. Call `save` to keep them.
  void set_positions(int32_t offset, const std::vector<int32_t> &x, const std::vector<int32_t> &y,
                     const std::vector<int32_t> &z);
  /// Writes the positions to flash.
  void save();
  /// Forgets all positions.
  void clear();

  uint16_t size() const { return this->num_leds_; }
  bool has_position(uint16_t index) const {
    return index < this->positions_.size() && this->positions_[index].x != UNKNOWN;
  }
  /// The position of LED `index` in meters. Only valid if `has_position`.
  Vec3 position(uint16_t index) const {
    const Position &p = this->positions_[index];
    return {p.x / 1000.0f, p.y / 1000.0f, p.z / 1000.0f};
  }
  uint16_t known() const { return this->known_; }
  Vec3 min() const { return this->min_; }
  Vec3 max() const { return this->max_; }
  Vec3 center() const {
    return {(this->min_.x + this->max_.x) / 2, (this->min_.y + this->max_.y) / 2, (this->min_.z + this->max_.z) / 2};
  }
  /// Half the diagonal of the bounding box.
  float radius() const;

 protected:
  void update_bounds_();

  uint16_t num_leds_{0};
  uint16_t known_{0};
  std::vector<Position> positions_;
  Vec3 min_{0, 0, 0};
  Vec3 max_{0, 0, 0};
};

}  // namespace esphome::voxel_cloud
