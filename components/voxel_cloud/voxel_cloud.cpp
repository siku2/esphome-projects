#include "voxel_cloud.h"

#include <algorithm>
#include <cmath>

#include "esphome/core/log.h"

namespace esphome::voxel_cloud {

static const char *const TAG = "voxel_cloud";

// Host preferences hold at most 255 bytes per entry, so the positions are stored in chunks.
static constexpr uint16_t CHUNK_LEDS = 42;
static constexpr uint32_t PREF_BASE = 0x56C0C100;

struct Header {
  uint16_t count;
  uint16_t chunk_leds;
};

static ESPPreferenceObject header_pref() {
  return global_preferences->make_preference(sizeof(Header), PREF_BASE, true);
}

static ESPPreferenceObject chunk_pref(uint32_t chunk) {
  return global_preferences->make_preference(CHUNK_LEDS * sizeof(Position), PREF_BASE + 1 + chunk, true);
}

void VoxelCloud::setup() {
  this->positions_.assign(this->num_leds_, {UNKNOWN, UNKNOWN, UNKNOWN});
  Header header{};
  if (header_pref().load(&header) && header.chunk_leds == CHUNK_LEDS) {
    const uint16_t count = std::min(header.count, this->num_leds_);
    Position chunk[CHUNK_LEDS];
    for (uint16_t start = 0; start < count; start += CHUNK_LEDS) {
      if (!chunk_pref(start / CHUNK_LEDS).load(&chunk)) {
        ESP_LOGW(TAG, "Positions from LED %u on are missing", start);
        break;
      }
      std::copy_n(chunk, std::min<uint16_t>(CHUNK_LEDS, count - start), this->positions_.begin() + start);
    }
  }
  this->update_bounds_();
}

void VoxelCloud::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Voxel Cloud:\n"
                "  LEDs: %u\n"
                "  Known positions: %u\n"
                "  Bounds: (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f) m",
                this->num_leds_, this->known_, this->min_.x, this->min_.y, this->min_.z, this->max_.x, this->max_.y,
                this->max_.z);
}

void VoxelCloud::set_positions(int32_t offset, const std::vector<int32_t> &x, const std::vector<int32_t> &y,
                               const std::vector<int32_t> &z) {
  if (offset < 0 || x.size() != y.size() || x.size() != z.size()) {
    ESP_LOGE(TAG, "Invalid positions: offset %d, %u x, %u y, %u z", (int) offset, (unsigned) x.size(),
             (unsigned) y.size(), (unsigned) z.size());
    return;
  }
  auto clamp = [](int32_t v) { return static_cast<int16_t>(std::clamp<int32_t>(v, INT16_MIN + 1, INT16_MAX)); };
  for (size_t i = 0; i < x.size() && offset + i < this->positions_.size(); i++) {
    this->positions_[offset + i] = {clamp(x[i]), clamp(y[i]), clamp(z[i])};
  }
  this->update_bounds_();
}

void VoxelCloud::save() {
  uint16_t count = 0;
  for (uint16_t i = 0; i < this->positions_.size(); i++) {
    if (this->positions_[i].x != UNKNOWN) {
      count = i + 1;
    }
  }
  Position chunk[CHUNK_LEDS];
  for (uint16_t start = 0; start < count; start += CHUNK_LEDS) {
    for (uint16_t i = 0; i < CHUNK_LEDS; i++) {
      chunk[i] = start + i < count ? this->positions_[start + i] : Position{UNKNOWN, UNKNOWN, UNKNOWN};
    }
    chunk_pref(start / CHUNK_LEDS).save(&chunk);
  }
  const Header header{count, CHUNK_LEDS};
  header_pref().save(&header);
  global_preferences->sync();
  ESP_LOGI(TAG, "Saved %u positions", this->known_);
}

void VoxelCloud::clear() {
  this->positions_.assign(this->num_leds_, {UNKNOWN, UNKNOWN, UNKNOWN});
  this->update_bounds_();
}

float VoxelCloud::radius() const {
  const float dx = this->max_.x - this->min_.x, dy = this->max_.y - this->min_.y, dz = this->max_.z - this->min_.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz) / 2;
}

void VoxelCloud::update_bounds_() {
  this->known_ = 0;
  for (uint16_t i = 0; i < this->positions_.size(); i++) {
    if (!this->has_position(i)) {
      continue;
    }
    const Vec3 p = this->position(i);
    if (this->known_ == 0) {
      this->min_ = this->max_ = p;
    } else {
      this->min_ = {std::min(this->min_.x, p.x), std::min(this->min_.y, p.y), std::min(this->min_.z, p.z)};
      this->max_ = {std::max(this->max_.x, p.x), std::max(this->max_.y, p.y), std::max(this->max_.z, p.z)};
    }
    this->known_++;
  }
}

}  // namespace esphome::voxel_cloud
