#include "spatial_effects.h"

#include <cmath>

#include "esphome/components/light/esp_hsv_color.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

namespace esphome::voxel_cloud {

static constexpr uint32_t FRAME_MS = 20;

static float dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static float distance(const Vec3 &a, const Vec3 &b) {
  const Vec3 d{a.x - b.x, a.y - b.y, a.z - b.z};
  return std::sqrt(dot(d, d));
}

/// 1 on the surface, falling smoothly to 0 at `thickness` away from it.
static float shell(float distance, float thickness) {
  const float x = std::fabs(distance) / thickness;
  if (x >= 1) {
    return 0;
  }
  const float s = 1 - x;
  return s * s * (3 - 2 * s);
}

void SpatialEffect::start() {
  AddressableLightEffect::start();
  this->start_ms_ = millis();
  this->last_frame_ms_ = this->start_ms_ - FRAME_MS;
  this->last_pass_ = UINT32_MAX;
}

void SpatialEffect::apply(light::AddressableLight &it, const Color &current_color) {
  const uint32_t now = millis();
  if (now - this->last_frame_ms_ < FRAME_MS) {
    return;
  }
  this->last_frame_ms_ = now;
  const uint32_t elapsed = now - this->start_ms_;
  this->begin_frame(static_cast<float>(elapsed % this->period_ms_) / this->period_ms_, elapsed / this->period_ms_);

  for (int32_t i = 0; i < it.size(); i++) {
    const auto index = static_cast<uint16_t>(i);
    it[i] = this->parent_->has_position(index) ? this->color_pixel(this->parent_->position(index), current_color)
                                               : Color::BLACK;
  }
  it.schedule_show();
}

Color SpatialEffect::color_pixel(const Vec3 &p, const Color &base) {
  const float value = this->intensity(p);
  return value <= 0 ? Color::BLACK : base * static_cast<uint8_t>(value * 255);
}

Color GradientEffect::color_pixel(const Vec3 &p, const Color &base) {
  const Vec3 lo = this->parent_->min(), hi = this->parent_->max();
  const float height = hi.z - lo.z;
  const float t = height > 0 ? (p.z - lo.z) / height : 0;
  float hue = t * this->bands_ - this->phase_;
  hue -= std::floor(hue);
  return light::ESPHSVColor(static_cast<uint8_t>(hue * 255), 255, 255).to_rgb();
}

void PlaneEffect::begin_frame(float phase, uint32_t pass) {
  if (pass != this->last_pass_) {
    this->last_pass_ = pass;
    // Uniform random direction on the unit sphere.
    const float z = random_float() * 2 - 1;
    const float a = random_float() * 2 * M_PI;
    const float r = std::sqrt(1 - z * z);
    this->normal_ = {r * std::cos(a), r * std::sin(a), z};
  }
  const float reach = this->parent_->radius() + this->thickness_;
  this->offset_ = dot(this->normal_, this->parent_->center()) - reach + 2 * reach * phase;
}

float PlaneEffect::intensity(const Vec3 &p) { return shell(dot(this->normal_, p) - this->offset_, this->thickness_); }

void RippleEffect::begin_frame(float phase, uint32_t pass) {
  if (pass != this->last_pass_ && this->parent_->known() > 0) {
    this->last_pass_ = pass;
    for (int tries = 0; tries < 100; tries++) {
      const auto index = static_cast<uint16_t>(random_uint32() % this->parent_->size());
      if (this->parent_->has_position(index)) {
        this->origin_ = this->parent_->position(index);
        break;
      }
    }
  }
  this->radius_ = phase * (2 * this->parent_->radius() + this->thickness_);
}

float RippleEffect::intensity(const Vec3 &p) {
  return shell(distance(p, this->origin_) - this->radius_, this->thickness_);
}

}  // namespace esphome::voxel_cloud
