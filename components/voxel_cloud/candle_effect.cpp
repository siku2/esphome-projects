#include "candle_effect.h"

#include <algorithm>
#include <cmath>

#include "esphome/core/helpers.h"

namespace esphome::voxel_cloud {

static constexpr float GUST_SPEED = 0.9f;
static constexpr float GUST_WIDTH = 0.8f;
static constexpr float CALM_FLICKER = 0.1f;
static constexpr float CALM_RATE = 0.7f;
static constexpr float GUST_FLICKER = 0.3f;
static constexpr float GUST_RATE = 3.0f;
/// Neighbors closer than this along the wind do not count as downwind.
static constexpr float MIN_STEP_ALONG = 0.005f;
static constexpr uint8_t MAX_REACH_DOWN = 3;
static constexpr float IDLE_SWAY = 0.45f;
static constexpr float IDLE_RATE = 0.35f;
/// Spring that moves the flame toward its target, with some overshoot.
static constexpr float SWAY_OMEGA = 2 * static_cast<float>(M_PI) * 0.6f;
static constexpr float SWAY_DAMPING = 0.35f;
/// Splits a flame across two LEDs. Gamma correction would make an even split look dim.
static constexpr float SPLIT_EXPONENT = 0.4f;
static constexpr float SPLIT_DEAD_ZONE = 0.25f;
static constexpr float BLOWOUT_GUST = 0.85f;
static constexpr float BLOWOUT_RATE = 0.8f;
static constexpr float EMBER_TIME = 1.5f;
static constexpr float FLARE_TIME = 0.6f;

static float uniform(float lo, float hi) { return lo + (hi - lo) * random_float(); }

static float hash(int32_t n) {
  uint32_t h = static_cast<uint32_t>(n) * 0x9E3779B1u;
  h ^= h >> 15;
  h *= 0x85EBCA77u;
  h ^= h >> 13;
  return static_cast<float>(h & 0xFFFF) / 0xFFFF;
}

/// Smooth 1D value noise from 0 to 1.
static float noise(float x) {
  const float f = std::floor(x);
  const float t = x - f;
  const float s = t * t * (3 - 2 * t);
  const auto i = static_cast<int32_t>(f);
  return hash(i) + (hash(i + 1) - hash(i)) * s;
}

/// Candle light that gets redder as it dims.
static Color flame(float level) {
  level = std::clamp(level, 0.0f, 1.0f);
  return Color(static_cast<uint8_t>(255 * level), static_cast<uint8_t>((60 + 100 * level) * level),
               static_cast<uint8_t>((8 + 22 * level) * level));
}

static void light_max(light::AddressableLight &it, int32_t led, Color color) {
  if (led < 0 || led >= it.size()) {
    return;
  }
  const Color old = it[led].get();
  it[led] = Color(std::max(old.r, color.r), std::max(old.g, color.g), std::max(old.b, color.b));
}

float CandleEffect::downwind_(int32_t a, int32_t b) const {
  const int32_t n = this->parent_->size();
  if (a < 0 || b < 0 || a >= n || b >= n || !this->parent_->has_position(a) || !this->parent_->has_position(b)) {
    return NAN;
  }
  const Vec3 p = this->parent_->position(a), q = this->parent_->position(b);
  return (q.x - p.x) * this->dir_x_ + (q.y - p.y) * this->dir_y_;
}

void CandleEffect::reset() {
  this->candles_.clear();
  this->gusts_.clear();
  this->time_ = 0;
  this->next_gust_ = uniform(1, 3);
  this->spawn_fireflies(this->fireflies_);

  // The wind blows along the long horizontal axis, from a random end.
  std::vector<uint16_t> order;
  float mx = 0, my = 0;
  for (uint16_t i = 0; i < this->parent_->size(); i++) {
    if (this->parent_->has_position(i)) {
      order.push_back(i);
      mx += this->parent_->position(i).x;
      my += this->parent_->position(i).y;
    }
  }
  if (order.empty()) {
    return;
  }
  mx /= order.size();
  my /= order.size();
  float sxx = 0, sxy = 0, syy = 0;
  for (const uint16_t i : order) {
    const Vec3 p = this->parent_->position(i);
    sxx += (p.x - mx) * (p.x - mx);
    sxy += (p.x - mx) * (p.y - my);
    syy += (p.y - my) * (p.y - my);
  }
  const float angle = 0.5f * std::atan2(2 * sxy, sxx - syy) + (random_float() < 0.5f ? static_cast<float>(M_PI) : 0);
  this->dir_x_ = std::cos(angle);
  this->dir_y_ = std::sin(angle);
  this->start_ = INFINITY;
  this->end_ = -INFINITY;
  for (const uint16_t i : order) {
    const Vec3 p = this->parent_->position(i);
    const float along = p.x * this->dir_x_ + p.y * this->dir_y_;
    this->start_ = std::min(this->start_, along);
    this->end_ = std::max(this->end_, along);
  }

  for (size_t i = order.size(); i > 1; i--) {
    std::swap(order[i - 1], order[random_uint32() % i]);
  }
  const float min_d2 = this->spacing_ * this->spacing_;
  for (const uint16_t led : order) {
    if (this->candles_.size() >= this->count_) {
      break;
    }
    const Vec3 p = this->parent_->position(led);
    const bool free = std::none_of(this->candles_.begin(), this->candles_.end(), [&](const Candle &c) {
      const Vec3 q = this->parent_->position(c.led);
      const float dx = q.x - p.x, dy = q.y - p.y, dz = q.z - p.z;
      return dx * dx + dy * dy + dz * dz < min_d2;
    });
    if (!free) {
      continue;
    }
    // The flame needs at least one strip neighbor downwind to be blown onto.
    const int8_t down = this->downwind_(led, led + 1) > this->downwind_(led, led - 1) ? 1 : -1;
    uint8_t reach = 0;
    while (reach<MAX_REACH_DOWN &&this->downwind_(led + down * reach, led + down * (reach + 1))> MIN_STEP_ALONG) {
      reach++;
    }
    if (reach == 0) {
      continue;
    }
    const uint8_t reach_up = std::isnan(this->downwind_(led, led - down)) ? 0 : 1;
    const float along = p.x * this->dir_x_ + p.y * this->dir_y_;
    this->candles_.push_back(
        {led, down, reach, reach_up, 0, 0, along, uniform(0, 1000), -1, 0, uniform(0, FLARE_TIME)});
  }
}

void CandleEffect::step(light::AddressableLight &it, float dt) {
  this->step_fireflies(it, dt);
  this->time_ += dt;
  this->next_gust_ -= dt;
  if (this->next_gust_ <= 0) {
    this->next_gust_ = uniform(3, 9);
    this->gusts_.push_back({this->start_ - 2 * GUST_WIDTH, uniform(0.4f, 1.0f)});
  }
  for (auto &g : this->gusts_) {
    g.along += GUST_SPEED * dt;
  }
  this->gusts_.erase(std::remove_if(this->gusts_.begin(), this->gusts_.end(),
                                    [&](const Gust &g) { return g.along > this->end_ + 2 * GUST_WIDTH; }),
                     this->gusts_.end());

  for (auto &c : this->candles_) {
    float gust = 0;
    for (const auto &g : this->gusts_) {
      const float d = (c.along - g.along) / GUST_WIDTH;
      gust = std::max(gust, g.strength * std::exp(-d * d));
    }

    if (c.out_age >= 0) {
      c.out_age += dt;
      if (c.out_age < EMBER_TIME) {
        const float e = 1 - c.out_age / EMBER_TIME;
        light_max(it, c.led, Color(static_cast<uint8_t>(70 * e * e), static_cast<uint8_t>(8 * e * e), 0));
      }
      if (c.out_age >= c.relight) {
        c.out_age = -1;
        c.lit_age = 0;
        c.offset = 0;
        c.speed = 0;
      }
      continue;
    }
    c.lit_age += dt;
    if (gust > BLOWOUT_GUST && c.lit_age > 3 && random_float() < BLOWOUT_RATE * dt) {
      c.out_age = 0;
      c.relight = uniform(4, 10);
      continue;
    }

    const float calm = CALM_FLICKER * (noise(this->time_ * CALM_RATE + c.seed) - 0.5f);
    const float turb = noise(this->time_ * GUST_RATE + c.seed * 3);
    float level = 0.8f + calm - gust * GUST_FLICKER * turb;
    if (c.lit_age < FLARE_TIME) {
      level += 0.3f * (1 - c.lit_age / FLARE_TIME);
    }

    // The flame always sways a little. A gust pushes it downwind along the strip, and
    // the spring lets it swing back past its rest position when the gust is gone.
    const float idle = IDLE_SWAY * (2 * noise(this->time_ * IDLE_RATE + c.seed * 5) - 1);
    const float target = idle + gust * c.reach_down;
    c.speed += (SWAY_OMEGA * SWAY_OMEGA * (target - c.offset) - 2 * SWAY_DAMPING * SWAY_OMEGA * c.speed) * dt;
    c.offset += c.speed * dt;
    if (c.offset < -c.reach_up || c.offset > c.reach_down) {
      c.offset = std::clamp(c.offset, -static_cast<float>(c.reach_up), static_cast<float>(c.reach_down));
      c.speed = 0;
    }
    const float base = std::floor(c.offset);
    // The flame stays on one LED near it and only fades over in the middle.
    const float frac = std::clamp((c.offset - base - SPLIT_DEAD_ZONE) / (1 - 2 * SPLIT_DEAD_ZONE), 0.0f, 1.0f);
    const int32_t first = c.led + c.downwind * static_cast<int32_t>(base);
    if (frac < 1) {
      light_max(it, first, flame(level * std::pow(1 - frac, SPLIT_EXPONENT)));
    }
    if (frac > 0) {
      light_max(it, first + c.downwind, flame(level * std::pow(frac, SPLIT_EXPONENT)));
    }
  }
}

}  // namespace esphome::voxel_cloud
