#include "particle_effects.h"

#include <algorithm>
#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

namespace esphome::voxel_cloud {

static constexpr uint32_t FRAME_MS = 20;
static constexpr float MAX_DT = 0.1f;
static constexpr float GRID_CELL = 0.2f;
static constexpr int MAX_CELLS = 4096;

static Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static Vec3 operator*(const Vec3 &a, float s) { return {a.x * s, a.y * s, a.z * s}; }

static float uniform(float lo, float hi) { return lo + (hi - lo) * random_float(); }

/// Standard normal distribution, Box-Muller.
static float gauss() {
  const float u = std::max(random_float(), 1e-6f);
  return std::sqrt(-2 * std::log(u)) * std::cos(2 * static_cast<float>(M_PI) * random_float());
}

static Vec3 gauss3(float sigma) { return {gauss() * sigma, gauss() * sigma, gauss() * sigma}; }

static Color scaled(Color c, float level) { return c * static_cast<uint8_t>(std::clamp(level, 0.0f, 1.0f) * 255); }

void LedGrid::build(const VoxelCloud &cloud, float cell) {
  this->cloud_ = &cloud;
  this->origin_ = cloud.min();
  const Vec3 hi = cloud.max();
  const Vec3 extent{hi.x - this->origin_.x, hi.y - this->origin_.y, hi.z - this->origin_.z};
  for (;;) {
    this->nx_ = static_cast<int>(extent.x / cell) + 1;
    this->ny_ = static_cast<int>(extent.y / cell) + 1;
    this->nz_ = static_cast<int>(extent.z / cell) + 1;
    if (this->nx_ * this->ny_ * this->nz_ <= MAX_CELLS) {
      break;
    }
    cell *= 1.25f;
  }
  this->cell_ = cell;

  const int cells = this->nx_ * this->ny_ * this->nz_;
  this->start_.assign(cells + 1, 0);
  std::vector<int> cell_of(cloud.size(), -1);
  for (uint16_t i = 0; i < cloud.size(); i++) {
    if (cloud.has_position(i)) {
      const Vec3 p = cloud.position(i);
      cell_of[i] = this->cell_index_(this->coord_(p.x, this->origin_.x, this->nx_),
                                     this->coord_(p.y, this->origin_.y, this->ny_),
                                     this->coord_(p.z, this->origin_.z, this->nz_));
      this->start_[cell_of[i] + 1]++;
    }
  }
  for (int c = 0; c < cells; c++) {
    this->start_[c + 1] += this->start_[c];
  }
  this->items_.assign(this->start_[cells], 0);
  std::vector<uint16_t> fill(this->start_.begin(), this->start_.end() - 1);
  for (uint16_t i = 0; i < cloud.size(); i++) {
    if (cell_of[i] >= 0) {
      this->items_[fill[cell_of[i]]++] = i;
    }
  }
}

int LedGrid::coord_(float v, float origin, int n) const {
  return std::clamp(static_cast<int>(std::floor((v - origin) / this->cell_)), 0, n - 1);
}

int32_t LedGrid::nearest(const Vec3 &p, float reach) const {
  if (this->cloud_ == nullptr || this->items_.empty()) {
    return -1;
  }
  const int cx = this->coord_(p.x, this->origin_.x, this->nx_);
  const int cy = this->coord_(p.y, this->origin_.y, this->ny_);
  const int cz = this->coord_(p.z, this->origin_.z, this->nz_);
  int32_t best = -1;
  float best_d2 = reach * reach;
  for (int z = std::max(cz - 1, 0); z <= std::min(cz + 1, this->nz_ - 1); z++) {
    for (int y = std::max(cy - 1, 0); y <= std::min(cy + 1, this->ny_ - 1); y++) {
      for (int x = std::max(cx - 1, 0); x <= std::min(cx + 1, this->nx_ - 1); x++) {
        const int c = this->cell_index_(x, y, z);
        for (uint16_t k = this->start_[c]; k < this->start_[c + 1]; k++) {
          const Vec3 q = this->cloud_->position(this->items_[k]);
          const float dx = q.x - p.x, dy = q.y - p.y, dz = q.z - p.z;
          const float d2 = dx * dx + dy * dy + dz * dz;
          if (d2 < best_d2) {
            best_d2 = d2;
            best = this->items_[k];
          }
        }
      }
    }
  }
  return best;
}

void ParticleEffect::start() {
  AddressableLightEffect::start();
  this->grid_.build(*this->parent_, GRID_CELL);
  this->last_frame_ms_ = millis() - FRAME_MS;
  this->reset();
}

void ParticleEffect::apply(light::AddressableLight &it, const Color &current_color) {
  const uint32_t now = millis();
  if (now - this->last_frame_ms_ < FRAME_MS) {
    return;
  }
  const float dt = std::min((now - this->last_frame_ms_) / 1000.0f, MAX_DT);
  this->last_frame_ms_ = now;
  it.all() = Color::BLACK;
  if (this->parent_->known() > 0) {
    this->step(it, dt);
  }
  it.schedule_show();
}

/// Keeps the brighter value of every channel.
static void light_max(light::AddressableLight &it, int32_t led, Color color) {
  if (led < 0 || led >= it.size()) {
    return;
  }
  const Color old = it[led].get();
  it[led] = Color(std::max(old.r, color.r), std::max(old.g, color.g), std::max(old.b, color.b));
}

void ParticleEffect::light_nearest(light::AddressableLight &it, const Vec3 &p, float reach, Color color) {
  light_max(it, this->grid_.nearest(p, reach), color);
}

int32_t ParticleEffect::random_led(float min_z) const {
  for (int tries = 0; tries < 200; tries++) {
    const auto index = static_cast<uint16_t>(random_uint32() % this->parent_->size());
    if (this->parent_->has_position(index) && this->parent_->position(index).z >= min_z) {
      return index;
    }
  }
  return -1;
}

static constexpr uint32_t FIREFLIES = 30;
static constexpr float FIREFLY_SPEED = 0.25f;
static constexpr float FIREFLY_FLASH = 0.8f;
static constexpr float FIREFLY_REACH = 0.2f;
static const Color FIREFLY_COLOR(170, 255, 30);

void FirefliesEffect::reset() { this->spawn_fireflies(FIREFLIES); }

void FirefliesEffect::step(light::AddressableLight &it, float dt) { this->step_fireflies(it, dt); }

void ParticleEffect::spawn_fireflies(uint32_t count) {
  this->flies_.clear();
  for (uint32_t n = 0; n < count; n++) {
    const int32_t led = this->random_led(-INFINITY);
    const Vec3 p = led >= 0 ? this->parent_->position(led) : this->parent_->center();
    this->flies_.push_back({p, gauss3(FIREFLY_SPEED), uniform(0, 3), FIREFLY_FLASH, -1});
  }
}

void ParticleEffect::step_fireflies(light::AddressableLight &it, float dt) {
  const Vec3 lo = this->parent_->min(), hi = this->parent_->max();
  for (auto &f : this->flies_) {
    f.v = f.v + gauss3(0.6f) * dt + f.v * (-0.3f * dt);
    f.p = f.p + f.v * dt;
    float *p[] = {&f.p.x, &f.p.y, &f.p.z};
    float *v[] = {&f.v.x, &f.v.y, &f.v.z};
    const float l[] = {lo.x, lo.y, lo.z};
    const float h[] = {hi.x, hi.y, hi.z};
    for (int a = 0; a < 3; a++) {
      if (*p[a] < l[a] || *p[a] > h[a]) {
        *v[a] = -*v[a];
        *p[a] = std::clamp(*p[a], l[a], h[a]);
      }
    }

    f.age += dt;
    f.rest -= dt;
    if (f.rest <= 0) {
      const int32_t led = this->grid_.nearest(f.p, FIREFLY_REACH);
      if (led >= 0) {
        f.led = led;
        f.age = 0;
        f.rest = uniform(1.5f, 4.0f);
      }
    }
    if (f.age < FIREFLY_FLASH) {
      const float s = std::sin(static_cast<float>(M_PI) * f.age / FIREFLY_FLASH);
      light_max(it, f.led, scaled(FIREFLY_COLOR, s * s));
    }
  }
}

static constexpr float ROCKET_SPEED = 1.6f;
static constexpr float SPARK_LIFE = 1.8f;
static constexpr float SPARK_DRAG = 1.2f;
static constexpr float SPARK_GRAVITY = 0.6f;
static constexpr float SPARK_REACH = 0.2f;
static constexpr uint32_t SPARKS_PER_BURST = 160;
static constexpr uint32_t MAX_SPARKS = 3 * SPARKS_PER_BURST;
static const Color ROCKET_COLOR(255, 180, 80);
static const Color BURST_COLORS[] = {Color(255, 40, 0),  Color(255, 200, 0), Color(40, 255, 80),
                                     Color(0, 140, 255), Color(200, 0, 255), Color(255, 40, 0)};

static Color burst_color(float t) {
  const float x = t * (std::size(BURST_COLORS) - 1);
  const auto i = std::min(static_cast<size_t>(x), std::size(BURST_COLORS) - 2);
  return BURST_COLORS[i].gradient(BURST_COLORS[i + 1], static_cast<uint8_t>((x - i) * 255));
}

void FireworksEffect::reset() {
  this->rockets_.clear();
  this->sparks_.clear();
  this->sparks_.reserve(MAX_SPARKS);
  this->next_launch_ = 0;
}

void FireworksEffect::burst_(const Vec3 &p) {
  const Color color = burst_color(random_float());
  for (uint32_t n = 0; n < SPARKS_PER_BURST && this->sparks_.size() < MAX_SPARKS; n++) {
    Vec3 d = gauss3(1);
    const float len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    d = d * (uniform(0.7f, 1.0f) / std::max(len, 1e-6f));
    this->sparks_.push_back({p, d, 0, color});
  }
}

void FireworksEffect::step(light::AddressableLight &it, float dt) {
  const Vec3 lo = this->parent_->min(), hi = this->parent_->max();
  this->next_launch_ -= dt;
  if (this->next_launch_ <= 0) {
    this->next_launch_ = uniform(1.5f, 3.0f);
    const int32_t led = this->random_led(lo.z + 0.4f * (hi.z - lo.z));
    if (led >= 0) {
      const Vec3 target = this->parent_->position(led);
      this->rockets_.push_back({{target.x, target.y, lo.z}, target.z});
    }
  }

  for (auto r = this->rockets_.begin(); r != this->rockets_.end();) {
    r->p.z += ROCKET_SPEED * dt;
    if (r->p.z >= r->top) {
      this->burst_(r->p);
      r = this->rockets_.erase(r);
    } else {
      this->light_nearest(it, r->p, SPARK_REACH, ROCKET_COLOR);
      ++r;
    }
  }

  auto alive = this->sparks_.begin();
  for (auto &s : this->sparks_) {
    s.v = s.v * (1 - SPARK_DRAG * dt);
    s.v.z -= SPARK_GRAVITY * dt;
    s.p = s.p + s.v * dt;
    s.age += dt;
    if (s.age >= SPARK_LIFE) {
      continue;
    }
    *alive++ = s;
    if (s.age > 1.0f && random_float() < 0.4f) {
      continue;
    }
    this->light_nearest(it, s.p, SPARK_REACH, scaled(s.color, std::pow(1 - s.age / SPARK_LIFE, 1.5f)));
  }
  this->sparks_.erase(alive, this->sparks_.end());
}

static constexpr float BOLT_REACH = 0.12f;
static constexpr float BOLT_SAMPLE = 0.03f;
static constexpr float BOLT_JITTER = 0.1f;
static constexpr float BOLT_PULL = 0.2f;
static constexpr uint32_t BRANCH_SEGMENTS = 4;
static constexpr float BRANCH_CHANCE = 0.35f;
static const Color BOLT_COLOR(190, 200, 255);

struct Flash {
  float start;
  float length;
  float peak;
  bool decay;
};
static constexpr Flash FLASHES[] = {{0, 0.08f, 1.0f, false}, {0.14f, 0.06f, 0.8f, false}, {0.26f, 0.5f, 0.9f, true}};

void LightningEffect::reset() {
  this->bolt_.clear();
  this->age_ = 10;
  this->next_strike_ = 1;
}

void LightningEffect::trace_(const Vec3 &from, const Vec3 &to) {
  const Vec3 d{to.x - from.x, to.y - from.y, to.z - from.z};
  const int n = std::max(1, static_cast<int>(std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z) / BOLT_SAMPLE));
  for (int k = 1; k <= n; k++) {
    const int32_t led = this->grid_.nearest(from + d * (static_cast<float>(k) / n), BOLT_REACH);
    if (led >= 0 && std::find(this->bolt_.begin(), this->bolt_.end(), led) == this->bolt_.end()) {
      this->bolt_.push_back(led);
    }
  }
}

void LightningEffect::path_(Vec3 p, uint32_t segments, float drift_x, float drift_y) {
  const Vec3 lo = this->parent_->min(), hi = this->parent_->max();
  const float cx = (lo.x + hi.x) / 2, cy = (lo.y + hi.y) / 2;
  for (uint32_t n = 0; n < segments && p.z > lo.z; n++) {
    const Vec3 next{p.x + drift_x + BOLT_PULL * (cx - p.x) + gauss() * BOLT_JITTER,
                    p.y + drift_y + BOLT_PULL * (cy - p.y) + gauss() * BOLT_JITTER, p.z - uniform(0.06f, 0.18f)};
    this->trace_(p, next);
    if (segments > BRANCH_SEGMENTS && random_float() < BRANCH_CHANCE) {
      const float a = uniform(0, 2 * static_cast<float>(M_PI));
      this->branches_.push_back({next, std::cos(a) * 0.1f, std::sin(a) * 0.1f});
    }
    p = next;
  }
}

void LightningEffect::step(light::AddressableLight &it, float dt) {
  this->age_ += dt;
  this->next_strike_ -= dt;
  if (this->next_strike_ <= 0) {
    this->next_strike_ = uniform(3, 7);
    this->age_ = 0;
    this->bolt_.clear();
    const Vec3 lo = this->parent_->min(), hi = this->parent_->max();
    const int32_t start = this->random_led(hi.z - 0.15f * (hi.z - lo.z));
    if (start >= 0) {
      this->branches_.clear();
      this->path_(this->parent_->position(start), UINT32_MAX, 0, 0);
      for (const auto &b : this->branches_) {
        this->path_(b.p, BRANCH_SEGMENTS, b.drift_x, b.drift_y);
      }
    }
  }

  float level = 0;
  for (const auto &f : FLASHES) {
    if (this->age_ >= f.start && this->age_ < f.start + f.length) {
      const float x = (this->age_ - f.start) / f.length;
      level = std::max(level, f.decay ? f.peak * (1 - x) * (1 - x) : f.peak);
    }
  }
  if (level <= 0) {
    return;
  }
  const Color c = scaled(BOLT_COLOR, level);
  for (const uint16_t i : this->bolt_) {
    if (i < it.size()) {
      it[i] = c;
    }
  }
}

}  // namespace esphome::voxel_cloud
