#ifdef USE_HOST

#include "ddp_light.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::voxel_cloud {

static const char *const TAG = "voxel_cloud.ddp";

// DDP header: flags, sequence, data type, destination id, offset (BE32), length (BE16).
static constexpr size_t HEADER_SIZE = 10;
static constexpr uint8_t FLAGS_VERSION_1 = 0x40;
static constexpr uint8_t FLAG_PUSH = 0x01;
static constexpr uint8_t TYPE_RGB24 = 0x0B;
static constexpr uint8_t ID_DISPLAY = 1;
static constexpr size_t MAX_PAYLOAD = 1440;

void DdpLightOutput::setup() {
  RAMAllocator<uint8_t> allocator;
  if (!this->internal_accessor_.allocate(allocator, this->num_leds_)) {
    this->mark_failed(LOG_STR(ESP_LOG_MSG_ALLOC_FAIL));
    return;
  }
  this->accessor_ = &this->internal_accessor_;
  this->socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (this->socket_ < 0) {
    this->mark_failed(LOG_STR("Socket creation failed"));
    return;
  }
  this->last_refresh_ = micros() - this->max_refresh_rate_;
}

void DdpLightOutput::write_state(light::LightState *state) {
  if (this->throttle_show_(micros(), this->last_refresh_, this->max_refresh_rate_)) {
    return;
  }
  this->last_refresh_ = micros();
  this->mark_shown_();

  sockaddr_in dest{};
  dest.sin_family = AF_INET;
  dest.sin_port = htons(this->port_);
  inet_pton(AF_INET, this->address_.c_str(), &dest.sin_addr);

  const size_t total = static_cast<size_t>(this->num_leds_) * 3;
  uint8_t packet[HEADER_SIZE + MAX_PAYLOAD];
  this->sequence_ = this->sequence_ % 15 + 1;
  for (size_t sent = 0; sent < total;) {
    const size_t len = std::min(MAX_PAYLOAD, total - sent);
    const uint32_t offset = this->offset_ * 3 + sent;
    const bool last = sent + len == total;
    packet[0] = FLAGS_VERSION_1 | (last ? FLAG_PUSH : 0);
    packet[1] = this->sequence_;
    packet[2] = TYPE_RGB24;
    packet[3] = ID_DISPLAY;
    packet[4] = offset >> 24;
    packet[5] = offset >> 16;
    packet[6] = offset >> 8;
    packet[7] = offset;
    packet[8] = len >> 8;
    packet[9] = len;
    std::memcpy(packet + HEADER_SIZE, this->internal_accessor_.color_data + sent, len);
    ::sendto(this->socket_, packet, HEADER_SIZE + len, 0, reinterpret_cast<sockaddr *>(&dest), sizeof(dest));
    sent += len;
  }
}

void DdpLightOutput::dump_config() {
  ESP_LOGCONFIG(TAG,
                "DDP light:\n"
                "  LEDs: %u\n"
                "  Offset: %u\n"
                "  Target: %s:%u",
                this->num_leds_, (unsigned) this->offset_, this->address_.c_str(), this->port_);
}

}  // namespace esphome::voxel_cloud

#endif  // USE_HOST
