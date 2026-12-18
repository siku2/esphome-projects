#pragma once

#if defined(USE_ESP32) || defined(USE_ZEPHYR)

#include <cstdint>
#include <string>
#include <vector>

#include "surenet_link.h"

namespace esphome::surenet_hub {

struct StoredProvisioning {
  surenet::HubConfig hub;
  surenet::Eui64 flap_eui{};
  uint16_t hub_counter{0};
  std::vector<surenet::KnownDevice> devices;
};

/// Reads the stored identity. Returns false when the hub is not provisioned.
bool load_provisioning(StoredProvisioning &out);
/// Replaces everything that is stored. The EUIs are in air order.
bool store_provisioning(const StoredProvisioning &in);
bool clear_provisioning();
bool store_flap_eui(const surenet::Eui64 &flap_eui);
bool store_devices(const std::vector<uint8_t> &blob);
bool store_counter(uint16_t counter);

/// Converts "0011223344556677" to bytes. Returns false on a wrong length or a non hex character.
bool parse_hex_bytes(const std::string &text, uint8_t *out, size_t length);

}  // namespace esphome::surenet_hub

#endif
