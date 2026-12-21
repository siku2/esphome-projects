#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

#include "surenet_link.h"

namespace esphome::surenet_hub {

constexpr size_t DEVICE_RECORD_SIZE = 9;

/// Splits a device blob of mac and product type pairs. A trailing partial record is ignored.
inline std::vector<surenet::KnownDevice> decode_devices(const uint8_t *data, size_t size) {
  std::vector<surenet::KnownDevice> devices;
  for (size_t i = 0; i + DEVICE_RECORD_SIZE <= size; i += DEVICE_RECORD_SIZE) {
    surenet::KnownDevice device;
    std::copy_n(data + i, device.mac.size(), device.mac.begin());
    device.product_type = data[i + device.mac.size()];
    devices.push_back(device);
  }
  return devices;
}

inline std::vector<surenet::KnownDevice> decode_devices(const std::vector<uint8_t> &blob) {
  return decode_devices(blob.data(), blob.size());
}

/// An all-zero flap EUI means that no flap is paired.
inline bool has_flap(const surenet::Eui64 &flap_eui) {
  return std::any_of(flap_eui.begin(), flap_eui.end(), [](uint8_t byte) { return byte != 0; });
}

/// The identity as one fixed size record. The first byte is zero when the hub is not provisioned.
using IdentityRecord = std::array<uint8_t, 1 + 8 + 16 + 8 + 2>;

inline IdentityRecord encode_identity(const surenet::HubConfig &hub, const surenet::Eui64 &flap_eui) {
  IdentityRecord record{};
  record[0] = 1;
  auto out = record.begin() + 1;
  out = std::copy(hub.eui.begin(), hub.eui.end(), out);
  out = std::copy(hub.key_mask.begin(), hub.key_mask.end(), out);
  out = std::copy(flap_eui.begin(), flap_eui.end(), out);
  *out++ = static_cast<uint8_t>(hub.pan_id);
  *out = static_cast<uint8_t>(hub.pan_id >> 8);
  return record;
}

inline bool decode_identity(const IdentityRecord &record, surenet::HubConfig &hub, surenet::Eui64 &flap_eui) {
  if (record[0] != 1)
    return false;
  auto in = record.begin() + 1;
  std::copy_n(in, hub.eui.size(), hub.eui.begin());
  in += hub.eui.size();
  std::copy_n(in, hub.key_mask.size(), hub.key_mask.begin());
  in += hub.key_mask.size();
  std::copy_n(in, flap_eui.size(), flap_eui.begin());
  in += flap_eui.size();
  hub.pan_id = static_cast<uint16_t>(in[0] | in[1] << 8);
  return true;
}

/// The device list as one fixed size record. The first byte is the number of devices.
using DeviceListRecord = std::array<uint8_t, 1 + surenet::kMaxDevices * DEVICE_RECORD_SIZE>;

/// Takes the same blob that the hub task sends in a DEVICES event. Devices beyond the capacity are dropped.
inline DeviceListRecord encode_device_list(const std::vector<uint8_t> &blob) {
  DeviceListRecord record{};
  const size_t count = std::min(blob.size() / DEVICE_RECORD_SIZE, surenet::kMaxDevices);
  record[0] = static_cast<uint8_t>(count);
  std::copy_n(blob.begin(), count * DEVICE_RECORD_SIZE, record.begin() + 1);
  return record;
}

inline std::vector<surenet::KnownDevice> decode_device_list(const DeviceListRecord &record) {
  const size_t count = std::min<size_t>(record[0], surenet::kMaxDevices);
  return decode_devices(record.data() + 1, count * DEVICE_RECORD_SIZE);
}

inline std::array<uint8_t, 2> encode_counter(uint16_t counter) {
  return {static_cast<uint8_t>(counter), static_cast<uint8_t>(counter >> 8)};
}

inline uint16_t decode_counter(const std::array<uint8_t, 2> &record) {
  return static_cast<uint16_t>(record[0] | record[1] << 8);
}

}  // namespace esphome::surenet_hub
