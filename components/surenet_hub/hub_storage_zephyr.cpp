#ifdef USE_ZEPHYR

#include "hub_storage.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"
#include "hub_records.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub.storage";

namespace {

ESPPreferenceObject &identity_pref() {
  static ESPPreferenceObject pref =
      global_preferences->make_preference(sizeof(IdentityRecord), fnv1_hash("surenet_hub.identity"));
  return pref;
}

ESPPreferenceObject &devices_pref() {
  static ESPPreferenceObject pref =
      global_preferences->make_preference(sizeof(DeviceListRecord), fnv1_hash("surenet_hub.devices"));
  return pref;
}

ESPPreferenceObject &counter_pref() {
  static ESPPreferenceObject pref = global_preferences->make_preference(2, fnv1_hash("surenet_hub.counter"));
  return pref;
}

bool write(ESPPreferenceObject &pref, const uint8_t *data, size_t length) {
  if (!pref.save(data, length) || !global_preferences->sync()) {
    ESP_LOGE(TAG, "Settings write failed");
    return false;
  }
  return true;
}

}  // namespace

bool load_provisioning(StoredProvisioning &out) {
  IdentityRecord identity{};
  StoredProvisioning stored;
  if (!identity_pref().load(identity.data(), identity.size()) ||
      !decode_identity(identity, stored.hub, stored.flap_eui))
    return false;
  std::array<uint8_t, 2> counter{};
  if (counter_pref().load(counter.data(), counter.size()))
    stored.hub_counter = decode_counter(counter);
  DeviceListRecord devices{};
  if (devices_pref().load(devices.data(), devices.size()))
    stored.devices = decode_device_list(devices);
  out = std::move(stored);
  return true;
}

bool store_provisioning(const StoredProvisioning &in) {
  const IdentityRecord identity = encode_identity(in.hub, in.flap_eui);
  const auto counter = encode_counter(in.hub_counter);
  const DeviceListRecord devices{};
  return write(devices_pref(), devices.data(), devices.size()) &&
         identity_pref().save(identity.data(), identity.size()) && counter_pref().save(counter.data(), counter.size());
}

bool clear_provisioning() {
  const IdentityRecord identity{};
  const auto counter = encode_counter(0);
  const DeviceListRecord devices{};
  return identity_pref().save(identity.data(), identity.size()) &&
         counter_pref().save(counter.data(), counter.size()) && write(devices_pref(), devices.data(), devices.size());
}

bool store_flap_eui(const surenet::Eui64 &flap_eui) {
  IdentityRecord identity{};
  StoredProvisioning stored;
  if (!identity_pref().load(identity.data(), identity.size()) ||
      !decode_identity(identity, stored.hub, stored.flap_eui))
    return false;
  identity = encode_identity(stored.hub, flap_eui);
  return write(identity_pref(), identity.data(), identity.size());
}

bool store_devices(const std::vector<uint8_t> &blob) {
  const DeviceListRecord devices = encode_device_list(blob);
  return write(devices_pref(), devices.data(), devices.size());
}

bool store_counter(uint16_t counter) {
  const auto record = encode_counter(counter);
  return write(counter_pref(), record.data(), record.size());
}

}  // namespace esphome::surenet_hub

#endif
