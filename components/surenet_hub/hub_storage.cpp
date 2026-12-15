#ifdef USE_ESP32

#include "hub_storage.h"

#include <nvs.h>

#include <algorithm>

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub.storage";
static const char *const NAMESPACE = "surenet_hub";
static const char *const KEY_HUB_EUI = "hub_eui";
static const char *const KEY_PAN_ID = "pan_id";
static const char *const KEY_KEY_MASK = "key_mask";
static const char *const KEY_FLAP_EUI = "flap_eui";
static const char *const KEY_COUNTER = "counter";
static const char *const KEY_DEVICES = "devices";
static constexpr size_t DEVICE_RECORD_SIZE = 9;

namespace {

template<size_t N> bool read_array(nvs_handle_t handle, const char *key, std::array<uint8_t, N> &out) {
  size_t length = N;
  return nvs_get_blob(handle, key, out.data(), &length) == ESP_OK && length == N;
}

std::vector<surenet::KnownDevice> decode_devices(const std::vector<uint8_t> &blob) {
  std::vector<surenet::KnownDevice> devices;
  for (size_t i = 0; i + DEVICE_RECORD_SIZE <= blob.size(); i += DEVICE_RECORD_SIZE) {
    surenet::KnownDevice device;
    std::copy_n(blob.begin() + i, device.mac.size(), device.mac.begin());
    device.product_type = blob[i + device.mac.size()];
    devices.push_back(device);
  }
  return devices;
}

bool finish(nvs_handle_t handle, esp_err_t err) {
  if (err == ESP_OK)
    err = nvs_commit(handle);
  nvs_close(handle);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "NVS write failed: %s", esp_err_to_name(err));
  return err == ESP_OK;
}

}  // namespace

bool load_provisioning(StoredProvisioning &out) {
  nvs_handle_t handle;
  if (nvs_open(NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
    return false;
  StoredProvisioning stored;
  bool ok = read_array(handle, KEY_HUB_EUI, stored.hub.eui) && read_array(handle, KEY_KEY_MASK, stored.hub.key_mask) &&
            read_array(handle, KEY_FLAP_EUI, stored.flap_eui) &&
            nvs_get_u16(handle, KEY_PAN_ID, &stored.hub.pan_id) == ESP_OK;
  if (ok) {
    nvs_get_u16(handle, KEY_COUNTER, &stored.hub_counter);
    size_t length = 0;
    if (nvs_get_blob(handle, KEY_DEVICES, nullptr, &length) == ESP_OK && length > 0) {
      std::vector<uint8_t> blob(length);
      if (nvs_get_blob(handle, KEY_DEVICES, blob.data(), &length) == ESP_OK)
        stored.devices = decode_devices(blob);
    }
    out = std::move(stored);
  }
  nvs_close(handle);
  return ok;
}

bool store_provisioning(const StoredProvisioning &in) {
  nvs_handle_t handle;
  if (nvs_open(NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
    ESP_LOGE(TAG, "Failed to open NVS");
    return false;
  }
  esp_err_t err = nvs_erase_all(handle);
  if (err == ESP_OK)
    err = nvs_set_blob(handle, KEY_HUB_EUI, in.hub.eui.data(), in.hub.eui.size());
  if (err == ESP_OK)
    err = nvs_set_u16(handle, KEY_PAN_ID, in.hub.pan_id);
  if (err == ESP_OK)
    err = nvs_set_blob(handle, KEY_KEY_MASK, in.hub.key_mask.data(), in.hub.key_mask.size());
  if (err == ESP_OK)
    err = nvs_set_blob(handle, KEY_FLAP_EUI, in.flap_eui.data(), in.flap_eui.size());
  if (err == ESP_OK)
    err = nvs_set_u16(handle, KEY_COUNTER, in.hub_counter);
  return finish(handle, err);
}

bool clear_provisioning() {
  nvs_handle_t handle;
  if (nvs_open(NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
    ESP_LOGE(TAG, "Failed to open NVS");
    return false;
  }
  return finish(handle, nvs_erase_all(handle));
}

bool store_devices(const std::vector<uint8_t> &blob) {
  nvs_handle_t handle;
  if (nvs_open(NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
    return false;
  return finish(handle, nvs_set_blob(handle, KEY_DEVICES, blob.data(), blob.size()));
}

bool store_counter(uint16_t counter) {
  nvs_handle_t handle;
  if (nvs_open(NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
    return false;
  return finish(handle, nvs_set_u16(handle, KEY_COUNTER, counter));
}

bool parse_hex_bytes(const std::string &text, uint8_t *out, size_t length) {
  if (text.size() != length * 2)
    return false;
  for (size_t i = 0; i < length; i++) {
    const uint8_t high = parse_hex_char(text[2 * i]);
    const uint8_t low = parse_hex_char(text[2 * i + 1]);
    if (high == INVALID_HEX_CHAR || low == INVALID_HEX_CHAR)
      return false;
    out[i] = static_cast<uint8_t>(high << 4 | low);
  }
  return true;
}

}  // namespace esphome::surenet_hub

#endif
