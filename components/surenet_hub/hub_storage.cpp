#ifdef USE_ZEPHYR

#include "hub_storage.h"

#include "esphome/core/helpers.h"

namespace esphome::surenet_hub {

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
