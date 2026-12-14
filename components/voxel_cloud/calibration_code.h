#pragma once

#include <cstdint>

// Calibration pattern that lets a camera identify every LED by its blinking.
//
// Time is divided into slots of equal length. One cycle has `CYCLE_SLOTS`
// slots and repeats forever:
//
// | Slots | All LEDs                                        |
// |-------|-------------------------------------------------|
// | 4     | On. This is the sync marker.                    |
// | 2     | Off.                                            |
// | 26    | The payload of each LED, Manchester coded.      |
// | 2     | Off.                                            |
//
// The payload is the 12 bit LED index followed by an even parity bit, most
// significant bit first. Each payload bit takes two slots. A 1 is on, off and
// a 0 is off, on. Data never has more than 2 consecutive on slots, so the
// 4 slot sync marker is unique. Its length also gives the slot duration.
namespace voxel_cloud_calibration {

constexpr uint8_t INDEX_BITS = 12;
constexpr uint16_t MAX_LEDS = 1u << INDEX_BITS;
constexpr uint8_t PAYLOAD_BITS = INDEX_BITS + 1;

constexpr uint8_t SYNC_SLOTS = 4;
constexpr uint8_t GAP_SLOTS = 2;
constexpr uint8_t PAYLOAD_SLOTS = PAYLOAD_BITS * 2;
constexpr uint8_t CYCLE_SLOTS = SYNC_SLOTS + GAP_SLOTS + PAYLOAD_SLOTS + GAP_SLOTS;

constexpr uint16_t payload(uint16_t index) {
  uint16_t ones = 0;
  for (uint16_t v = index; v != 0; v >>= 1) {
    ones += v & 1u;
  }
  return static_cast<uint16_t>((index << 1) | (ones & 1u));
}

// Whether the LED at `index` is on during `slot` of the cycle.
constexpr bool led_on(uint16_t index, uint32_t slot) {
  slot %= CYCLE_SLOTS;
  if (slot < SYNC_SLOTS) {
    return true;
  }
  if (slot < SYNC_SLOTS + GAP_SLOTS) {
    return false;
  }
  slot -= SYNC_SLOTS + GAP_SLOTS;
  if (slot >= PAYLOAD_SLOTS || index >= MAX_LEDS) {
    return false;
  }
  const uint8_t bit = PAYLOAD_BITS - 1 - slot / 2;
  const bool value = (payload(index) >> bit) & 1u;
  const bool first_half = slot % 2 == 0;
  return value == first_half;
}

}  // namespace voxel_cloud_calibration
