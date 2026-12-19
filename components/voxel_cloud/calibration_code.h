#pragma once

#include <cstdint>

// Calibration pattern that lets a camera identify every LED by its blinking.
//
// Time is divided into slots of equal length. One cycle has `CYCLE_SLOTS`
// slots and repeats forever:
//
// | Slots | Even LEDs | Odd LEDs |
// |-------|-----------|----------|
// | 4     | On        | Off      |
// | 4     | Off       | On       |
// | 32    | Codeword  | Codeword XOR `ODD_MASK` |
//
// The codeword is the 11 bit LED index as an extended Hamming [16,11] code,
// sent as 16 Manchester coded bits. A 1 is on, off and a 0 is off, on.
//
// Data never has more than 2 equal slots in a row, so the 4 slot runs of the
// sync are unique. They also tell even and odd LEDs apart. Odd LEDs invert all
// codeword bits except position 15, which holds the index LSB. That way about
// half of the LEDs are on in every slot and the total brightness stays constant.
//
// Codeword bit `p` is Hamming position `p`. Position 0 is the overall parity.
// Positions 1, 2, 4 and 8 are parity bits. The index bits fill the other
// positions in ascending order, most significant bit first. Bits are sent
// from position 0 to 15.
namespace voxel_cloud_calibration {

constexpr uint8_t INDEX_BITS = 11;
constexpr uint16_t MAX_LEDS = 1u << INDEX_BITS;
constexpr uint8_t CODE_BITS = 16;
constexpr uint16_t ODD_MASK = 0x7FFF;

constexpr uint8_t SYNC_SLOTS = 4;
constexpr uint8_t PAYLOAD_START = 2 * SYNC_SLOTS;
constexpr uint8_t PAYLOAD_SLOTS = 2 * CODE_BITS;
constexpr uint8_t CYCLE_SLOTS = PAYLOAD_START + PAYLOAD_SLOTS;

constexpr bool is_power_of_two(uint8_t v) { return v != 0 && (v & (v - 1)) == 0; }

// The 16 bit codeword of `index`, with Hamming position `p` in bit `p`.
constexpr uint16_t codeword(uint16_t index) {
  uint16_t word = 0;
  uint8_t data_bit = INDEX_BITS;
  for (uint8_t p = 3; p < CODE_BITS; p++) {
    if (is_power_of_two(p)) {
      continue;
    }
    data_bit--;
    if ((index >> data_bit) & 1u) {
      word |= 1u << p;
    }
  }
  for (uint8_t parity = 1; parity < CODE_BITS; parity <<= 1) {
    bool value = false;
    for (uint8_t p = 1; p < CODE_BITS; p++) {
      if ((p & parity) && ((word >> p) & 1u)) {
        value = !value;
      }
    }
    if (value) {
      word |= 1u << parity;
    }
  }
  bool overall = false;
  for (uint8_t p = 1; p < CODE_BITS; p++) {
    overall ^= (word >> p) & 1u;
  }
  return word | (overall ? 1u : 0u);
}

// Whether the LED at `index` is on during `slot` of the cycle.
constexpr bool led_on(uint16_t index, uint32_t slot) {
  if (index >= MAX_LEDS) {
    return false;
  }
  slot %= CYCLE_SLOTS;
  const bool odd = index & 1u;
  if (slot < PAYLOAD_START) {
    return (slot < SYNC_SLOTS) != odd;
  }
  slot -= PAYLOAD_START;
  const uint16_t sent = codeword(index) ^ (odd ? ODD_MASK : 0);
  const bool bit = (sent >> (slot / 2)) & 1u;
  const bool first_half = slot % 2 == 0;
  return bit == first_half;
}

}  // namespace voxel_cloud_calibration
