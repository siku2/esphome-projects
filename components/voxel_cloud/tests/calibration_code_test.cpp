#include "../calibration_code.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

using namespace voxel_cloud_calibration;

namespace {

constexpr int DOUBLE_ERROR = -2;

// Reference decoder for the extended Hamming code. Returns the index, or
// DOUBLE_ERROR if two bits are wrong.
int decode_word(uint16_t word) {
  uint8_t syndrome = 0;
  bool overall = false;
  for (uint8_t p = 0; p < CODE_BITS; p++) {
    if ((word >> p) & 1u) {
      syndrome ^= p;
      overall = !overall;
    }
  }
  if (syndrome != 0 && !overall) {
    return DOUBLE_ERROR;
  }
  if (overall) {
    word ^= static_cast<uint16_t>(1u << syndrome);
  }
  int index = 0;
  for (uint8_t p = 3; p < CODE_BITS; p++) {
    if (!is_power_of_two(p)) {
      index = (index << 1) | ((word >> p) & 1u);
    }
  }
  return index;
}

// Decodes an LED from its slots like a camera would, using the sync to tell odd from even.
int decode_slots(uint16_t index) {
  const bool odd = !led_on(index, 0);
  uint16_t word = 0;
  for (uint8_t bit = 0; bit < CODE_BITS; bit++) {
    const bool first = led_on(index, PAYLOAD_START + bit * 2);
    const bool second = led_on(index, PAYLOAD_START + bit * 2 + 1);
    assert(first != second);
    if (first) {
      word |= static_cast<uint16_t>(1u << bit);
    }
  }
  if (odd) {
    word ^= ODD_MASK;
  }
  const int decoded = decode_word(word);
  assert(decoded < 0 || (decoded & 1) == odd);
  return decoded;
}

void test_roundtrip() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    assert(decode_slots(static_cast<uint16_t>(index)) == static_cast<int>(index));
  }
}

void test_single_errors_are_corrected() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    const uint16_t word = codeword(static_cast<uint16_t>(index));
    for (uint8_t p = 0; p < CODE_BITS; p++) {
      assert(decode_word(word ^ static_cast<uint16_t>(1u << p)) == static_cast<int>(index));
    }
  }
}

void test_double_errors_are_detected() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    const uint16_t word = codeword(static_cast<uint16_t>(index));
    for (uint8_t a = 0; a < CODE_BITS; a++) {
      for (uint8_t b = a + 1; b < CODE_BITS; b++) {
        assert(decode_word(word ^ static_cast<uint16_t>((1u << a) | (1u << b))) == DOUBLE_ERROR);
      }
    }
  }
}

void test_sync_is_unique() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    for (uint32_t start = 0; start < CYCLE_SLOTS; start++) {
      bool on_off = true;
      bool off_on = true;
      for (uint32_t i = 0; i < 2 * SYNC_SLOTS; i++) {
        const bool first_half = i < SYNC_SLOTS;
        const bool on = led_on(static_cast<uint16_t>(index), start + i);
        on_off = on_off && on == first_half;
        off_on = off_on && on != first_half;
      }
      assert((on_off || off_on) == (start == 0));
    }
  }
}

void test_brightness_is_balanced() {
  for (uint32_t count : {666u, 1332u, 2048u}) {
    for (uint32_t slot = 0; slot < CYCLE_SLOTS; slot++) {
      uint32_t on = 0;
      for (uint32_t index = 0; index < count; index++) {
        on += led_on(static_cast<uint16_t>(index), slot) ? 1 : 0;
      }
      const double share = static_cast<double>(on) / count;
      assert(share > 0.4 && share < 0.6);
    }
  }
}

void test_out_of_range_is_off() {
  for (uint32_t slot = 0; slot < CYCLE_SLOTS; slot++) {
    assert(!led_on(MAX_LEDS, slot));
  }
}

}  // namespace

int main() {
  test_roundtrip();
  test_single_errors_are_corrected();
  test_double_errors_are_detected();
  test_sync_is_unique();
  test_brightness_is_balanced();
  test_out_of_range_is_off();
  std::puts("calibration_code_test: ok");
  return 0;
}
