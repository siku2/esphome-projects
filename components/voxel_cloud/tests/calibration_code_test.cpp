#include "../calibration_code.h"

#include <cassert>
#include <cstdint>
#include <cstdio>

using namespace voxel_cloud_calibration;

namespace {

int decode(uint16_t index) {
  constexpr uint32_t PAYLOAD_START = SYNC_SLOTS + GAP_SLOTS;
  uint16_t value = 0;
  for (uint8_t bit = 0; bit < PAYLOAD_BITS; bit++) {
    const bool first = led_on(index, PAYLOAD_START + bit * 2);
    const bool second = led_on(index, PAYLOAD_START + bit * 2 + 1);
    if (first == second) {
      return -1;
    }
    value = static_cast<uint16_t>((value << 1) | (first ? 1u : 0u));
  }
  uint16_t ones = 0;
  for (uint16_t v = value; v != 0; v >>= 1) {
    ones += v & 1u;
  }
  if (ones % 2 != 0) {
    return -1;
  }
  return value >> 1;
}

void test_roundtrip() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    assert(decode(static_cast<uint16_t>(index)) == static_cast<int>(index));
  }
}

void test_sync_is_unique() {
  for (uint32_t index = 0; index < MAX_LEDS; index++) {
    for (uint32_t start = 1; start < CYCLE_SLOTS; start++) {
      bool run = true;
      for (uint32_t i = 0; i < SYNC_SLOTS; i++) {
        run = run && led_on(static_cast<uint16_t>(index), start + i);
      }
      assert(!run);
    }
  }
}

void test_cycle_repeats() {
  for (uint32_t slot = 0; slot < CYCLE_SLOTS; slot++) {
    assert(led_on(1234, slot) == led_on(1234, slot + 3 * CYCLE_SLOTS));
  }
}

void test_out_of_range_only_syncs() {
  for (uint32_t slot = 0; slot < CYCLE_SLOTS; slot++) {
    assert(led_on(MAX_LEDS, slot) == (slot < SYNC_SLOTS));
  }
}

}  // namespace

int main() {
  test_roundtrip();
  test_sync_is_unique();
  test_cycle_repeats();
  test_out_of_range_only_syncs();
  std::puts("calibration_code_test: ok");
  return 0;
}
