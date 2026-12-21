#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace surenet {

using Eui64 = std::array<uint8_t, 8>;
using Key16 = std::array<uint8_t, 16>;

constexpr Eui64 kZeroEui64{};

inline uint64_t ticks_to_us(uint64_t ticks) { return ticks * 992 / 1000; }

}  // namespace surenet
