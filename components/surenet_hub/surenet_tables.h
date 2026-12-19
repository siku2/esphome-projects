#pragma once

#include <array>
#include <vector>

#include "surenet_types.h"

namespace surenet {

// Remembers frames that were already handled, per source and seq. Entries expire on their own.
class DedupeTable {
 public:
  struct Hit {
    bool found = false;
    uint8_t result = 0;
  };

  Hit lookup_and_touch(uint64_t now, const Eui64 &src, uint8_t seq, uint64_t ttl_us);
  void insert(uint64_t now, const Eui64 &src, uint8_t seq, uint64_t ttl_us);
  void set_result(uint64_t now, const Eui64 &src, uint8_t seq, uint8_t result);
  void erase(const Eui64 &src, uint8_t seq);

 private:
  struct Entry {
    bool used = false;
    uint8_t seq = 0;
    uint8_t result = 0;
    Eui64 mac{};
    uint64_t expires = 0;
  };
  std::array<Entry, 64> entries_{};
};

// Acks received from devices for frames the hub sent. An ack is taken once.
class AckTable {
 public:
  enum class Result { None, Ok, Refused };

  void store(uint64_t now, uint8_t seq, uint8_t result);
  Result take(uint64_t now, uint8_t seq);

 private:
  struct Entry {
    bool used = false;
    uint8_t seq = 0;
    uint8_t result = 0;
    uint64_t expires = 0;
  };
  std::array<Entry, 16> entries_{};
};

constexpr size_t kPendingMessageMax = 0x62;
constexpr size_t kPendingPerDevice = 8;

// Messages waiting for a device. The oldest message of a device goes first.
class PendingTable {
 public:
  struct Message {
    uint8_t data[kPendingMessageMax];
    size_t len;
  };

  // False when the identical message is already waiting.
  bool store(const Eui64 &mac, const uint8_t *data, size_t len);
  const Message *oldest(const Eui64 &mac) const;
  // Frees the waiting message that equals the given one.
  bool release(const Eui64 &mac, const uint8_t *data, size_t len);
  void clear_device(const Eui64 &mac);
  bool has_message(const Eui64 &mac) const;

 private:
  struct Entry {
    bool used = false;
    uint64_t order = 0;
    Eui64 mac{};
    Message msg{};
  };
  static constexpr size_t kSlots = 64;
  std::array<Entry, kSlots> entries_{};
  uint64_t counter_ = 0;
};

}  // namespace surenet
