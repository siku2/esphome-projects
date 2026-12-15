#include "surenet_tables.h"

#include <cstring>

namespace surenet {

DedupeTable::Hit DedupeTable::lookup_and_touch(uint64_t now, const Eui64 &src, uint8_t seq, uint64_t ttl_us) {
  for (auto &e : entries_) {
    if (e.used && e.expires > now && e.seq == seq && e.mac == src) {
      e.expires = now + ttl_us;
      return {true, e.result};
    }
  }
  return {};
}

void DedupeTable::insert(uint64_t now, const Eui64 &src, uint8_t seq, uint64_t ttl_us) {
  for (auto &e : entries_) {
    if (!e.used || e.expires <= now) {
      e = Entry{true, seq, 0, src, now + ttl_us};
      return;
    }
  }
}

void DedupeTable::set_result(uint64_t now, const Eui64 &src, uint8_t seq, uint8_t result) {
  for (auto &e : entries_) {
    if (e.used && e.expires > now && e.seq == seq && e.mac == src) {
      e.result = result;
      return;
    }
  }
}

void DedupeTable::erase(const Eui64 &src, uint8_t seq) {
  for (auto &e : entries_) {
    if (e.used && e.seq == seq && e.mac == src)
      e.used = false;
  }
}

void AckTable::store(uint64_t now, uint8_t seq, uint8_t result) {
  for (auto &e : entries_) {
    if (!e.used || e.expires <= now) {
      e = Entry{true, seq, result, now + ticks_to_us(2500000)};
      return;
    }
  }
}

AckTable::Result AckTable::take(uint64_t now, uint8_t seq) {
  for (auto &e : entries_) {
    if (e.used && e.expires > now && e.seq == seq) {
      e.used = false;
      return e.result == 0 ? Result::Ok : Result::Refused;
    }
  }
  return Result::None;
}

bool PendingTable::store(const Eui64 &mac, const uint8_t *data, size_t len) {
  if (len == 0 || len > kPendingMessageMax)
    return false;
  size_t count = 0;
  for (const auto &e : entries_) {
    if (!e.used || e.mac != mac)
      continue;
    count++;
    if (e.msg.len == len && std::memcmp(e.msg.data, data, len) == 0)
      return false;
  }
  Entry *target = nullptr;
  if (count < kPendingPerDevice) {
    for (auto &e : entries_) {
      if (!e.used) {
        target = &e;
        break;
      }
    }
  }
  if (!target) {
    for (auto &e : entries_) {
      if (e.used && e.mac == mac && (!target || e.order < target->order))
        target = &e;
    }
  }
  if (!target) {
    for (auto &e : entries_) {
      if (!target || e.order < target->order)
        target = &e;
    }
  }
  target->used = true;
  target->order = ++counter_;
  target->mac = mac;
  target->msg.len = len;
  std::memcpy(target->msg.data, data, len);
  return true;
}

const PendingTable::Message *PendingTable::oldest(const Eui64 &mac) const {
  const Entry *best = nullptr;
  for (const auto &e : entries_) {
    if (e.used && e.mac == mac && (!best || e.order < best->order))
      best = &e;
  }
  return best ? &best->msg : nullptr;
}

bool PendingTable::release(const Eui64 &mac, const uint8_t *data, size_t len) {
  for (auto &e : entries_) {
    if (e.used && e.mac == mac && e.msg.len == len && std::memcmp(e.msg.data, data, len) == 0) {
      e.used = false;
      return true;
    }
  }
  return false;
}

void PendingTable::clear_device(const Eui64 &mac) {
  for (auto &e : entries_) {
    if (e.used && e.mac == mac)
      e.used = false;
  }
}

bool PendingTable::has_message(const Eui64 &mac) const { return oldest(mac) != nullptr; }

}  // namespace surenet
