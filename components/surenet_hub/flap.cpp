#include "flap.h"

#include <algorithm>

namespace surenet {

namespace {

constexpr size_t SEEN_LIMIT = 32;
constexpr TagCode LOCK_MODE_TAG = {0, 0, 0, 0, 0, 0, 7};
constexpr uint8_t TAG_OP_SET = 0x00;
constexpr uint8_t TAG_OP_DELETE = 0x01;
constexpr uint8_t TAG_OP_LOCK_MODE = 0x02;
constexpr uint8_t CURFEW_ON = 0x03;
constexpr uint8_t CURFEW_OFF = 0x06;

void put_u32(std::vector<uint8_t> &out, uint32_t v) {
  for (int i = 0; i < 4; i++)
    out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

uint16_t next_counter(uint16_t c) { return static_cast<uint16_t>(c + 1); }

}  // namespace

void Flap::handle_message(uint16_t cmd, const uint8_t *body, size_t len) {
  if (cmd != CMD_FLAP_TO_HUB)
    return;
  std::vector<Record> records;
  parse_chain(body, len, records);
  for (const Record &rec : records)
    handle_record(rec);
}

void Flap::handle_record(const Record &rec) {
  if (rec.kind == kind::ACK) {
    if (rec.data.empty())
      return;
    const uint8_t acked = rec.data[0];
    pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                  [&](const Pending &p) { return p.kind == acked && p.counter == rec.counter; }),
                   pending_.end());
    return;
  }
  send_ack(rec);
  if (seen_before(rec))
    return;
  dispatch(rec);
}

void Flap::send_ack(const Record &rec) {
  Record ack;
  ack.kind = kind::ACK;
  ack.counter = rec.counter;
  ack.time = pack_time(clock_());
  ack.data = {rec.kind, 0, 0};
  send_(CMD_HUB_TO_FLAP, encode_record(ack));
}

bool Flap::seen_before(const Record &rec) {
  const std::pair<uint8_t, uint16_t> key{rec.kind, rec.counter};
  if (std::find(seen_.begin(), seen_.end(), key) != seen_.end())
    return true;
  seen_.push_back(key);
  if (seen_.size() > SEEN_LIMIT)
    seen_.pop_front();
  return false;
}

void Flap::dispatch(const Record &rec) {
  switch (rec.kind) {
    case kind::READ:
      if (!rec.data.empty() && rec.data[0] == kind::TIME)
        send_record(kind::TIME, {0, 0, 0, 0, 3});
      break;
    case kind::PET_EVENT: {
      PetEvent v;
      if (decode_pet_event(rec, v) && listener_)
        listener_->on_pet_event(v);
      break;
    }
    case kind::LOCK_STATUS: {
      LockStatus v;
      if (decode_lock_status(rec, v) && listener_)
        listener_->on_lock_status(v);
      break;
    }
    case kind::BATTERY: {
      Battery v;
      if (decode_battery(rec, v) && listener_)
        listener_->on_battery(v);
      break;
    }
    case kind::PARAM: {
      ParamEcho v;
      if (decode_param(rec, v) && listener_)
        listener_->on_param(v);
      break;
    }
    case kind::TAG: {
      TagEntry v;
      if (decode_tag_entry(rec, v) && listener_)
        listener_->on_tag_entry(v);
      break;
    }
    case kind::INFO: {
      DeviceInfo v;
      if (decode_device_info(rec, v) && listener_)
        listener_->on_device_info(v);
      break;
    }
    case kind::UNKNOWN_10:
      if (listener_)
        listener_->on_unknown_10(rec.data);
      break;
    default:
      break;
  }
}

void Flap::reset() {
  pending_.clear();
  seen_.clear();
}

void Flap::on_connected() {
  request_read(kind::UNKNOWN_10);
  request_read(kind::BATTERY);
  request_read(kind::INFO);
  request_read(kind::LOCK_STATUS);
}

uint16_t Flap::send_record(uint8_t kind, std::vector<uint8_t> data) {
  Record rec;
  rec.kind = kind;
  rec.counter = counter_ = next_counter(counter_);
  const int64_t now = clock_();
  rec.time = pack_time(now);
  rec.data = std::move(data);
  Pending p{kind, rec.counter, encode_record(rec), now, 0};
  send_(CMD_HUB_TO_FLAP, p.bytes);
  pending_.push_back(std::move(p));
  return rec.counter;
}

void Flap::poll() {
  const int64_t now = clock_();
  std::vector<std::pair<uint8_t, uint16_t>> failed;
  for (auto it = pending_.begin(); it != pending_.end();) {
    if (now - it->sent_at < RESEND_AFTER_S) {
      ++it;
    } else if (it->resends >= MAX_RESENDS) {
      failed.emplace_back(it->kind, it->counter);
      it = pending_.erase(it);
    } else {
      send_(CMD_HUB_TO_FLAP, it->bytes);
      it->sent_at = now;
      it->resends++;
      ++it;
    }
  }
  if (listener_)
    for (const auto &f : failed)
      listener_->on_record_failed(f.first, f.second);
}

std::optional<int64_t> Flap::next_deadline() const {
  std::optional<int64_t> best;
  for (const Pending &p : pending_) {
    const int64_t t = p.sent_at + RESEND_AFTER_S;
    if (!best || t < *best)
      best = t;
  }
  return best;
}

uint16_t Flap::set_lock_mode(LockMode mode) {
  std::vector<uint8_t> d(LOCK_MODE_TAG.begin(), LOCK_MODE_TAG.end());
  d.insert(d.end(), {static_cast<uint8_t>(mode), 0, TAG_OP_LOCK_MODE});
  return send_record(kind::TAG, std::move(d));
}

uint16_t Flap::set_tag(uint8_t slot, const TagCode &tag, uint8_t profile) {
  std::vector<uint8_t> d(tag.begin(), tag.end());
  d.insert(d.end(), {profile, slot, TAG_OP_SET});
  return send_record(kind::TAG, std::move(d));
}

uint16_t Flap::remove_tag(uint8_t slot, const TagCode &tag, uint8_t profile) {
  std::vector<uint8_t> d(tag.begin(), tag.end());
  d.insert(d.end(), {profile, slot, TAG_OP_DELETE});
  return send_record(kind::TAG, std::move(d));
}

uint16_t Flap::set_curfew(const std::vector<CurfewSlot> &slots) {
  const int64_t now = clock_();
  std::vector<uint8_t> d = {0, 0, 0, 0, 0, 0, 7, 0};
  for (size_t i = 0; i < CURFEW_SLOTS; i++) {
    if (i < slots.size()) {
      const CurfewSlot &s = slots[i];
      put_u32(d, pack_time_of_day(now, s.lock_hour, s.lock_minute));
      put_u32(d, pack_time_of_day(now, s.unlock_hour, s.unlock_minute));
      d.push_back(s.enabled ? CURFEW_ON : CURFEW_OFF);
    } else {
      d.insert(d.end(), {0, 0, 0x42, 0, 0, 0, 0x42, 0, CURFEW_OFF});
    }
  }
  return send_record(kind::CURFEW, std::move(d));
}

uint16_t Flap::set_poll_interval(uint32_t ms) {
  std::vector<uint8_t> d = {PARAM_POLL_INTERVAL};
  put_u32(d, ms);
  return send_record(kind::PARAM, std::move(d));
}

uint16_t Flap::request_read(uint8_t what) { return send_record(kind::READ, {what, 0}); }

}  // namespace surenet
