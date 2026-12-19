#include "surenet_link.h"

#include <algorithm>
#include <cstring>

#include "surenet_crypto.h"

namespace surenet {

namespace {

enum FrameType : uint8_t {
  kTypeData = 0x01,
  kTypeAckData = 0x02,
  kTypeAckControl = 0x03,
  kTypeAwake = 0x08,
  kTypeGoAhead = 0x09,
  kTypeEnd = 0x0a,
  kTypeDetach = 0x0b,
  kTypeKey = 0x0e,
  kTypeModeCheck = 0x13,
  kTypeModeCheckReply = 0x14,
};

enum AwakeMode : uint8_t {
  kAwakeNoData = 0,
  kAwakeHasData = 1,
  kAwakeUnpair = 2,
  kAwakeNeedsKey = 3,
  kAwakeDfu = 5,
  kAwakeCleared = 6,
};

constexpr uint8_t kResultOk = 0;
constexpr uint8_t kResultRefused = 0xff;
constexpr uint8_t kMaxCrcErrors = 8;
constexpr uint8_t kFramesPerKey = 0x0f;
constexpr size_t kMaxFramePayload = 0x7d;
constexpr uint8_t kPetDoorType = 3;

const uint64_t kActiveWindow = ticks_to_us(100000);
const uint64_t kResendTime = ticks_to_us(25000);
const uint64_t kSettleTime = ticks_to_us(50000);
const uint64_t kEndTimeout = ticks_to_us(1000000);
const uint64_t kDetachTime = ticks_to_us(2000000);
const uint64_t kOfflineTime = ticks_to_us(180000000);
const uint64_t kPairingWindow = ticks_to_us(90000000);
const uint64_t kUnpairWait = ticks_to_us(10000000);
const uint64_t kDedupeTtlData = ticks_to_us(25000000);
const uint64_t kDedupeTtlOther = ticks_to_us(2000000);
constexpr int kResendMax = 5;

bool is_zero(const Eui64 &a) { return a == kZeroEui64; }

}  // namespace

Hub::Hub(const HubConfig &config, Transmit &tx, RandomSource &random, Listener &listener)
    : cfg_(config), tx_(tx), random_(random), listener_(listener) {}

Hub::Device *Hub::find(const Eui64 &mac) {
  if (is_zero(mac))
    return nullptr;
  for (auto &d : devices_) {
    if (d.used && d.mac == mac)
      return &d;
  }
  return nullptr;
}

const Hub::Device *Hub::find(const Eui64 &mac) const { return const_cast<Hub *>(this)->find(mac); }

Hub::Device *Hub::find_paired(const Eui64 &mac) {
  Device *d = find(mac);
  return d && d->paired ? d : nullptr;
}

void Hub::receive(uint64_t now_us, const uint8_t *psdu, size_t len, int8_t rssi, uint8_t lqi) {
  now_ = now_us;
  MacFrame f;
  if (!parse_mac_frame(psdu, len, f) || f.security)
    return;
  if (f.frame_type == kMacCommand) {
    handle_command(f);
  } else if (f.frame_type == kMacData && !mac_filter_.is_duplicate(f)) {
    handle_data(f, rssi, lqi);
  }
  run();
}

void Hub::poll(uint64_t now_us) {
  now_ = now_us;
  expire_pairing();
  scan_offline();
  run();
}

uint64_t Hub::next_deadline() const {
  uint64_t t = UINT64_MAX;
  auto at = [&t](uint64_t when) { t = std::min(t, when + 1); };
  switch (conv_) {
    case Conv::WaitSettle:
      at(conv_timer_ + kSettleTime);
      break;
    case Conv::WaitAck:
      at(conv_timer_ + kResendTime);
      break;
    case Conv::WaitEnd:
      at(last_rx_ + kEndTimeout);
      break;
    case Conv::WaitDetachAck:
      at(conv_timer_ + kDetachTime);
      break;
    case Conv::WaitKeyAck:
      at(conv_timer_ + kActiveWindow);
      break;
    default:
      break;
  }
  if (unpair_ == Unpair::Wait)
    at(unpair_timer_ + kUnpairWait);
  if (pairing_active_)
    at(pairing_start_ + kPairingWindow);
  for (const auto &d : devices_) {
    if (d.used && d.online)
      at(d.last_heard + kOfflineTime);
  }
  return t;
}

void Hub::expire_pairing() {
  if (pairing_active_ && now_ - pairing_start_ > kPairingWindow) {
    pairing_active_ = false;
    listener_.on_pairing_changed(false);
  }
}

void Hub::scan_offline() {
  for (auto &d : devices_) {
    if (d.used && d.online && now_ - d.last_heard > kOfflineTime) {
      d.online = false;
      listener_.on_device_online(d.mac, false);
    }
  }
}

void Hub::set_pairing(bool on, uint64_t now_us) {
  now_ = now_us;
  if (on == pairing_active_)
    return;
  pairing_active_ = on;
  pairing_start_ = now_us;
  listener_.on_pairing_changed(on);
}

void Hub::transmit_mac(const uint8_t *psdu, size_t len) { tx_.transmit(psdu, len); }

void Hub::handle_command(const MacFrame &f) {
  if (f.payload_len < 1 || f.src_mode != kAddrExtended)
    return;
  if (f.dst_pan != 0xffff && f.dst_pan != cfg_.pan_id)
    return;
  if (f.dst_mode == kAddrExtended && f.dst_ext != cfg_.eui)
    return;
  if (f.payload[0] == kCmdBeaconRequest)
    handle_beacon_request(f);
  if (f.payload[0] == kCmdAssociationRequest && f.dst_mode == kAddrExtended)
    handle_association_request(f);
}

void Hub::handle_beacon_request(const MacFrame &f) {
  uint8_t info = f.payload_len >= 2 ? f.payload[1] : 0;
  beacon_variant_ = (info & 0x20) ? 2 : 1;
  if (!pairing_active_ && !find_paired(f.src_ext))
    return;
  uint8_t psdu[kMaxPsdu];
  size_t n = build_beacon(psdu, bsn_++, cfg_.pan_id, cfg_.eui, pairing_active_, beacon_variant_);
  transmit_mac(psdu, n);
}

uint16_t Hub::allocate_short_address(const Eui64 &mac) {
  for (size_t i = 0; i < short_addresses_.size(); i++) {
    if (short_addresses_[i] == mac)
      return static_cast<uint16_t>(i + 1);
  }
  for (size_t i = 0; i < short_addresses_.size(); i++) {
    if (is_zero(short_addresses_[i])) {
      short_addresses_[i] = mac;
      return static_cast<uint16_t>(i + 1);
    }
  }
  return 0;
}

void Hub::handle_association_request(const MacFrame &f) {
  if (!pairing_active_ && !find_paired(f.src_ext))
    return;
  uint8_t product_type = f.payload_len >= 3 ? f.payload[2] : 0;
  uint8_t device_rssi = f.payload_len >= 4 ? f.payload[3] : 0;
  uint16_t short_address = allocate_short_address(f.src_ext);
  uint8_t psdu[kMaxPsdu];
  size_t n = build_association_response(psdu, dsn_++, cfg_.pan_id, f.src_ext, cfg_.eui,
                                        short_address ? short_address : 0xffff, short_address ? 0 : 1);
  transmit_mac(psdu, n);
  if (!short_address)
    return;
  set_pairing(false, now_);
  device_associated(f.src_ext, product_type, device_rssi);
}

bool Hub::device_associated(const Eui64 &mac, uint8_t product_type, uint8_t device_rssi) {
  Device *d = find(mac);
  if (!d) {
    for (auto &slot : devices_) {
      if (!slot.used) {
        d = &slot;
        break;
      }
    }
  }
  if (!d)
    return false;
  if (!d->used) {
    *d = Device{};
    d->used = true;
    d->mac = mac;
  }
  d->paired = true;
  d->associated = true;
  d->last_heard = now_;
  d->product_type = product_type;
  d->device_rssi = device_rssi;
  d->key_renewal = true;
  new_key(*d);
  listener_.on_associated(mac, product_type, device_rssi);
  listener_.on_devices_changed();
  return true;
}

void Hub::new_key(Device &d) { random_.random_key(d.key); }

void Hub::count_error(Device &d) {
  if (d.crc_errors < kMaxCrcErrors)
    d.crc_errors++;
}

int Hub::send_frame(uint8_t type, const Eui64 &dst, const uint8_t *payload, size_t len, int seq) {
  if (len > kMaxFramePayload)
    return -1;
  uint8_t msdu[2 + kMaxFramePayload];
  uint8_t number = seq < 0 ? hub_seq_++ : static_cast<uint8_t>(seq);
  msdu[0] = type;
  msdu[1] = number;
  if (len)
    std::memcpy(msdu + 2, payload, len);
  if (type == kTypeData && current_ < kMaxDevices) {
    Device &d = devices_[current_];
    legacy_stream(msdu + 2, len, d.key);
    d.frame_count++;
  }
  uint8_t psdu[kMaxPsdu];
  size_t n = build_data_frame(psdu, dsn_++, cfg_.pan_id, dst, cfg_.eui, msdu, len + 2);
  if (!n)
    return -1;
  transmit_mac(psdu, n);
  return number;
}

void Hub::send_ack(uint8_t type, const Eui64 &dst, uint8_t seq, uint8_t result) {
  uint8_t body[2] = {seq, result};
  send_frame(type, dst, body, 2);
}

void Hub::handle_data(const MacFrame &f, int8_t rssi, uint8_t lqi) {
  if (f.src_mode != kAddrExtended || f.dst_mode != kAddrExtended || f.dst_pan != cfg_.pan_id)
    return;
  Eui64 broadcast;
  broadcast.fill(0xff);
  if (f.dst_ext != cfg_.eui && !is_zero(f.dst_ext) && f.dst_ext != broadcast)
    return;
  if (f.payload_len < 2)
    return;
  Device *d = find_paired(f.src_ext);
  if (!d || !d->associated)
    return;

  uint8_t type = f.payload[0];
  uint8_t seq = f.payload[1];
  const uint8_t *body = f.payload + 2;
  size_t len = f.payload_len - 2;

  d->last_heard = now_;
  if (!d->online) {
    d->online = true;
    listener_.on_device_online(d->mac, true);
  }

  bool reevaluation = false;
  auto hit = dedupe_.lookup_and_touch(now_, d->mac, seq, type == kTypeData ? kDedupeTtlData : kDedupeTtlOther);
  if (hit.found) {
    // A refused message is evaluated again. The original kept refusing every repeat.
    if (type != kTypeData || hit.result != kResultRefused) {
      if (type == kTypeData)
        send_ack(kTypeAckData, d->mac, seq, hit.result);
      return;
    }
    reevaluation = true;
  } else {
    dedupe_.insert(now_, d->mac, seq, type == kTypeData ? kDedupeTtlData : kDedupeTtlOther);
  }

  switch (type) {
    case kTypeAckData:
      if (len >= 2)
        ack_data_.store(now_, body[0], body[1]);
      break;
    case kTypeAckControl:
      if (len >= 2)
        ack_control_.store(now_, body[0], body[1]);
      break;
    case kTypeAwake:
      handle_awake(*d, body, len, rssi, lqi);
      break;
    case kTypeEnd:
      session_end_ = true;
      break;
    case kTypeDetach:
      send_ack(kTypeAckControl, d->mac, seq, kResultOk);
      break;
    case kTypeModeCheck:
      if (len >= 2) {
        uint8_t result = kResultOk;
        if (body[0] == d->product_type) {
          if (body[1] == 3)
            d->key_renewal = true;
        } else {
          result = kResultRefused;
        }
        send_ack(kTypeModeCheckReply, d->mac, seq, result);
      }
      break;
    case kTypeData:
      handle_app_frame(*d, seq, body, len, reevaluation);
      break;
    default:
      break;
  }
}

void Hub::handle_awake(Device &d, const uint8_t *body, size_t len, int8_t rssi, uint8_t lqi) {
  if (len < 6)
    return;
  uint8_t mode = body[0];
  AwakeReport report;
  report.mode = mode;
  report.battery_mv = static_cast<uint16_t>(body[1] * 32);
  report.device_rssi = body[5];
  report.hub_rssi = rssi;
  report.lqi = lqi;
  report.raw = body;
  report.raw_len = len;
  listener_.on_awake(d.mac, report);

  d.session = true;
  if (mode == kAwakeNeedsKey) {
    d.key_renewal = true;
    mode = kAwakeNoData;
  }
  if (mode == kAwakeUnpair) {
    mode = kAwakeNoData;
    d.paired = false;
    d.associated = false;
    unpair_mask_ |= uint64_t{1} << index_of(&d);
  }
  if (mode == kAwakeDfu || mode == kAwakeCleared)
    mode = kAwakeNoData;
  d.awake_mode = mode;
  d.device_rssi = body[5];
  d.link_quality = lqi;
  if (conv_ == Conv::Idle) {
    conv_ = Conv::Select;
    current_ = 0;
  }
}

void Hub::handle_app_frame(Device &d, uint8_t seq, const uint8_t *body, size_t len, bool reevaluation) {
  uint8_t plain[kMaxPsdu];
  if (len < 5 || len > sizeof(plain)) {
    count_error(d);
    dedupe_.erase(d.mac, seq);
    return;
  }
  std::memcpy(plain, body, len);
  legacy_stream(plain, len, d.key);
  // The same ciphertext again tells an attacker nothing new, so a repeat does not age the key.
  if (!reevaluation)
    d.frame_count += 2;
  size_t plain_len = plain[2];
  if (plain_len < 5 || plain_len > len || xor_checksum(plain, plain_len - 1) != plain[plain_len - 1]) {
    count_error(d);
    dedupe_.erase(d.mac, seq);
    return;
  }
  d.crc_errors = 0;
  last_rx_ = now_;
  uint8_t result = kResultRefused;
  if (plain_len != len) {
    count_error(d);
  } else {
    uint16_t cmd = static_cast<uint16_t>(plain[0] | plain[1] << 8);
    if (listener_.on_app_message(d.mac, cmd, plain + 4, plain_len - 5))
      result = kResultOk;
  }
  send_ack(kTypeAckData, d.mac, seq, result);
  dedupe_.set_result(now_, d.mac, seq, result);
}

namespace {

size_t build_app_message(uint8_t *msg, uint16_t cmd, const std::vector<uint8_t> &body) {
  size_t total = body.size() + 5;
  msg[0] = static_cast<uint8_t>(cmd);
  msg[1] = static_cast<uint8_t>(cmd >> 8);
  msg[2] = static_cast<uint8_t>(total);
  msg[3] = static_cast<uint8_t>(total >> 8);
  if (!body.empty())
    std::memcpy(msg + 4, body.data(), body.size());
  msg[total - 1] = xor_checksum(msg, total - 1);
  return total;
}

}  // namespace

bool Hub::queue_app_message(const Eui64 &device, uint16_t cmd, const std::vector<uint8_t> &body) {
  if (!find_paired(device) || body.size() + 5 > kPendingMessageMax)
    return false;
  uint8_t msg[kPendingMessageMax];
  size_t total = build_app_message(msg, cmd, body);
  pending_.store(device, msg, total);
  return true;
}

bool Hub::cancel_app_message(const Eui64 &device, uint16_t cmd, const std::vector<uint8_t> &body) {
  if (body.size() + 5 > kPendingMessageMax)
    return false;
  uint8_t msg[kPendingMessageMax];
  size_t total = build_app_message(msg, cmd, body);
  return pending_.release(device, msg, total);
}

void Hub::clear_app_messages(const Eui64 &device) { pending_.clear_device(device); }

void Hub::restore_devices(const std::vector<KnownDevice> &devices) {
  for (const auto &k : devices) {
    if (is_zero(k.mac) || find(k.mac))
      continue;
    for (auto &d : devices_) {
      if (d.used)
        continue;
      d = Device{};
      d.used = true;
      d.paired = true;
      d.associated = true;
      d.mac = k.mac;
      d.product_type = k.product_type;
      d.key_renewal = true;
      break;
    }
  }
}

std::vector<KnownDevice> Hub::known_devices() const {
  std::vector<KnownDevice> out;
  for (const auto &d : devices_) {
    if (d.used && d.paired)
      out.push_back({d.mac, d.product_type});
  }
  return out;
}

bool Hub::add_device(const Eui64 &mac, uint8_t product_type) {
  if (is_zero(mac))
    return false;
  bool ok = device_associated(mac, product_type, 0);
  if (ok)
    run();
  return ok;
}

bool Hub::remove_device(const Eui64 &mac) {
  Device *d = find(mac);
  if (!d)
    return false;
  wipe(index_of(d));
  listener_.on_devices_changed();
  return true;
}

void Hub::unpair_device(const Eui64 &mac, uint64_t now_us) {
  now_ = now_us;
  Device *d = find(mac);
  if (!d)
    return;
  unpair_mask_ |= uint64_t{1} << index_of(d);
  run();
}

bool Hub::is_known(const Eui64 &mac) const {
  const Device *d = find(mac);
  return d && d->paired;
}

bool Hub::is_online(const Eui64 &mac) const {
  const Device *d = find(mac);
  return d && d->online;
}

size_t Hub::device_count() const {
  size_t n = 0;
  for (const auto &d : devices_)
    n += d.used && d.paired;
  return n;
}

bool Hub::device_state(const Eui64 &mac, uint8_t *counter, bool *key_renewal, Key16 *key) const {
  const Device *d = find(mac);
  if (!d)
    return false;
  if (counter)
    *counter = d->counter;
  if (key_renewal)
    *key_renewal = d->key_renewal;
  if (key)
    *key = d->key;
  return true;
}

void Hub::set_device_state(const Eui64 &mac, const uint8_t *counter, const bool *key_renewal, const Key16 *key) {
  Device *d = find(mac);
  if (!d)
    return;
  if (counter)
    d->counter = *counter;
  if (key_renewal)
    d->key_renewal = *key_renewal;
  if (key)
    d->key = *key;
}

void Hub::wipe(size_t index) {
  Device &d = devices_[index];
  if (!d.used)
    return;
  Eui64 mac = d.mac;
  pending_.clear_device(mac);
  d = Device{};
  listener_.on_device_unpaired(mac);
}

void Hub::run() {
  for (int guard = 0; guard < 10000; guard++) {
    bool progress = conversation_step();
    progress |= unpair_step();
    if (!progress)
      return;
  }
}

bool Hub::conversation_step() {
  if (conv_ == Conv::Idle)
    return false;
  if (conv_ != Conv::Select && !devices_[current_].used) {
    conv_ = Conv::Select;
    return true;
  }
  Device &d = devices_[std::min(current_, kMaxDevices - 1)];
  switch (conv_) {
    case Conv::Select: {
      while (current_ < kMaxDevices && !(devices_[current_].used && devices_[current_].session &&
                                         now_ - devices_[current_].last_heard <= kActiveWindow)) {
        current_++;
      }
      if (current_ >= kMaxDevices) {
        for (auto &x : devices_) {
          if (x.frame_count > kFramesPerKey)
            x.key_renewal = true;
        }
        current_ = 0;
        conv_ = Conv::Idle;
        return true;
      }
      Device &sel = devices_[current_];
      conv_timer_ = now_;
      if (!sel.key_renewal && sel.crc_errors < kMaxCrcErrors) {
        if (sel.product_type == kPetDoorType) {
          conv_ = Conv::WaitSettle;
        } else {
          conv_ = Conv::Send;
        }
      } else {
        new_key(sel);
        Key16 masked = mask_key(sel.key, cfg_.key_mask);
        conv_seq_ = send_frame(kTypeKey, sel.mac, masked.data(), masked.size());
        conv_ = Conv::WaitKeyAck;
      }
      return true;
    }
    case Conv::WaitSettle:
      if (now_ - conv_timer_ > kSettleTime) {
        conv_ = Conv::Send;
        return true;
      }
      return false;
    case Conv::Send: {
      if (d.detach) {
        conv_retries_ = 0;
        conv_timer_ = now_;
        conv_seq_ = send_frame(kTypeDetach, d.mac, nullptr, 0);
        conv_ = Conv::WaitDetachAck;
        return true;
      }
      const PendingTable::Message *m = pending_.oldest(d.mac);
      if (m) {
        conv_message_ = *m;
        conv_timer_ = now_;
        conv_retries_ = 0;
        conv_seq_ = send_frame(kTypeData, d.mac, conv_message_.data, conv_message_.len);
        conv_ = Conv::WaitAck;
      } else {
        conv_ = Conv::AfterData;
      }
      return true;
    }
    case Conv::WaitAck: {
      auto ack = conv_seq_ >= 0 ? ack_data_.take(now_, static_cast<uint8_t>(conv_seq_)) : AckTable::Result::None;
      if (ack == AckTable::Result::Ok) {
        pending_.release(d.mac, conv_message_.data, conv_message_.len);
        conv_timer_ = now_;
        conv_ = Conv::Send;
        return true;
      }
      if (ack == AckTable::Result::Refused) {
        uint8_t go[2] = {d.counter++, 0};
        send_frame(kTypeGoAhead, d.mac, go, 2);
        last_rx_ = now_;
        session_end_ = false;
        conv_ = Conv::WaitEnd;
        return true;
      }
      if (now_ - conv_timer_ > kResendTime) {
        if (conv_retries_++ < kResendMax && now_ - d.last_heard < kActiveWindow) {
          send_frame(kTypeData, d.mac, conv_message_.data, conv_message_.len, conv_seq_);
          conv_timer_ = now_;
        } else {
          send_frame(kTypeEnd, d.mac, nullptr, 0);
          d.session = false;
          conv_ = Conv::Select;
        }
        return true;
      }
      return false;
    }
    case Conv::WaitEnd:
      if (session_end_ || now_ - last_rx_ > kEndTimeout) {
        conv_ = Conv::Select;
        d.session = false;
        return true;
      }
      return false;
    case Conv::WaitDetachAck:
      if (conv_seq_ >= 0 && ack_control_.take(now_, static_cast<uint8_t>(conv_seq_)) == AckTable::Result::Ok) {
        conv_ = Conv::Select;
        d.detach = false;
        return true;
      }
      if (now_ - conv_timer_ > kDetachTime) {
        if (++conv_retries_ < kResendMax) {
          conv_timer_ = now_;
          send_frame(kTypeDetach, d.mac, nullptr, 0, conv_seq_);
        } else {
          conv_ = Conv::Select;
          d.detach = false;
        }
        return true;
      }
      return false;
    case Conv::WaitKeyAck: {
      auto ack = conv_seq_ >= 0 ? ack_control_.take(now_, static_cast<uint8_t>(conv_seq_)) : AckTable::Result::None;
      if (ack == AckTable::Result::Ok) {
        d.key_renewal = false;
        d.crc_errors = 0;
        d.frame_count = 0;
        conv_timer_ = now_;
        conv_ = Conv::Send;
        return true;
      }
      if (ack == AckTable::Result::Refused || now_ - conv_timer_ > kActiveWindow) {
        conv_ = Conv::Select;
        d.session = false;
        return true;
      }
      return false;
    }
    case Conv::AfterData:
      if (d.awake_mode == kAwakeHasData) {
        uint8_t go[2] = {d.counter++, 0};
        send_frame(kTypeGoAhead, d.mac, go, 2);
        last_rx_ = now_;
        session_end_ = false;
        conv_ = Conv::WaitEnd;
      } else {
        conv_ = Conv::SendEnd;
      }
      return true;
    case Conv::SendEnd: {
      d.counter++;
      send_frame(kTypeEnd, d.mac, &d.counter, 1);
      d.session = false;
      conv_ = Conv::Select;
      return true;
    }
    case Conv::Idle:
      break;
  }
  return false;
}

bool Hub::unpair_step() {
  switch (unpair_) {
    case Unpair::Idle:
      if (!unpair_mask_)
        return false;
      unpair_index_ = 0;
      unpair_ = Unpair::Scan;
      return true;
    case Unpair::Scan: {
      while (unpair_index_ < kMaxDevices && !((unpair_mask_ >> unpair_index_) & 1))
        unpair_index_++;
      if (unpair_index_ >= kMaxDevices) {
        unpair_ = Unpair::Save;
        return true;
      }
      unpair_mask_ &= ~(uint64_t{1} << unpair_index_);
      Device &d = devices_[unpair_index_];
      if (d.used && d.paired) {
        d.detach = true;
        unpair_timer_ = now_;
        unpair_ = Unpair::Wait;
      } else {
        wipe(unpair_index_);
      }
      return true;
    }
    case Unpair::Wait: {
      Device &d = devices_[unpair_index_];
      if (!d.used || !d.detach || now_ - unpair_timer_ > kUnpairWait) {
        wipe(unpair_index_);
        unpair_index_++;
        unpair_ = Unpair::Scan;
        return true;
      }
      return false;
    }
    case Unpair::Save:
      listener_.on_devices_changed();
      unpair_ = Unpair::Idle;
      return true;
  }
  return false;
}

}  // namespace surenet
