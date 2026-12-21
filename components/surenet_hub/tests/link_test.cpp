#include "test_support.h"

using namespace surenet;
using namespace surenet::test;

namespace {

constexpr uint16_t kPan = 0x1234;
const Eui64 kHub = eui(0x70);

struct Rig {
  Env env;
  Flap flap;
  Hub hub;
  uint64_t now = 1000000;

  Rig(bool key_ready = true) : hub(make_config(), env, env, env) {
    hub.restore_devices({{flap.mac, flap.product_type}});
    if (key_ready) {
      bool renewal = false;
      hub.set_device_state(flap.mac, nullptr, &renewal, &flap.key);
    }
  }

  static HubConfig make_config() {
    HubConfig c;
    c.eui = kHub;
    c.pan_id = kPan;
    c.key_mask = made_up_mask();
    return c;
  }

  void awake(uint8_t mode, uint8_t frame_seq) {
    flap.send(hub, kHub, kPan, now, 0x08, frame_seq, {mode, 162, 12, 30, 0, 25, 1, 0, 2, 0, 3, 0});
  }

  void to_hub(uint8_t type, uint8_t frame_seq, const std::vector<uint8_t> &body) {
    flap.send(hub, kHub, kPan, now, type, frame_seq, body);
  }

  void advance_to_deadline() {
    uint64_t t = hub.next_deadline();
    CHECK(t != UINT64_MAX);
    CHECK(t >= now);
    now = t;
    hub.poll(now);
  }

  std::vector<SentFrame> take() {
    std::vector<SentFrame> out;
    for (auto &s : env.sent) {
      if (s.surenet)
        out.push_back(s);
    }
    env.sent.clear();
    return out;
  }
};

void test_mac_codec() {
  uint8_t psdu[kMaxPsdu];
  const uint8_t payload[] = {1, 2, 3};
  size_t n = build_data_frame(psdu, 7, kPan, eui(1), eui(9), payload, 3);
  CHECK(n == 2 + 1 + 2 + 8 + 8 + 3);
  CHECK(psdu[0] == 0x41 && psdu[1] == 0xcc);
  MacFrame f;
  CHECK(parse_mac_frame(psdu, n, f));
  CHECK(f.frame_type == kMacData && f.dsn == 7 && f.dst_pan == kPan && f.src_pan == kPan);
  CHECK(f.dst_ext == eui(1) && f.src_ext == eui(9));
  CHECK(f.payload_len == 3 && f.payload[2] == 3);
  uint8_t big[kMaxPsdu];
  CHECK(build_data_frame(big, 0, kPan, eui(1), eui(9), big, 110) == 0);

  n = build_beacon(psdu, 0x41, kPan, kHub, true, 2);
  const uint8_t beacon_on[] = {0x00, 0xc0, 0x41, 0x34, 0x12, 0x70, 0x71, 0x72, 0x73, 0x74,
                               0x75, 0x76, 0x77, 0xff, 0xcf, 0x00, 0x00, 0x7e, 0x02, 0x00};
  CHECK(n == sizeof(beacon_on) && std::memcmp(psdu, beacon_on, n) == 0);
  n = build_beacon(psdu, 0x42, kPan, kHub, false, 1);
  CHECK(psdu[13] == 0xff && psdu[14] == 0x4f && psdu[18] == 1);

  n = build_association_response(psdu, 5, kPan, eui(9), kHub, 1, 0);
  CHECK(psdu[0] == 0x63 && psdu[1] == 0xcc && psdu[n - 4] == 2 && psdu[n - 3] == 1 && psdu[n - 2] == 0 &&
        psdu[n - 1] == 0);
  CHECK(parse_mac_frame(psdu, n, f) && f.frame_type == kMacCommand && f.dst_ext == eui(9) && f.src_ext == kHub);

  psdu[0] |= 0x08;
  CHECK(!parse_mac_frame(psdu, n, f) || f.security);
  CHECK(!parse_mac_frame(psdu, 2, f));

  DuplicateFilter dup;
  MacFrame a;
  a.dsn = 3;
  a.src_mode = kAddrExtended;
  a.src_ext = eui(1);
  CHECK(!dup.is_duplicate(a));
  CHECK(dup.is_duplicate(a));
  a.dsn = 4;
  CHECK(!dup.is_duplicate(a));
  a.src_ext = eui(2);
  CHECK(!dup.is_duplicate(a));
  a.dsn = 3;
  a.src_ext = eui(1);
  CHECK(!dup.is_duplicate(a));
}

void test_crypto() {
  Key16 key = key_from(0x10);
  CHECK(xtea16_encrypt_block(0x12345678, key.data()) == 0xc0e56ad8);

  uint8_t msg[] = {0x13, 0x00, 0x09, 0x00, 0x01, 0x02, 0x03, 0x04, 0xb4};
  CHECK(xor_checksum(msg, 8) == msg[8]);
  legacy_stream(msg, sizeof(msg), key);
  const uint8_t expect[] = {0x18, 0x97, 0x69, 0xe4, 0x41, 0x93, 0xee, 0x0e, 0xd1};
  CHECK(std::memcmp(msg, expect, sizeof(msg)) == 0);
  legacy_stream(msg, sizeof(msg), key);
  CHECK(msg[0] == 0x13 && msg[8] == 0xb4);

  uint8_t run[40];
  for (int i = 0; i < 40; i++)
    run[i] = static_cast<uint8_t>(i);
  legacy_stream(run, sizeof(run), key);
  const uint8_t expect40[] = {0x0b, 0x96, 0x62, 0xe7, 0x44, 0x94, 0xeb, 0x0d, 0x6d, 0x76, 0x44, 0x9f, 0xf2, 0x0e,
                              0x68, 0x9a, 0xe2, 0x9f, 0x55, 0x18, 0xa3, 0x6a, 0x9b, 0x80, 0x07, 0xb0, 0x0e, 0x66,
                              0xec, 0xfb, 0x48, 0x06, 0x91, 0x3b, 0xcb, 0xd3, 0xe2, 0xc6, 0x72, 0x25};
  CHECK(std::memcmp(run, expect40, sizeof(run)) == 0);

  Key16 masked = mask_key(key, made_up_mask());
  for (uint8_t b : masked)
    CHECK(b == 0xb0);
}

std::vector<uint8_t> decrypt_body(const Flap &flap, const SentFrame &f) {
  std::vector<uint8_t> plain = f.body;
  legacy_stream(plain.data(), plain.size(), flap.key);
  return plain;
}

void test_awake_listener() {
  Rig r;
  r.awake(0, 0x31);
  CHECK(r.env.awakes.size() == 1);
  CHECK(r.env.awakes[0].battery_mv == 162 * 32);
  CHECK(r.env.awakes[0].device_rssi == 25);
  CHECK(r.env.awakes[0].raw_len == 12 && r.env.awakes[0].raw[1] == 162);
  CHECK(r.env.awakes[0].lqi == 200 && r.env.awakes[0].hub_rssi == -50);
  CHECK(r.env.online_events.size() == 1 && r.env.online_events[0]);
}

void test_unknown_and_foreign_frames() {
  Rig r;
  Flap stranger;
  stranger.mac = eui(0x50);
  stranger.send(r.hub, kHub, kPan, r.now, 0x08, 1, {0, 162, 12, 30, 0, 25});
  Flap f2;
  f2.send(r.hub, kHub, kPan + 1, r.now, 0x08, 2, {0, 162, 12, 30, 0, 25});
  f2.send(r.hub, eui(0x10), kPan, r.now, 0x08, 3, {0, 162, 12, 30, 0, 25});
  CHECK(r.take().empty());
  CHECK(r.env.awakes.empty());
}

void test_mode1_session() {
  Rig r;
  r.awake(1, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x09);
  CHECK(out[0].body.size() == 2 && out[0].body[0] == 0 && out[0].body[1] == 0);

  auto plain = Flap::plain_message(0x14, {0x0a, 0x00, 0x00, 0x01, 0x00, 0x02, 0x03, 0x04});
  r.to_hub(0x01, 0x32, r.flap.encrypt(plain));
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x02);
  CHECK(out[0].body.size() == 2 && out[0].body[0] == 0x32 && out[0].body[1] == 0);
  CHECK(r.env.app_cmds.size() == 1 && r.env.app_cmds[0] == 0x14);
  CHECK(r.env.app_bodies[0].size() == 8 && r.env.app_bodies[0][0] == 0x0a && r.env.app_bodies[0][7] == 0x04);

  r.to_hub(0x0a, 0x33, {0x00, 0x01});
  CHECK(r.take().empty());

  r.now += 5000000;
  r.awake(0, 0x34);
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);
  CHECK(out[0].body.size() == 1 && out[0].body[0] == 2);
}

void test_idle_awake() {
  Rig r;
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);
  CHECK(out[0].body.size() == 1 && out[0].body[0] == 1);
  CHECK(out[0].mac.dst_ext == r.flap.mac && out[0].mac.src_ext == kHub && out[0].mac.dst_pan == kPan);
  r.awake(0, 0x31);
  CHECK(r.take().empty());
  r.now += 5000000;
  r.awake(0, 0x32);
  out = r.take();
  CHECK(out.size() == 1 && out[0].body[0] == 2);
  CHECK(r.hub.next_deadline() == r.now + ticks_to_us(180000000) + 1);
}

void test_queued_message_and_resend() {
  Rig r;
  CHECK(r.hub.queue_app_message(r.flap.mac, 0x13, {1, 2, 3}));
  CHECK(!r.hub.queue_app_message(eui(0x55), 0x13, {1}));
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x01);
  CHECK(decrypt_body(r.flap, out[0]) == Flap::plain_message(0x13, {1, 2, 3}));
  uint8_t data_seq = out[0].seq;
  std::vector<uint8_t> first = out[0].body;

  r.advance_to_deadline();
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x01 && out[0].seq == data_seq && out[0].body == first);
  CHECK(r.now == 1000000 + ticks_to_us(25000) + 1);

  r.to_hub(0x02, 0x32, {data_seq, 0});
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);

  r.now += 5000000;
  r.awake(0, 0x33);
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);
}

void test_resend_gives_up() {
  Rig r;
  r.hub.queue_app_message(r.flap.mac, 0x13, {9});
  r.awake(0, 0x31);
  int data_frames = 0;
  for (int i = 0; i < 10; i++) {
    for (auto &f : r.take()) {
      if (f.type == 0x01)
        data_frames++;
      if (f.type == 0x0a) {
        CHECK(f.body.empty());
        CHECK(data_frames == 4);
        r.now += 5000000;
        r.awake(0, 0x40);
        auto again = r.take();
        CHECK(again.size() == 1 && again[0].type == 0x01);
        return;
      }
    }
    r.advance_to_deadline();
  }
  CHECK(false);
}

void test_refused_ack_ends_with_go_ahead() {
  Rig r;
  r.hub.queue_app_message(r.flap.mac, 0x13, {7});
  r.awake(0, 0x31);
  auto out = r.take();
  r.to_hub(0x02, 0x32, {out[0].seq, 0xff});
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x09);
  r.to_hub(0x0a, 0x33, {0, 1});
  r.now += 5000000;
  r.awake(0, 0x34);
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x01);
}

void test_key_renewal() {
  Rig r(false);
  r.env.next_key = r.flap.key;
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
  CHECK(out[0].body == std::vector<uint8_t>(16, 0xb0));
  Key16 key;
  bool renewal = false;
  CHECK(r.hub.device_state(r.flap.mac, nullptr, &renewal, &key));
  CHECK(renewal && key == r.flap.key);

  r.to_hub(0x03, 0x32, {out[0].seq, 0});
  out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);
  CHECK(r.hub.device_state(r.flap.mac, nullptr, &renewal, &key));
  CHECK(!renewal);
}

void test_key_ack_timeout() {
  Rig r(false);
  r.awake(0, 0x31);
  CHECK(r.take().size() == 1);
  r.advance_to_deadline();
  CHECK(r.take().empty());
  r.now += 5000000;
  r.awake(0, 0x32);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
}

void test_awake_mode3_requests_key() {
  Rig r;
  r.awake(3, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
}

void test_key_after_many_frames() {
  Rig r;
  for (int i = 0; i < 8; i++) {
    bool renewal = true;
    r.hub.device_state(r.flap.mac, nullptr, &renewal, nullptr);
    CHECK(!renewal);
    r.awake(1, static_cast<uint8_t>(0x10 + 3 * i));
    CHECK(r.take().size() == 1);
    r.to_hub(0x01, static_cast<uint8_t>(0x11 + 3 * i),
             r.flap.encrypt(Flap::plain_message(0x14, {static_cast<uint8_t>(i)})));
    r.to_hub(0x0a, static_cast<uint8_t>(0x12 + 3 * i), {0, 1});
    r.take();
    r.now += 5000000;
  }
  bool renewal = false;
  r.hub.device_state(r.flap.mac, nullptr, &renewal, nullptr);
  CHECK(renewal);
  r.awake(0, 0x60);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
}

void test_bad_checksum_forces_new_key() {
  Rig r;
  for (int i = 0; i < 8; i++) {
    r.awake(1, static_cast<uint8_t>(0x10 + 2 * i));
    r.take();
    auto plain = Flap::plain_message(0x14, {1, 2, 3});
    plain[5] ^= 0x01;
    r.to_hub(0x01, static_cast<uint8_t>(0x11 + 2 * i), r.flap.encrypt(plain));
    CHECK(r.take().empty());
    r.now += 5000000;
  }
  CHECK(r.env.app_cmds.empty());
  r.awake(0, 0x60);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
}

void test_mode_check() {
  Rig r;
  r.to_hub(0x13, 0x20, {6, 4});
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x14);
  CHECK(out[0].body.size() == 2 && out[0].body[0] == 0x20 && out[0].body[1] == 0);
  r.to_hub(0x13, 0x21, {5, 4});
  out = r.take();
  CHECK(out.size() == 1 && out[0].body[1] == 0xff);
  r.to_hub(0x13, 0x22, {6, 3});
  out = r.take();
  CHECK(out.size() == 1 && out[0].body[1] == 0);
  bool renewal = false;
  r.hub.device_state(r.flap.mac, nullptr, &renewal, nullptr);
  CHECK(renewal);
}

std::vector<uint8_t> association_request(const Eui64 &device, uint8_t type, uint8_t rssi) {
  std::vector<uint8_t> f{0x63, 0xcc, 0x00, 0xff, 0xff};
  f.insert(f.end(), kHub.begin(), kHub.end());
  f.insert(f.end(), device.begin(), device.end());
  f.insert(f.end(), {0x01, 0x00, type, rssi});
  return f;
}

std::vector<uint8_t> beacon_request(const Eui64 &device, uint8_t info) {
  std::vector<uint8_t> f{0x43, 0xc8, 0x3a, 0xff, 0xff, 0xff, 0xff};
  f.insert(f.end(), device.begin(), device.end());
  f.insert(f.end(), {0x07, info});
  return f;
}

void deliver(Rig &r, const std::vector<uint8_t> &psdu) { r.hub.receive(r.now, psdu.data(), psdu.size(), -60, 180); }

void test_association_of_known_device_without_pairing() {
  Rig r(false);
  CHECK(!r.hub.pairing_active());
  deliver(r, association_request(r.flap.mac, 6, 0x18));
  CHECK(r.env.sent.size() == 1);
  const auto &resp = r.env.sent[0];
  CHECK(resp.mac.frame_type == kMacCommand && resp.mac.fcf == 0xcc63);
  CHECK(resp.mac.dst_ext == r.flap.mac && resp.mac.src_ext == kHub);
  CHECK(resp.mac.payload_len == 4 && resp.mac.payload[0] == 2 && resp.mac.payload[1] == 1 && resp.mac.payload[2] == 0 &&
        resp.mac.payload[3] == 0);
  CHECK(r.env.associated.size() == 1 && r.env.associated[0] == r.flap.mac);
  CHECK(r.env.pairing_events.empty());
  CHECK(r.hub.device_count() == 1);
}

void test_pairing_of_new_device() {
  Rig r;
  Eui64 other = eui(0x50);
  deliver(r, association_request(other, 6, 0x17));
  CHECK(r.env.sent.empty());
  CHECK(!r.hub.is_known(other));

  r.hub.set_pairing(true, r.now);
  CHECK(r.hub.pairing_active());
  deliver(r, association_request(other, 6, 0x17));
  CHECK(r.env.sent.size() == 1 && r.env.sent[0].mac.payload[1] == 1);
  CHECK(r.hub.is_known(other));
  CHECK(!r.hub.pairing_active());
  CHECK((r.env.pairing_events == std::vector<bool>{true, false}));
  CHECK(r.hub.device_count() == 2);
  CHECK(r.env.devices_changed >= 1);

  auto list = r.hub.known_devices();
  CHECK(list.size() == 2 && list[1].mac == other && list[1].product_type == 6);

  Flap fresh;
  fresh.mac = other;
  r.env.next_key = fresh.key;
  r.env.sent.clear();
  fresh.send(r.hub, kHub, kPan, r.now, 0x08, 1, {0, 162, 12, 30, 0, 25});
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0e);
}

void test_pairing_window_expires() {
  Rig r;
  r.hub.set_pairing(true, r.now);
  CHECK(r.hub.next_deadline() == r.now + ticks_to_us(90000000) + 1);
  r.advance_to_deadline();
  CHECK(!r.hub.pairing_active());
  CHECK((r.env.pairing_events == std::vector<bool>{true, false}));
}

void test_beacon_request() {
  Rig r;
  deliver(r, beacon_request(r.flap.mac, 0x2f));
  CHECK(r.env.sent.size() == 1);
  const auto &b = r.env.sent[0].psdu;
  CHECK(b.size() == 20 && b[0] == 0x00 && b[1] == 0xc0);
  CHECK(b[13] == 0xff && b[14] == 0x4f && b[17] == 0x7e && b[18] == 2 && b[19] == 0);
  r.env.sent.clear();
  deliver(r, beacon_request(r.flap.mac, 0x0f));
  CHECK(r.env.sent.size() == 1 && r.env.sent[0].psdu[18] == 1);
  r.env.sent.clear();

  Eui64 other = eui(0x50);
  deliver(r, beacon_request(other, 0x2f));
  CHECK(r.env.sent.empty());
  r.hub.set_pairing(true, r.now);
  deliver(r, beacon_request(other, 0x2f));
  CHECK(r.env.sent.size() == 1 && r.env.sent[0].psdu[14] == 0xcf);
}

void test_refusal_is_not_sticky() {
  Rig r;
  auto frame = r.flap.encrypt(Flap::plain_message(0x14, {1, 2}));
  r.env.accept = false;
  r.to_hub(0x01, 0x50, frame);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x02 && out[0].body[0] == 0x50 && out[0].body[1] == 0xff);
  CHECK(r.env.app_cmds.size() == 1);

  r.env.accept = true;
  r.now += 5000000;
  r.to_hub(0x01, 0x50, frame);
  out = r.take();
  CHECK(out.size() == 1 && out[0].body[1] == 0);
  CHECK(r.env.app_cmds.size() == 2);

  r.now += 5000000;
  r.to_hub(0x01, 0x50, frame);
  out = r.take();
  CHECK(out.size() == 1 && out[0].body[1] == 0);
  CHECK(r.env.app_cmds.size() == 2);
}

void test_unpair_with_detach() {
  Rig r;
  r.hub.unpair_device(r.flap.mac, r.now);
  CHECK(r.hub.is_known(r.flap.mac));
  CHECK(r.hub.next_deadline() != UINT64_MAX);
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0b);
  r.to_hub(0x03, 0x32, {out[0].seq, 0});
  CHECK(!r.hub.is_known(r.flap.mac));
  CHECK(r.env.unpaired.size() == 1 && r.env.unpaired[0] == r.flap.mac);
  CHECK(r.hub.known_devices().empty());
  CHECK(r.take().empty());
}

void test_unpair_gives_up() {
  Rig r;
  r.hub.unpair_device(r.flap.mac, r.now);
  for (int i = 0; i < 20 && r.hub.is_known(r.flap.mac); i++)
    r.advance_to_deadline();
  CHECK(!r.hub.is_known(r.flap.mac));
}

void test_awake_mode2_unpairs() {
  Rig r;
  r.hub.queue_app_message(r.flap.mac, 0x13, {1});
  r.awake(2, 0x31);
  CHECK(!r.hub.is_known(r.flap.mac));
  CHECK(r.env.unpaired.size() == 1);
  r.now += 5000000;
  r.awake(0, 0x32);
  CHECK(r.hub.device_count() == 0);
}

void test_remove_device_and_restore() {
  Rig r;
  CHECK(r.hub.remove_device(r.flap.mac));
  CHECK(!r.hub.remove_device(r.flap.mac));
  CHECK(r.hub.device_count() == 0);
  Hub other(Rig::make_config(), r.env, r.env, r.env);
  other.restore_devices({{r.flap.mac, 6}, {eui(0x50), 3}});
  CHECK(other.device_count() == 2);
  CHECK(other.add_device(eui(0x60), 6));
  CHECK(other.known_devices().size() == 3);
}

void test_device_goes_offline() {
  Rig r;
  r.awake(0, 0x31);
  r.take();
  CHECK(r.hub.is_online(r.flap.mac));
  r.advance_to_deadline();
  CHECK(!r.hub.is_online(r.flap.mac));
  CHECK((r.env.online_events == std::vector<bool>{true, false}));
  CHECK(r.hub.next_deadline() == UINT64_MAX);
}

void test_message_limits() {
  Rig r;
  CHECK(!r.hub.queue_app_message(r.flap.mac, 0x13, std::vector<uint8_t>(0x5e, 0)));
  CHECK(r.hub.queue_app_message(r.flap.mac, 0x13, std::vector<uint8_t>(0x5d, 0)));
  r.hub.clear_app_messages(r.flap.mac);
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1 && out[0].type == 0x0a);
}

void test_pending_order_and_limit() {
  Rig r;
  for (uint8_t i = 0; i < 10; i++)
    r.hub.queue_app_message(r.flap.mac, 0x13, {i});
  r.awake(0, 0x31);
  auto out = r.take();
  CHECK(out.size() == 1);
  CHECK(decrypt_body(r.flap, out[0]) == Flap::plain_message(0x13, {2}));
}

}  // namespace

int main() {
  test_mac_codec();
  test_crypto();
  test_awake_listener();
  test_unknown_and_foreign_frames();
  test_idle_awake();
  test_mode1_session();
  test_queued_message_and_resend();
  test_resend_gives_up();
  test_refused_ack_ends_with_go_ahead();
  test_key_renewal();
  test_key_ack_timeout();
  test_awake_mode3_requests_key();
  test_key_after_many_frames();
  test_bad_checksum_forces_new_key();
  test_mode_check();
  test_association_of_known_device_without_pairing();
  test_pairing_of_new_device();
  test_pairing_window_expires();
  test_beacon_request();
  test_refusal_is_not_sticky();
  test_unpair_with_detach();
  test_unpair_gives_up();
  test_awake_mode2_unpairs();
  test_remove_device_and_restore();
  test_device_goes_offline();
  test_message_limits();
  test_pending_order_and_limit();
  std::printf("link_test ok\n");
  return 0;
}
