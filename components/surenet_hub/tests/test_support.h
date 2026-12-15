#pragma once

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "../surenet_crypto.h"
#include "../surenet_link.h"

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);   \
      std::exit(1);                                                          \
    }                                                                        \
  } while (0)

namespace surenet {
namespace test {

inline Key16 made_up_mask() {
  Key16 k{};
  for (size_t i = 0; i < k.size(); i++) k[i] = static_cast<uint8_t>(0xa0 + i);
  return k;
}

inline Key16 key_from(uint8_t first) {
  Key16 k{};
  for (size_t i = 0; i < k.size(); i++) k[i] = static_cast<uint8_t>(first + i);
  return k;
}

inline Eui64 eui(uint8_t first) {
  Eui64 e{};
  for (size_t i = 0; i < e.size(); i++) e[i] = static_cast<uint8_t>(first + i);
  return e;
}

struct SentFrame {
  bool surenet = false;
  MacFrame mac;
  std::vector<uint8_t> psdu;
  uint8_t type = 0;
  uint8_t seq = 0;
  std::vector<uint8_t> body;
};

struct Env : Transmit, RandomSource, Listener {
  std::vector<SentFrame> sent;
  Key16 next_key = key_from(0x10);
  int app_accept_count = 0;
  bool accept = true;
  std::vector<std::vector<uint8_t>> app_bodies;
  std::vector<uint16_t> app_cmds;
  std::vector<Eui64> associated;
  std::vector<Eui64> unpaired;
  std::vector<AwakeReport> awakes;
  std::vector<uint16_t> awake_battery;
  std::vector<bool> online_events;
  std::vector<bool> pairing_events;
  int devices_changed = 0;

  void transmit(const uint8_t *psdu, size_t len) override {
    SentFrame s;
    s.psdu.assign(psdu, psdu + len);
    CHECK(parse_mac_frame(psdu, len, s.mac));
    if (s.mac.frame_type == kMacData) {
      s.surenet = true;
      s.type = s.mac.payload[0];
      s.seq = s.mac.payload[1];
      s.body.assign(s.mac.payload + 2, s.mac.payload + s.mac.payload_len);
    }
    sent.push_back(s);
  }
  void random_key(Key16 &out) override { out = next_key; }
  bool on_app_message(const Eui64 &, uint16_t cmd, const uint8_t *body, size_t len) override {
    app_cmds.push_back(cmd);
    app_bodies.emplace_back(body, body + len);
    return accept;
  }
  void on_associated(const Eui64 &mac, uint8_t, uint8_t) override { associated.push_back(mac); }
  void on_awake(const Eui64 &, const AwakeReport &r) override {
    awakes.push_back(r);
    awake_battery.push_back(r.battery_mv);
  }
  void on_device_online(const Eui64 &, bool online) override { online_events.push_back(online); }
  void on_device_unpaired(const Eui64 &mac) override { unpaired.push_back(mac); }
  void on_pairing_changed(bool active) override { pairing_events.push_back(active); }
  void on_devices_changed() override { devices_changed++; }
};

// Plays the device side of the link.
struct Flap {
  Eui64 mac = eui(0x40);
  Key16 key = key_from(0x10);
  uint8_t seq = 0x30;
  uint8_t dsn = 0;
  uint8_t product_type = 6;

  void send(Hub &hub, const Eui64 &hub_eui, uint16_t pan, uint64_t now, uint8_t type, uint8_t frame_seq,
            const std::vector<uint8_t> &body) {
    std::vector<uint8_t> msdu{type, frame_seq};
    msdu.insert(msdu.end(), body.begin(), body.end());
    uint8_t psdu[kMaxPsdu];
    size_t n = build_data_frame(psdu, dsn++, pan, hub_eui, mac, msdu.data(), msdu.size());
    hub.receive(now, psdu, n, -50, 200);
  }

  static std::vector<uint8_t> plain_message(uint16_t cmd, const std::vector<uint8_t> &body) {
    std::vector<uint8_t> m{static_cast<uint8_t>(cmd), static_cast<uint8_t>(cmd >> 8),
                           static_cast<uint8_t>(body.size() + 5), 0};
    m.insert(m.end(), body.begin(), body.end());
    m.push_back(xor_checksum(m.data(), m.size()));
    return m;
  }

  std::vector<uint8_t> encrypt(std::vector<uint8_t> plain) const {
    legacy_stream(plain.data(), plain.size(), key);
    return plain;
  }
};

}  // namespace test
}  // namespace surenet
