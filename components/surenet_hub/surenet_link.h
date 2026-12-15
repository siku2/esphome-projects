#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "surenet_mac.h"
#include "surenet_tables.h"
#include "surenet_types.h"

namespace surenet {

constexpr size_t kMaxDevices = 60;

struct HubConfig {
  Eui64 eui{};
  uint16_t pan_id = 0;
  Key16 key_mask{};
};

class Transmit {
 public:
  virtual ~Transmit() = default;
  // PSDU without FCS.
  virtual void transmit(const uint8_t *psdu, size_t len) = 0;
};

class RandomSource {
 public:
  virtual ~RandomSource() = default;
  virtual void random_key(Key16 &out) = 0;
};

struct AwakeReport {
  uint8_t mode = 0;
  uint16_t battery_mv = 0;
  uint8_t device_rssi = 0;
  int8_t hub_rssi = 0;
  uint8_t lqi = 0;
  const uint8_t *raw = nullptr;
  size_t raw_len = 0;
};

class Listener {
 public:
  virtual ~Listener() = default;
  // Return true to ack the message with result 0, false to refuse it with result 0xff.
  virtual bool on_app_message(const Eui64 &device, uint16_t cmd, const uint8_t *body, size_t len) = 0;
  virtual void on_associated(const Eui64 &, uint8_t, uint8_t) {}
  virtual void on_awake(const Eui64 &, const AwakeReport &) {}
  virtual void on_device_online(const Eui64 &, bool) {}
  virtual void on_device_unpaired(const Eui64 &) {}
  virtual void on_pairing_changed(bool) {}
  // The list from Hub::known_devices() changed and should be saved.
  virtual void on_devices_changed() {}
};

struct KnownDevice {
  Eui64 mac{};
  uint8_t product_type = 0;
};

class Hub {
 public:
  Hub(const HubConfig &config, Transmit &tx, RandomSource &random, Listener &listener);

  void receive(uint64_t now_us, const uint8_t *psdu, size_t len, int8_t rssi, uint8_t lqi);
  void poll(uint64_t now_us);
  // Time of the next poll() that has work to do, or UINT64_MAX.
  uint64_t next_deadline() const;

  // Queues [cmd][len][body][checksum] for the next conversation with the device.
  bool queue_app_message(const Eui64 &device, uint16_t cmd, const std::vector<uint8_t> &body);
  // Drops one queued message. Returns false when it is not waiting.
  bool cancel_app_message(const Eui64 &device, uint16_t cmd, const std::vector<uint8_t> &body);
  void clear_app_messages(const Eui64 &device);

  void set_pairing(bool on, uint64_t now_us);
  bool pairing_active() const { return pairing_active_; }

  void restore_devices(const std::vector<KnownDevice> &devices);
  std::vector<KnownDevice> known_devices() const;
  bool add_device(const Eui64 &mac, uint8_t product_type);
  // Removes the device at once. Use unpair_device() to tell the device first.
  bool remove_device(const Eui64 &mac);
  // Sends a detach at the next awake report, then removes the device.
  void unpair_device(const Eui64 &mac, uint64_t now_us);
  bool is_known(const Eui64 &mac) const;
  bool is_online(const Eui64 &mac) const;
  size_t device_count() const;

  // State access for tests and for the replay.
  uint8_t hub_seq() const { return hub_seq_; }
  void set_hub_seq(uint8_t seq) { hub_seq_ = seq; }
  bool device_state(const Eui64 &mac, uint8_t *counter, bool *key_renewal, Key16 *key) const;
  void set_device_state(const Eui64 &mac, const uint8_t *counter, const bool *key_renewal, const Key16 *key);

 private:
  struct Device {
    bool used = false;
    bool paired = false;
    bool associated = false;
    bool online = false;
    Eui64 mac{};
    uint8_t product_type = 0;
    uint8_t device_rssi = 0;
    uint8_t link_quality = 0;
    uint64_t last_heard = 0;
    Key16 key{};
    uint8_t crc_errors = 0;
    bool key_renewal = false;
    bool session = false;
    uint8_t awake_mode = 0;
    uint8_t counter = 0;
    bool detach = false;
    uint8_t frame_count = 0;
  };

  enum class Conv { Idle, Select, WaitSettle, Send, WaitAck, WaitEnd, WaitDetachAck, WaitKeyAck, AfterData, SendEnd };
  enum class Unpair { Idle, Scan, Wait, Save };

  Device *find(const Eui64 &mac);
  const Device *find(const Eui64 &mac) const;
  Device *find_paired(const Eui64 &mac);
  int index_of(const Device *d) const { return static_cast<int>(d - devices_.data()); }

  void handle_command(const MacFrame &f);
  void handle_beacon_request(const MacFrame &f);
  void handle_association_request(const MacFrame &f);
  void handle_data(const MacFrame &f, int8_t rssi, uint8_t lqi);
  void handle_awake(Device &d, const uint8_t *body, size_t len, int8_t rssi, uint8_t lqi);
  void handle_app_frame(Device &d, uint8_t seq, const uint8_t *body, size_t len, bool reevaluation);

  bool device_associated(const Eui64 &mac, uint8_t product_type, uint8_t device_rssi);
  uint16_t allocate_short_address(const Eui64 &mac);
  void wipe(size_t index);
  void count_error(Device &d);
  void new_key(Device &d);

  int send_frame(uint8_t type, const Eui64 &dst, const uint8_t *payload, size_t len, int seq = -1);
  void send_ack(uint8_t type, const Eui64 &dst, uint8_t seq, uint8_t result);
  void transmit_mac(const uint8_t *psdu, size_t len);

  void run();
  bool conversation_step();
  bool unpair_step();
  void expire_pairing();
  void scan_offline();

  HubConfig cfg_;
  Transmit &tx_;
  RandomSource &random_;
  Listener &listener_;

  uint64_t now_ = 0;
  uint8_t hub_seq_ = 0;
  uint8_t dsn_ = 0;
  uint8_t bsn_ = 0;
  uint8_t beacon_variant_ = 2;
  DuplicateFilter mac_filter_;

  std::array<Device, kMaxDevices> devices_{};
  std::array<Eui64, kMaxDevices> short_addresses_{};
  DedupeTable dedupe_;
  AckTable ack_data_;
  AckTable ack_control_;
  PendingTable pending_;

  bool pairing_active_ = false;
  uint64_t pairing_start_ = 0;

  Conv conv_ = Conv::Idle;
  size_t current_ = 0;
  int conv_seq_ = -1;
  uint64_t conv_timer_ = 0;
  uint8_t conv_retries_ = 0;
  PendingTable::Message conv_message_{};
  bool session_end_ = false;
  uint64_t last_rx_ = 0;

  Unpair unpair_ = Unpair::Idle;
  uint64_t unpair_mask_ = 0;
  size_t unpair_index_ = 0;
  uint64_t unpair_timer_ = 0;
};

}  // namespace surenet
