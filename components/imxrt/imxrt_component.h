#pragma once
#include "esphome/core/defines.h"
#ifdef USE_IMXRT
#include "esphome/core/component.h"

namespace esphome::imxrt {

#ifdef USE_IMXRT_MDNS
/// Writes the Ethernet MAC address into the mDNS TXT record.
void update_mdns_mac();
#endif

/// Feeds WDOG1 and confirms or reverts the running MCUboot image.
class ImxrtComponent : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_confirm_after_s(uint32_t seconds) { this->confirm_after_ms_ = seconds * 1000; }
  void set_revert_after_s(uint32_t seconds) { this->revert_after_ms_ = seconds * 1000; }
  void set_watchdog_timeout_s(uint32_t seconds) { this->watchdog_timeout_s_ = seconds; }

  bool is_confirmed() const { return this->confirmed_; }

 protected:
  void read_reset_cause_();
  void setup_watchdog_();
  void feed_watchdog_();
  bool is_ready_to_confirm_() const;
  void try_confirm_(uint32_t now);

  uint32_t confirm_after_ms_{60000};
  uint32_t revert_after_ms_{300000};
  uint32_t watchdog_timeout_s_{30};
  uint32_t last_loop_ms_{0};
  uint32_t ready_since_ms_{0};
  uint32_t next_confirm_try_ms_{0};
  uint32_t reset_status_{0};
  uint16_t watchdog_reset_status_{0};
  bool ready_{false};
  bool confirmed_{false};
  bool watchdog_running_{false};
};

}  // namespace esphome::imxrt
#endif
