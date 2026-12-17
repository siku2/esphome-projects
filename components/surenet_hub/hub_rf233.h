#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::surenet_hub {

/// What the AT86RF233 driver needs from the board. A transfer keeps chip select low for all bytes.
class Rf233Bus {
 public:
  virtual ~Rf233Bus() = default;
  virtual bool transfer(const uint8_t *tx, uint8_t *rx, size_t length) = 0;
  virtual void set_reset(bool asserted) = 0;
  virtual void set_sleep_tr(bool high) = 0;
  virtual void delay_us(uint32_t us) = 0;
};

struct Rf233Frame {
  static constexpr size_t MAX_PSDU = 125;
  uint8_t length{0};
  int8_t rssi{0};
  uint8_t lqi{0};
  uint8_t data[MAX_PSDU]{};
};

class Rf233Sink {
 public:
  virtual ~Rf233Sink() = default;
  /// The PSDU has no FCS.
  virtual void on_frame(const Rf233Frame &frame) = 0;
};

struct Rf233Config {
  /// In air order, the least significant byte first.
  std::array<uint8_t, 8> eui{};
  uint16_t pan_id{0xffff};
  uint8_t channel{15};
  /// Pass every frame on and let the core filter. The hardware only acknowledges frames addressed to us.
  bool promiscuous{false};
  /// Set the frame pending bit in every acknowledgement.
  bool frame_pending{false};
};

/// Why start() failed. The values are what the chip returned and what the driver expected.
struct Rf233StartError {
  const char *step{nullptr};
  uint8_t got{0};
  uint8_t want{0};
};

/// The AT86RF233 as a PAN coordinator in extended operating mode (RX_AACK and TX_ARET).
/// The caller serializes all calls.
class Rf233 {
 public:
  explicit Rf233(Rf233Bus &bus) : bus_(bus) {}

  bool start(const Rf233Config &config);
  void stop();
  bool running() const { return this->running_; }
  /// True from a successful start() until stop(), also while a recovery is under way.
  bool active() const { return this->active_; }
  const Rf233StartError &start_error() const { return this->start_error_; }

  /// Reads the interrupt status and passes a received frame to the sink. Returns false when an SPI transfer failed.
  bool service(Rf233Sink &sink);

  /// Safety check for a slow timer. Services the interrupt, then returns the radio to receive or restarts it.
  /// Returns false when the caller should try again soon.
  bool poll(Rf233Sink &sink);

  /// Sends a PSDU without the FCS. No CSMA and no retries. Returns false when the ACK is missing.
  /// A frame that arrived just before the transmission goes to the sink first.
  bool transmit(const uint8_t *psdu, size_t length, Rf233Sink &sink);

  bool set_frame_pending(bool pending);

  static constexpr uint8_t REG_TRX_STATUS = 0x01;
  static constexpr uint8_t REG_TRX_STATE = 0x02;
  static constexpr uint8_t REG_TRX_CTRL_1 = 0x04;
  static constexpr uint8_t REG_PHY_ED_LEVEL = 0x07;
  static constexpr uint8_t REG_PHY_CC_CCA = 0x08;
  static constexpr uint8_t REG_TRX_CTRL_2 = 0x0c;
  static constexpr uint8_t REG_IRQ_MASK = 0x0e;
  static constexpr uint8_t REG_IRQ_STATUS = 0x0f;
  static constexpr uint8_t REG_XAH_CTRL_1 = 0x17;
  static constexpr uint8_t REG_PART_NUM = 0x1c;
  static constexpr uint8_t REG_SHORT_ADDR_0 = 0x20;
  static constexpr uint8_t REG_SHORT_ADDR_1 = 0x21;
  static constexpr uint8_t REG_PAN_ID_0 = 0x22;
  static constexpr uint8_t REG_PAN_ID_1 = 0x23;
  static constexpr uint8_t REG_IEEE_ADDR_0 = 0x24;
  static constexpr uint8_t REG_XAH_CTRL_0 = 0x2c;
  static constexpr uint8_t REG_CSMA_SEED_1 = 0x2e;

  static constexpr uint8_t CMD_REG_READ = 0x80;
  static constexpr uint8_t CMD_REG_WRITE = 0xc0;
  static constexpr uint8_t CMD_FRAME_READ = 0x20;
  static constexpr uint8_t CMD_FRAME_WRITE = 0x60;

  static constexpr uint8_t STATE_TRX_OFF = 0x08;
  static constexpr uint8_t STATE_RX_AACK_ON = 0x16;
  static constexpr uint8_t STATE_BUSY_RX_AACK = 0x16 + 0x08;
  static constexpr uint8_t STATE_TX_ARET_ON = 0x19;
  static constexpr uint8_t CMD_FORCE_TRX_OFF = 0x03;

  static constexpr uint8_t PART_AT86RF233 = 0x0b;
  static constexpr uint8_t IRQ_TRX_END = 0x08;
  static constexpr uint8_t TRX_CTRL_1_TX_AUTO_CRC_ON = 0x20;
  static constexpr uint8_t TRX_CTRL_2_RX_SAFE_MODE = 0x80;
  static constexpr uint8_t XAH_CTRL_0_NO_RETRY_NO_CSMA = 0x0e;
  static constexpr uint8_t XAH_CTRL_1_AACK_PROM_MODE = 0x02;
  static constexpr uint8_t CSMA_SEED_1_AACK_I_AM_COORD = 0x08;
  static constexpr uint8_t CSMA_SEED_1_AACK_SET_PD = 0x20;
  static constexpr uint8_t CSMA_SEED_1_AACK_FVN_ANY = 0xc0;

  static constexpr int RSSI_BASE_DBM = -94;

 protected:
  bool read_(uint8_t reg, uint8_t &value);
  bool write_(uint8_t reg, uint8_t value);
  bool wait_state_(uint8_t want, uint32_t timeout_ms);
  bool configure_(const Rf233Config &config);
  bool read_frame_(Rf233Frame &frame);
  bool back_to_receive_();
  bool fail_(const char *step, uint8_t got, uint8_t want);

  Rf233Bus &bus_;
  Rf233Config config_;
  Rf233StartError start_error_;
  uint8_t last_status_{0};
  bool running_{false};
  bool active_{false};
  bool frame_pending_{false};
};

}  // namespace esphome::surenet_hub
