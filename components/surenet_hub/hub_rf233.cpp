#include "hub_rf233.h"

#include <algorithm>
#include <cstring>

namespace esphome::surenet_hub {

static constexpr size_t FCS_LENGTH = 2;
static constexpr size_t MAX_PHR = 127;
static constexpr uint8_t STATE_MASK = 0x1f;
static constexpr uint32_t POLL_STEP_US = 100;
static constexpr uint32_t TRANSMIT_TIMEOUT_MS = 50;

bool Rf233::read_(uint8_t reg, uint8_t &value) {
  const uint8_t tx[2] = {static_cast<uint8_t>(CMD_REG_READ | reg), 0};
  uint8_t rx[2] = {};
  if (!this->bus_.transfer(tx, rx, sizeof(tx)))
    return false;
  value = rx[1];
  return true;
}

bool Rf233::write_(uint8_t reg, uint8_t value) {
  const uint8_t tx[2] = {static_cast<uint8_t>(CMD_REG_WRITE | reg), value};
  return this->bus_.transfer(tx, nullptr, sizeof(tx));
}

bool Rf233::wait_state_(uint8_t want, uint32_t timeout_ms) {
  const uint32_t steps = timeout_ms * 1000 / POLL_STEP_US;
  for (uint32_t i = 0; i <= steps; i++) {
    uint8_t status = 0;
    if (this->read_(REG_TRX_STATUS, status)) {
      this->last_status_ = status & STATE_MASK;
      if (this->last_status_ == want)
        return true;
    }
    this->bus_.delay_us(POLL_STEP_US);
  }
  return false;
}

bool Rf233::fail_(const char *step, uint8_t got, uint8_t want) {
  this->start_error_ = {step, got, want};
  return false;
}

bool Rf233::configure_(const Rf233Config &config) {
  bool ok = this->write_(REG_IRQ_MASK, IRQ_TRX_END);
  ok &= this->write_(REG_TRX_CTRL_1, TRX_CTRL_1_TX_AUTO_CRC_ON);
  ok &= this->write_(REG_TRX_CTRL_2, TRX_CTRL_2_RX_SAFE_MODE);
  ok &= this->write_(REG_PHY_CC_CCA, 0x20 | (config.channel & 0x1f));
  ok &= this->write_(REG_SHORT_ADDR_0, 0xff);
  ok &= this->write_(REG_SHORT_ADDR_1, 0xff);
  ok &= this->write_(REG_PAN_ID_0, config.pan_id & 0xff);
  ok &= this->write_(REG_PAN_ID_1, config.pan_id >> 8);
  for (size_t i = 0; i < config.eui.size(); i++)
    ok &= this->write_(REG_IEEE_ADDR_0 + i, config.eui[i]);
  ok &= this->write_(REG_XAH_CTRL_0, XAH_CTRL_0_NO_RETRY_NO_CSMA);
  ok &= this->write_(REG_XAH_CTRL_1, config.promiscuous ? XAH_CTRL_1_AACK_PROM_MODE : 0);
  const uint8_t seed =
      CSMA_SEED_1_AACK_FVN_ANY | CSMA_SEED_1_AACK_I_AM_COORD | (config.frame_pending ? CSMA_SEED_1_AACK_SET_PD : 0);
  ok &= this->write_(REG_CSMA_SEED_1, seed);
  if (!ok)
    return this->fail_("config write", 0, 0);
  uint8_t readback = 0;
  if (!this->read_(REG_CSMA_SEED_1, readback))
    return this->fail_("config readback transfer", 0, seed);
  return readback == seed || this->fail_("config readback", readback, seed);
}

bool Rf233::start(const Rf233Config &config) {
  this->running_ = false;
  this->config_ = config;
  this->bus_.set_sleep_tr(false);
  this->bus_.set_reset(true);
  this->bus_.delay_us(2000);
  this->bus_.set_reset(false);
  this->bus_.delay_us(5000);

  uint8_t part = 0;
  if (!this->read_(REG_PART_NUM, part))
    return this->fail_("PART_NUM transfer", 0, PART_AT86RF233);
  if (part != PART_AT86RF233)
    return this->fail_("PART_NUM", part, PART_AT86RF233);
  // After the reset the radio sits in P_ON and ignores register writes until TRX_OFF.
  this->last_status_ = 0;
  if (!this->write_(REG_TRX_STATE, STATE_TRX_OFF))
    return this->fail_("TRX_OFF write", 0, STATE_TRX_OFF);
  if (!this->wait_state_(STATE_TRX_OFF, 100))
    return this->fail_("P_ON to TRX_OFF", this->last_status_, STATE_TRX_OFF);
  if (!this->configure_(config))
    return false;
  uint8_t irq = 0;
  this->read_(REG_IRQ_STATUS, irq);
  this->frame_pending_ = config.frame_pending;
  this->last_status_ = 0;
  if (!this->write_(REG_TRX_STATE, STATE_RX_AACK_ON))
    return this->fail_("RX_AACK_ON write", 0, STATE_RX_AACK_ON);
  if (!this->wait_state_(STATE_RX_AACK_ON, 10))
    return this->fail_("RX_AACK_ON wait", this->last_status_, STATE_RX_AACK_ON);
  this->running_ = true;
  this->active_ = true;
  return true;
}

void Rf233::stop() {
  this->active_ = false;
  if (!this->running_)
    return;
  this->write_(REG_TRX_STATE, CMD_FORCE_TRX_OFF);
  this->running_ = false;
}

bool Rf233::set_frame_pending(bool pending) {
  this->frame_pending_ = pending;
  this->config_.frame_pending = pending;
  if (!this->running_)
    return true;
  uint8_t seed = 0;
  if (!this->read_(REG_CSMA_SEED_1, seed))
    return false;
  seed = pending ? (seed | CSMA_SEED_1_AACK_SET_PD) : (seed & ~CSMA_SEED_1_AACK_SET_PD);
  return this->write_(REG_CSMA_SEED_1, seed);
}

bool Rf233::read_frame_(Rf233Frame &frame) {
  // The buffer holds PHR, the PSDU with its FCS and then the LQI. SPI mode 0 returns a dummy byte first.
  uint8_t tx[2 + MAX_PHR + 1] = {CMD_FRAME_READ};
  uint8_t rx[sizeof(tx)] = {};
  if (!this->bus_.transfer(tx, rx, 2))
    return false;
  const size_t phr = rx[1];
  if (phr < FCS_LENGTH || phr > MAX_PHR)
    return false;
  if (!this->bus_.transfer(tx, rx, 2 + phr + 1))
    return false;
  frame.length = phr - FCS_LENGTH;
  memcpy(frame.data, rx + 2, frame.length);
  frame.lqi = rx[2 + phr];
  return true;
}

bool Rf233::service(Rf233Sink &sink) {
  if (!this->running_)
    return true;
  uint8_t irq = 0;
  if (!this->read_(REG_IRQ_STATUS, irq))
    return false;
  if ((irq & IRQ_TRX_END) == 0)
    return true;
  uint8_t ed = 0xff;
  this->read_(REG_PHY_ED_LEVEL, ed);
  Rf233Frame frame;
  if (!this->read_frame_(frame))
    return false;
  if (frame.length == 0)
    return true;
  frame.rssi = ed > 84 ? -127 : static_cast<int8_t>(RSSI_BASE_DBM + ed);
  sink.on_frame(frame);
  return true;
}

bool Rf233::poll(Rf233Sink &sink) {
  if (!this->active_)
    return true;
  if (!this->running_)
    return this->start(this->config_);
  if (!this->service(sink))
    return false;
  uint8_t status = 0;
  if (!this->read_(REG_TRX_STATUS, status))
    return false;
  status &= STATE_MASK;
  if (status == STATE_RX_AACK_ON || status == STATE_BUSY_RX_AACK)
    return true;
  return this->back_to_receive_() || this->start(this->config_);
}

bool Rf233::back_to_receive_() {
  uint8_t status = 0;
  this->write_(REG_TRX_STATE, CMD_FORCE_TRX_OFF);
  this->wait_state_(STATE_TRX_OFF, 5);
  this->read_(REG_IRQ_STATUS, status);
  return this->write_(REG_TRX_STATE, STATE_RX_AACK_ON) && this->wait_state_(STATE_RX_AACK_ON, 10);
}

bool Rf233::transmit(const uint8_t *psdu, size_t length, Rf233Sink &sink) {
  if (!this->running_ || length == 0 || length + FCS_LENGTH > MAX_PHR)
    return false;
  if (!this->write_(REG_TRX_STATE, STATE_TX_ARET_ON) || !this->wait_state_(STATE_TX_ARET_ON, 5)) {
    this->back_to_receive_();
    return false;
  }
  // A frame that finished while the state changed still sits in the buffer.
  this->service(sink);

  uint8_t tx[2 + MAX_PHR];
  tx[0] = CMD_FRAME_WRITE;
  tx[1] = static_cast<uint8_t>(length + FCS_LENGTH);
  memcpy(tx + 2, psdu, length);
  if (!this->bus_.transfer(tx, nullptr, 2 + length)) {
    this->back_to_receive_();
    return false;
  }
  this->bus_.set_sleep_tr(true);
  this->bus_.delay_us(2);
  this->bus_.set_sleep_tr(false);

  bool done = false;
  for (uint32_t i = 0; i < TRANSMIT_TIMEOUT_MS * 1000 / POLL_STEP_US && !done; i++) {
    uint8_t irq = 0;
    done = this->read_(REG_IRQ_STATUS, irq) && (irq & IRQ_TRX_END) != 0;
    if (!done)
      this->bus_.delay_us(POLL_STEP_US);
  }
  uint8_t state = 0;
  const bool read_ok = done && this->read_(REG_TRX_STATE, state);
  const uint8_t trac = state >> 5;
  const bool back = done ? (this->write_(REG_TRX_STATE, STATE_RX_AACK_ON) && this->wait_state_(STATE_RX_AACK_ON, 10))
                         : this->back_to_receive_();
  if (!back)
    this->back_to_receive_();
  return read_ok && (trac == 0 || trac == 1);
}

}  // namespace esphome::surenet_hub
