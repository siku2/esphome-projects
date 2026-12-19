#include <vector>

#include "../hub_rf233.h"
#include "test_support.h"

using namespace esphome::surenet_hub;

namespace {

/// A register level model of the radio. Writes in P_ON are ignored like on the real chip.
class FakeRadio : public Rf233Bus {
 public:
  uint8_t reg[64] = {};
  uint8_t state = 0x00;
  bool reset_asserted = false;
  bool sleep_tr = false;
  int sleep_tr_pulses = 0;
  int transfers_before_trx_off = 0;
  uint8_t part = 0x0b;
  uint8_t trac_after_tx = 0;
  bool tx_end_comes = true;
  bool fail_transfers = false;
  uint8_t readback_xor = 0;
  bool stuck_in_p_on = false;
  std::vector<uint8_t> frame_buffer;
  std::vector<uint8_t> sent;
  uint8_t pending_irq = 0;
  uint8_t lqi = 0;
  std::vector<uint8_t> log;

  bool transfer(const uint8_t *tx, uint8_t *rx, size_t length) override {
    if (fail_transfers)
      return false;
    if (rx != nullptr)
      memset(rx, 0, length);
    const uint8_t cmd = tx[0];
    if (cmd == Rf233::CMD_FRAME_READ) {
      for (size_t i = 1; i < length; i++)
        rx[i] = i - 1 < frame_buffer.size() ? frame_buffer[i - 1] : 0;
    } else if (cmd == Rf233::CMD_FRAME_WRITE) {
      sent.assign(tx + 1, tx + length);
    } else if ((cmd & 0xc0) == Rf233::CMD_REG_READ) {
      rx[1] = read(cmd & 0x3f);
    } else if ((cmd & 0xc0) == Rf233::CMD_REG_WRITE) {
      write(cmd & 0x3f, tx[1]);
    }
    return true;
  }

  uint8_t read(uint8_t r) {
    switch (r) {
      case Rf233::REG_TRX_STATUS:
        return state;
      case Rf233::REG_TRX_STATE:
        return static_cast<uint8_t>((trac_after_tx << 5) | state);
      case Rf233::REG_PART_NUM:
        return part;
      case Rf233::REG_CSMA_SEED_1:
        return reg[r] ^ readback_xor;
      case Rf233::REG_IRQ_STATUS: {
        const uint8_t v = pending_irq;
        pending_irq = 0;
        return v;
      }
      default:
        return reg[r];
    }
  }

  void write(uint8_t r, uint8_t v) {
    if (r == Rf233::REG_TRX_STATE) {
      if (stuck_in_p_on)
        return;
      if (v == Rf233::STATE_TRX_OFF || v == Rf233::CMD_FORCE_TRX_OFF)
        state = Rf233::STATE_TRX_OFF;
      else if (state != 0x00)
        state = v;
      return;
    }
    if (state == 0x00)
      return;
    reg[r] = v;
  }

  void set_reset(bool asserted) override {
    if (asserted) {
      memset(reg, 0, sizeof(reg));
      state = 0x00;
    }
    reset_asserted = asserted;
  }

  void set_sleep_tr(bool high) override {
    if (high && !sleep_tr && state == Rf233::STATE_TX_ARET_ON) {
      sleep_tr_pulses++;
      if (tx_end_comes)
        pending_irq |= Rf233::IRQ_TRX_END;
    }
    sleep_tr = high;
  }

  void delay_us(uint32_t) override {}

  void receive(const std::vector<uint8_t> &psdu, uint8_t ed, uint8_t lqi_value) {
    frame_buffer.clear();
    frame_buffer.push_back(static_cast<uint8_t>(psdu.size() + 2));
    frame_buffer.insert(frame_buffer.end(), psdu.begin(), psdu.end());
    frame_buffer.push_back(0xaa);
    frame_buffer.push_back(0xbb);
    frame_buffer.push_back(lqi_value);
    reg[Rf233::REG_PHY_ED_LEVEL] = ed;
    pending_irq |= Rf233::IRQ_TRX_END;
  }
};

struct Collect : Rf233Sink {
  std::vector<Rf233Frame> frames;
  void on_frame(const Rf233Frame &frame) override { frames.push_back(frame); }
};

Rf233Config make_config() {
  Rf233Config config;
  for (size_t i = 0; i < config.eui.size(); i++)
    config.eui[i] = static_cast<uint8_t>(0x10 + i);
  config.pan_id = 0x1234;
  config.channel = 15;
  return config;
}

void test_start_configures_after_trx_off() {
  FakeRadio radio;
  Rf233 rf(radio);
  CHECK(rf.start(make_config()));
  CHECK(rf.running());
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);
  CHECK(radio.reg[Rf233::REG_PHY_CC_CCA] == (0x20 | 15));
  CHECK(radio.reg[Rf233::REG_PAN_ID_0] == 0x34);
  CHECK(radio.reg[Rf233::REG_PAN_ID_1] == 0x12);
  for (int i = 0; i < 8; i++)
    CHECK(radio.reg[Rf233::REG_IEEE_ADDR_0 + i] == 0x10 + i);
  CHECK(radio.reg[Rf233::REG_IRQ_MASK] == Rf233::IRQ_TRX_END);
  CHECK(radio.reg[Rf233::REG_TRX_CTRL_1] == Rf233::TRX_CTRL_1_TX_AUTO_CRC_ON);
  CHECK(radio.reg[Rf233::REG_TRX_CTRL_2] == Rf233::TRX_CTRL_2_RX_SAFE_MODE);
  CHECK(radio.reg[Rf233::REG_XAH_CTRL_1] == 0);
  CHECK(radio.reg[Rf233::REG_CSMA_SEED_1] == 0xc8);
  CHECK(!radio.sleep_tr);
}

void test_start_options() {
  FakeRadio radio;
  Rf233 rf(radio);
  Rf233Config config = make_config();
  config.promiscuous = true;
  config.frame_pending = true;
  CHECK(rf.start(config));
  CHECK(radio.reg[Rf233::REG_XAH_CTRL_1] == Rf233::XAH_CTRL_1_AACK_PROM_MODE);
  CHECK(radio.reg[Rf233::REG_CSMA_SEED_1] == 0xe8);
  CHECK(rf.set_frame_pending(false));
  CHECK(radio.reg[Rf233::REG_CSMA_SEED_1] == 0xc8);
}

void test_start_fails_on_wrong_part() {
  FakeRadio radio;
  radio.part = 0x07;
  Rf233 rf(radio);
  CHECK(!rf.start(make_config()));
  CHECK(!rf.running());
}

void test_start_reports_the_failed_step() {
  FakeRadio radio;
  radio.part = 0x07;
  Rf233 rf(radio);
  CHECK(!rf.start(make_config()));
  CHECK(strcmp(rf.start_error().step, "PART_NUM") == 0);
  CHECK(rf.start_error().got == 0x07);
  CHECK(rf.start_error().want == Rf233::PART_AT86RF233);

  FakeRadio stuck;
  stuck.stuck_in_p_on = true;
  Rf233 rf_stuck(stuck);
  CHECK(!rf_stuck.start(make_config()));
  CHECK(strcmp(rf_stuck.start_error().step, "P_ON to TRX_OFF") == 0);
  CHECK(rf_stuck.start_error().got == 0);
  CHECK(rf_stuck.start_error().want == Rf233::STATE_TRX_OFF);

  FakeRadio bad_readback;
  bad_readback.readback_xor = 0x01;
  Rf233 rf_readback(bad_readback);
  CHECK(!rf_readback.start(make_config()));
  CHECK(strcmp(rf_readback.start_error().step, "config readback") == 0);
  CHECK(rf_readback.start_error().got == 0xc9);
  CHECK(rf_readback.start_error().want == 0xc8);

  FakeRadio broken;
  broken.fail_transfers = true;
  Rf233 rf_broken(broken);
  CHECK(!rf_broken.start(make_config()));
  CHECK(strcmp(rf_broken.start_error().step, "PART_NUM transfer") == 0);
}

void test_service_reports_transfer_failure() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  radio.receive({0x01, 0x02}, 10, 50);
  radio.fail_transfers = true;
  CHECK(!rf.service(sink));
  CHECK(sink.frames.empty());
}

void test_poll_returns_to_receive() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.poll(sink));
  CHECK(rf.start(make_config()));
  CHECK(rf.poll(sink));
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);

  radio.state = Rf233::STATE_TRX_OFF;
  CHECK(rf.poll(sink));
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);

  radio.state = Rf233::STATE_BUSY_RX_AACK;
  CHECK(rf.poll(sink));
  CHECK(radio.state == Rf233::STATE_BUSY_RX_AACK);
  radio.state = Rf233::STATE_RX_AACK_ON;

  radio.receive({0x01, 0x02, 0x03}, 10, 50);
  CHECK(rf.poll(sink));
  CHECK(sink.frames.size() == 1);

  radio.fail_transfers = true;
  CHECK(!rf.poll(sink));
  radio.fail_transfers = false;
  CHECK(rf.poll(sink));
}

void test_poll_restarts_after_a_failed_recovery() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  radio.state = 0x00;
  radio.reg[Rf233::REG_PAN_ID_0] = 0;
  radio.stuck_in_p_on = true;
  CHECK(!rf.poll(sink));
  CHECK(!rf.running());
  CHECK(rf.active());
  radio.stuck_in_p_on = false;
  CHECK(rf.poll(sink));
  CHECK(rf.running());
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);
  CHECK(radio.reg[Rf233::REG_PAN_ID_0] == 0x34);

  rf.stop();
  CHECK(!rf.active());
  CHECK(rf.poll(sink));
  CHECK(!rf.running());
}

void test_receive() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  rf.service(sink);
  CHECK(sink.frames.empty());

  radio.receive({0x41, 0xcc, 0x01, 0x02, 0x03}, 30, 200);
  rf.service(sink);
  CHECK(sink.frames.size() == 1);
  CHECK(sink.frames[0].length == 5);
  CHECK(sink.frames[0].data[0] == 0x41);
  CHECK(sink.frames[0].data[4] == 0x03);
  CHECK(sink.frames[0].lqi == 200);
  CHECK(sink.frames[0].rssi == -64);

  radio.receive({0x01, 0x02}, 0xff, 10);
  rf.service(sink);
  CHECK(sink.frames.size() == 2);
  CHECK(sink.frames[1].rssi == -127);
}

void test_transmit_success() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  const uint8_t psdu[] = {0x41, 0xcc, 0x07, 0x08};
  CHECK(rf.transmit(psdu, sizeof(psdu), sink));
  CHECK(radio.sleep_tr_pulses == 1);
  CHECK(!radio.sleep_tr);
  CHECK(radio.sent.size() == 1 + sizeof(psdu));
  CHECK(radio.sent[0] == sizeof(psdu) + 2);
  CHECK(memcmp(radio.sent.data() + 1, psdu, sizeof(psdu)) == 0);
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);
}

void test_transmit_failures() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  const uint8_t psdu[] = {0x61, 0xcc, 0x07};
  radio.trac_after_tx = 5;
  CHECK(!rf.transmit(psdu, sizeof(psdu), sink));
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);

  radio.trac_after_tx = 1;
  CHECK(rf.transmit(psdu, sizeof(psdu), sink));

  radio.tx_end_comes = false;
  CHECK(!rf.transmit(psdu, sizeof(psdu), sink));
  CHECK(radio.state == Rf233::STATE_RX_AACK_ON);

  uint8_t big[126] = {};
  CHECK(!rf.transmit(big, sizeof(big), sink));
  CHECK(!rf.transmit(psdu, 0, sink));
}

void test_transmit_delivers_pending_frame() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  radio.receive({0x01, 0x02, 0x03}, 10, 50);
  const uint8_t psdu[] = {0x41, 0xcc};
  CHECK(rf.transmit(psdu, sizeof(psdu), sink));
  CHECK(sink.frames.size() == 1);
  CHECK(sink.frames[0].length == 3);
}

void test_stop() {
  FakeRadio radio;
  Rf233 rf(radio);
  Collect sink;
  CHECK(rf.start(make_config()));
  rf.stop();
  CHECK(!rf.running());
  CHECK(radio.state == Rf233::STATE_TRX_OFF);
  const uint8_t psdu[] = {0x41, 0xcc};
  CHECK(!rf.transmit(psdu, sizeof(psdu), sink));
}

}  // namespace

int main() {
  test_start_configures_after_trx_off();
  test_start_options();
  test_start_fails_on_wrong_part();
  test_start_reports_the_failed_step();
  test_service_reports_transfer_failure();
  test_poll_returns_to_receive();
  test_poll_restarts_after_a_failed_recovery();
  test_receive();
  test_transmit_success();
  test_transmit_failures();
  test_transmit_delivers_pending_frame();
  test_stop();
  std::printf("rf233 tests passed\n");
  return 0;
}
