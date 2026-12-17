#ifdef USE_ZEPHYR

#include "hub_radio.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

#include <cstring>

#include "esphome/core/log.h"
#include "hub_rf233.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub.radio";

#define RADIO_NODE DT_NODELABEL(radio)

static constexpr uint32_t IRQ_DRAIN_LIMIT = 8;
static constexpr uint32_t IRQ_RETRY_MS = 10;
static constexpr uint32_t SAFETY_POLL_MS = 1000;

// The SPI chip select is a GPIO from cs-gpios, so one transfer keeps it low for all bytes.
static const spi_dt_spec spi = SPI_DT_SPEC_GET(RADIO_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
static const gpio_dt_spec reset_pin = GPIO_DT_SPEC_GET(RADIO_NODE, reset_gpios);
static const gpio_dt_spec sleep_pin = GPIO_DT_SPEC_GET(RADIO_NODE, slptr_gpios);
static const gpio_dt_spec irq_pin = GPIO_DT_SPEC_GET(RADIO_NODE, irq_gpios);

class ZephyrBus : public Rf233Bus {
 public:
  bool transfer(const uint8_t *tx, uint8_t *rx, size_t length) override {
    const spi_buf tx_buf = {.buf = const_cast<uint8_t *>(tx), .len = length};
    const spi_buf rx_buf = {.buf = rx, .len = length};
    const spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};
    const spi_buf_set rx_set = {.buffers = &rx_buf, .count = 1};
    return spi_transceive_dt(&spi, &tx_set, rx != nullptr ? &rx_set : nullptr) == 0;
  }
  void set_reset(bool asserted) override { gpio_pin_set_dt(&reset_pin, asserted); }
  void set_sleep_tr(bool high) override { gpio_pin_set_dt(&sleep_pin, high); }
  void delay_us(uint32_t us) override {
    if (us < 200)
      k_busy_wait(us);
    else
      k_usleep(us);
  }
};

class QueueSink : public Rf233Sink {
 public:
  void on_frame(const Rf233Frame &frame) override;
};

static ZephyrBus bus;
static Rf233 rf233(bus);
static QueueSink sink;
static K_MUTEX_DEFINE(radio_lock);
static k_work_delayable irq_work;
static gpio_callback irq_callback;
static k_msgq *rx_queue = nullptr;
static bool initialized = false;
static std::atomic<uint32_t> rx_received{0};
static std::atomic<uint32_t> rx_dropped{0};

void QueueSink::on_frame(const Rf233Frame &frame) {
  rx_received.fetch_add(1, std::memory_order_relaxed);
  TaskItem item;
  item.kind = ItemKind::FRAME;
  item.timestamp_us = k_ticks_to_us_floor64(k_uptime_ticks());
  item.rssi = frame.rssi;
  item.lqi = frame.lqi;
  item.length = frame.length;
  memcpy(item.data, frame.data, frame.length);
  if (k_msgq_put(rx_queue, &item, K_NO_WAIT) != 0)
    rx_dropped.fetch_add(1, std::memory_order_relaxed);
}

// The interrupt line stays high until the status register is read, so drain it before waiting for the next edge.
// A failed transfer or a line that stays high gets another try soon. Otherwise the work runs again as a safety poll.
static void on_irq_work(k_work *work) {
  k_mutex_lock(&radio_lock, K_FOREVER);
  bool retry = true;
  for (uint32_t i = 0; i < IRQ_DRAIN_LIMIT && rf233.running(); i++) {
    if (!rf233.service(sink))
      break;
    if (gpio_pin_get_dt(&irq_pin) <= 0) {
      retry = false;
      break;
    }
  }
  if (!rf233.running())
    retry = false;
  if (!retry)
    retry = !rf233.poll(sink);
  const bool active = rf233.active();
  k_mutex_unlock(&radio_lock);
  if (active)
    k_work_schedule(k_work_delayable_from_work(work), K_MSEC(retry ? IRQ_RETRY_MS : SAFETY_POLL_MS));
}

static void on_irq_edge(const device *, gpio_callback *, uint32_t) { k_work_reschedule(&irq_work, K_NO_WAIT); }

static bool initialized = false;
static std::atomic<uint32_t> rx_received{0};
static std::atomic<uint32_t> rx_dropped{0};

void QueueSink::on_frame(const Rf233Frame &frame) {
  rx_received.fetch_add(1, std::memory_order_relaxed);
  TaskItem item;
  item.kind = ItemKind::FRAME;
  item.timestamp_us = k_ticks_to_us_floor64(k_uptime_ticks());
  item.rssi = frame.rssi;
  item.lqi = frame.lqi;
  item.length = frame.length;
  memcpy(item.data, frame.data, frame.length);
  if (k_msgq_put(rx_queue, &item, K_NO_WAIT) != 0)
    rx_dropped.fetch_add(1, std::memory_order_relaxed);
}

// The interrupt line stays high until the status register is read, so drain it before waiting for the next edge.
static void on_irq_work(k_work *) {
  k_mutex_lock(&radio_lock, K_FOREVER);
  for (uint32_t i = 0; i < IRQ_DRAIN_LIMIT && rf233.running(); i++) {
    rf233.service(sink);
    if (gpio_pin_get_dt(&irq_pin) <= 0)
      break;
  }
  k_mutex_unlock(&radio_lock);
}

static void on_irq_edge(const device *, gpio_callback *, uint32_t) { k_work_submit(&irq_work); }

static bool initialize() {
  if (initialized)
    return true;
  if (!spi_is_ready_dt(&spi) || !gpio_is_ready_dt(&reset_pin) || !gpio_is_ready_dt(&sleep_pin) ||
      !gpio_is_ready_dt(&irq_pin))
    return false;
  if (gpio_pin_configure_dt(&reset_pin, GPIO_OUTPUT_INACTIVE) != 0 ||
      gpio_pin_configure_dt(&sleep_pin, GPIO_OUTPUT_INACTIVE) != 0 || gpio_pin_configure_dt(&irq_pin, GPIO_INPUT) != 0)
    return false;
  k_work_init_delayable(&irq_work, on_irq_work);
  gpio_init_callback(&irq_callback, on_irq_edge, BIT(irq_pin.pin));
  if (gpio_add_callback(irq_pin.port, &irq_callback) != 0)
    return false;
  initialized = true;
  return true;
}

bool Radio::start(RxQueue queue, const surenet::Eui64 &eui, uint16_t pan_id, uint8_t channel) {
  if (this->running_)
    return true;
  if (!initialize()) {
    ESP_LOGE(TAG, "SPI or GPIO not ready");
    return false;
  }
  rx_queue = queue;

  Rf233Config config;
  config.eui = eui;
  config.pan_id = pan_id;
  config.channel = channel;

  k_mutex_lock(&radio_lock, K_FOREVER);
  const bool ok = rf233.start(config);
  k_mutex_unlock(&radio_lock);
  if (!ok) {
    const Rf233StartError &error = rf233.start_error();
    ESP_LOGE(TAG, "AT86RF233 start failed at %s: got 0x%02x, want 0x%02x", error.step, error.got, error.want);
    return false;
  }
  gpio_pin_interrupt_configure_dt(&irq_pin, GPIO_INT_EDGE_RISING);
  this->running_ = true;
  // A frame may have arrived before the interrupt was armed.
  k_work_reschedule(&irq_work, K_NO_WAIT);
  return true;
}

void Radio::stop() {
  if (!this->running_)
    return;
  gpio_pin_interrupt_configure_dt(&irq_pin, GPIO_INT_DISABLE);
  k_work_cancel_delayable(&irq_work);
  k_mutex_lock(&radio_lock, K_FOREVER);
  rf233.stop();
  k_mutex_unlock(&radio_lock);
  this->running_ = false;
}

bool Radio::transmit(const uint8_t *psdu, size_t length) {
  if (!this->running_ || length + 2 > MAX_PSDU_LENGTH)
    return false;
  k_mutex_lock(&radio_lock, K_FOREVER);
  const bool ok = rf233.transmit(psdu, length, sink);
  k_mutex_unlock(&radio_lock);
  if (!ok) {
    ESP_LOGW(TAG, "Transmit failed");
    this->transmit_failures_++;
  }
  return ok;
}

uint32_t Radio::received() const { return rx_received.load(std::memory_order_relaxed); }
uint32_t Radio::dropped() const { return rx_dropped.load(std::memory_order_relaxed); }

}  // namespace esphome::surenet_hub

#endif
