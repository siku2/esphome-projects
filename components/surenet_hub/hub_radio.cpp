#ifdef USE_ESP32

#include "hub_radio.h"

#include <esp_attr.h>
#include <esp_ieee802154.h>
#include <esp_timer.h>

#include <atomic>
#include <cstring>

#include "esphome/core/log.h"

namespace esphome::surenet_hub {

static const char *const TAG = "surenet_hub.radio";

static constexpr size_t FCS_LENGTH = 2;
static constexpr TickType_t TRANSMIT_TIMEOUT = pdMS_TO_TICKS(50);

// The driver callbacks have no context argument.
static QueueHandle_t rx_queue = nullptr;
static SemaphoreHandle_t tx_semaphore = nullptr;
static std::atomic<uint32_t> rx_received{0};
static std::atomic<uint32_t> rx_dropped{0};
static std::atomic<bool> tx_ok{false};

// Wi-Fi shares the RF path. Listening yields to it, our own frames do not.
static constexpr esp_ieee802154_coex_config_t COEX_LISTEN = {IEEE802154_IDLE, IEEE802154_IDLE, IEEE802154_MIDDLE};
static constexpr esp_ieee802154_coex_config_t COEX_TRANSMIT = {IEEE802154_IDLE, IEEE802154_HIGH, IEEE802154_MIDDLE};

static void IRAM_ATTR on_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *info) {
  rx_received.fetch_add(1, std::memory_order_relaxed);
  // The first byte is the PHR length. The driver replaces the FCS with RSSI and LQI.
  const size_t phr = frame[0];
  TaskItem item;
  item.kind = ItemKind::FRAME;
  item.timestamp_us = esp_timer_get_time();
  item.rssi = info->rssi;
  item.lqi = info->lqi;
  item.length = phr >= FCS_LENGTH && phr - FCS_LENGTH <= MAX_PSDU_LENGTH ? phr - FCS_LENGTH : 0;
  memcpy(item.data, frame + 1, item.length);
  esp_ieee802154_receive_handle_done(frame);
  if (item.length == 0)
    return;

  BaseType_t woken = pdFALSE;
  if (xQueueSendFromISR(rx_queue, &item, &woken) != pdTRUE)
    rx_dropped.fetch_add(1, std::memory_order_relaxed);
  portYIELD_FROM_ISR(woken);
}

static void IRAM_ATTR on_transmit_done(const uint8_t *, const uint8_t *ack, esp_ieee802154_frame_info_t *) {
  if (ack != nullptr)
    esp_ieee802154_receive_handle_done(ack);
  tx_ok.store(true, std::memory_order_relaxed);
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(tx_semaphore, &woken);
  portYIELD_FROM_ISR(woken);
}

static void IRAM_ATTR on_transmit_failed(const uint8_t *, esp_ieee802154_tx_error_t) {
  tx_ok.store(false, std::memory_order_relaxed);
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(tx_semaphore, &woken);
  portYIELD_FROM_ISR(woken);
}

bool Radio::start(QueueHandle_t queue, const surenet::Eui64 &eui, uint16_t pan_id, uint8_t channel) {
  if (this->running_)
    return true;
  if (this->transmit_done_ == nullptr) {
    this->transmit_done_ = xSemaphoreCreateBinary();
    if (this->transmit_done_ == nullptr)
      return false;
    tx_semaphore = this->transmit_done_;
    rx_queue = queue;

    esp_ieee802154_event_cb_list_t callbacks = {};
    callbacks.rx_done_cb = on_receive_done;
    callbacks.tx_done_cb = on_transmit_done;
    callbacks.tx_failed_cb = on_transmit_failed;
    esp_ieee802154_event_callback_list_register(callbacks);
  }

  esp_err_t err = esp_ieee802154_enable();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Radio enable failed: %s", esp_err_to_name(err));
    return false;
  }
  esp_ieee802154_set_promiscuous(false);
  esp_ieee802154_set_coordinator(true);
  esp_ieee802154_set_panid(pan_id);
  esp_ieee802154_set_extended_address(eui.data());
  esp_ieee802154_set_channel(channel);
  esp_ieee802154_set_rx_when_idle(true);
  esp_ieee802154_set_coex_config(COEX_LISTEN);
  err = esp_ieee802154_receive();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Radio receive failed: %s", esp_err_to_name(err));
    esp_ieee802154_disable();
    return false;
  }
  this->running_ = true;
  return true;
}

void Radio::stop() {
  if (!this->running_)
    return;
  esp_ieee802154_disable();
  this->running_ = false;
}

bool Radio::transmit(const uint8_t *psdu, size_t length) {
  if (!this->running_ || length + FCS_LENGTH > MAX_PSDU_LENGTH)
    return false;
  this->frame_[0] = length + FCS_LENGTH;
  memcpy(this->frame_ + 1, psdu, length);
  xSemaphoreTake(this->transmit_done_, 0);
  esp_ieee802154_set_coex_config(COEX_TRANSMIT);
  const esp_err_t err = esp_ieee802154_transmit(this->frame_, false);
  const bool done = err == ESP_OK && xSemaphoreTake(this->transmit_done_, TRANSMIT_TIMEOUT) == pdTRUE;
  esp_ieee802154_set_coex_config(COEX_LISTEN);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Transmit rejected: %s", esp_err_to_name(err));
    this->transmit_failures_++;
    return false;
  }
  if (!done) {
    ESP_LOGW(TAG, "Transmit timed out");
    this->transmit_failures_++;
    return false;
  }
  if (!tx_ok.load(std::memory_order_relaxed)) {
    this->transmit_failures_++;
    return false;
  }
  return true;
}

uint32_t Radio::received() const { return rx_received.load(std::memory_order_relaxed); }
uint32_t Radio::dropped() const { return rx_dropped.load(std::memory_order_relaxed); }

}  // namespace esphome::surenet_hub

#endif
