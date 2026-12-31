#ifdef ESP_PLATFORM
#include "AgfrcEsp32.h"

#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/soc_caps.h>

namespace agfrc {

esp_err_t Esp32Link::begin() {
  if (chan_) return ESP_ERR_INVALID_STATE;
  if (tx_ == rx_) return ESP_ERR_INVALID_ARG;

  uart_config_t uc = {};
  uc.baud_rate = 9600;
  uc.data_bits = UART_DATA_8_BITS;
  uc.parity = UART_PARITY_DISABLE;
  uc.stop_bits = UART_STOP_BITS_1;
  uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  uc.source_clk = UART_SCLK_DEFAULT;
  esp_err_t e = uart_driver_install(uart_, 1024, 0, 0, nullptr, 0);
  if (e != ESP_OK) return e;
  uartReady_ = true;

  rmt_tx_channel_config_t rc = {};
  rc.gpio_num = tx_;
  rc.clk_src = RMT_CLK_SRC_DEFAULT;
  rc.resolution_hz = 1000000;          // 1 tick = 1 us
  rc.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
  rc.trans_queue_depth = 1;
  const rmt_copy_encoder_config_t ec = {};
  if ((e = uart_param_config(uart_, &uc)) == ESP_OK &&
      (e = uart_set_pin(uart_, UART_PIN_NO_CHANGE, rx_, UART_PIN_NO_CHANGE,
                        UART_PIN_NO_CHANGE)) == ESP_OK &&
      (e = rmt_new_tx_channel(&rc, &chan_)) == ESP_OK &&
      (e = gpio_od_enable(tx_)) == ESP_OK &&   // never drive the wire high
      (e = rmt_new_copy_encoder(&ec, &enc_)) == ESP_OK &&
      (e = rmt_enable(chan_)) == ESP_OK) {
    enabled_ = true;
    const Level low = {false, 1000};
    if (play(&low, 1, false)) return ESP_OK;
    e = ESP_FAIL;
  }
  end();
  return e;
}

void Esp32Link::end() {
  if (enabled_) rmt_disable(chan_);
  if (enc_) rmt_del_encoder(enc_);
  if (chan_) {
    rmt_del_channel(chan_);
    gpio_reset_pin(tx_);
  }
  if (uartReady_) uart_driver_delete(uart_);
  enabled_ = uartReady_ = false;
  enc_ = nullptr;
  chan_ = nullptr;
}

bool Esp32Link::play(const Level *levels, size_t n, bool endHigh) {
  if (!n || n > kMaxLevels) return false;
  size_t k = 0;
  for (size_t i = 0; i < n; i += 2, k++) {
    // A zero duration would end the transmission, so split a lone last level.
    Level a = levels[i], b;
    if (i + 1 < n) {
      b = levels[i + 1];
    } else {
      b = a;
      b.us = a.us / 2;
      a.us -= b.us;
    }
    symbols_[k].level0 = a.high;
    symbols_[k].duration0 = a.us;
    symbols_[k].level1 = b.high;
    symbols_[k].duration1 = b.us;
  }
  rmt_transmit_config_t tc = {};
  tc.flags.eot_level = endHigh;
  return rmt_transmit(chan_, enc_, symbols_, k * sizeof(symbols_[0]), &tc) == ESP_OK &&
         rmt_tx_wait_all_done(chan_, 1000) == ESP_OK;
}

bool Esp32Link::transact(const Level *levels, size_t n, ReplyParser *reply,
                         uint32_t timeoutMs, bool &complete) {
  complete = false;
  if (!enabled_ || uart_flush_input(uart_) != ESP_OK || !play(levels, n, true))
    return false;
  if (reply) {
    const int64_t end = esp_timer_get_time() + (int64_t)timeoutMs * 1000;
    while (!complete && esp_timer_get_time() < end) {
      uint8_t b;
      if (uart_read_bytes(uart_, &b, 1, 1) == 1) complete = reply->feed(b);
    }
    // The 851 drives the wire high until its last stop bit is over.
    esp_rom_delay_us(400);
  }
  const Level low = {false, 200};
  return play(&low, 1, false);
}

size_t Esp32Link::transactRaw(const Level *levels, size_t n, uint8_t *rx,
                              size_t rxCap, uint32_t timeoutMs) {
  if (!enabled_ || uart_flush_input(uart_) != ESP_OK || !play(levels, n, true))
    return 0;
  size_t got = 0;
  const int64_t end = esp_timer_get_time() + (int64_t)timeoutMs * 1000;
  while (got < rxCap && esp_timer_get_time() < end) {
    uint8_t b;
    if (uart_read_bytes(uart_, &b, 1, 1) == 1) rx[got++] = b;
  }
  esp_rom_delay_us(400);
  const Level low = {false, 200};
  play(&low, 1, false);
  return got;
}

void Esp32Link::sleepMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1); }

}  // namespace agfrc
#endif
