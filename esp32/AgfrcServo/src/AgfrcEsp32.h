// ESP32 hardware layer: RMT makes the exact waveform, a UART receives.
// Needs ESP-IDF 5.1 or later (Arduino-ESP32 core 3.0 or later).
#pragma once
#include <driver/gpio.h>
#include <driver/rmt_tx.h>
#include <driver/uart.h>

#include "AgfrcWire.h"

namespace agfrc {

class Esp32Link : public Link {
 public:
  // tx and rx are two different GPIOs joined at the servo's signal wire.
  Esp32Link(gpio_num_t tx, gpio_num_t rx, uart_port_t uart = UART_NUM_1)
      : tx_(tx), rx_(rx), uart_(uart) {}
  Esp32Link(const Esp32Link &) = delete;
  Esp32Link &operator=(const Esp32Link &) = delete;
  ~Esp32Link() override { end(); }

  esp_err_t begin();   // leaves the line low; power the servo afterwards
  void end();          // releases the line

  bool transact(const Level *levels, size_t n, ReplyParser *reply,
                uint32_t timeoutMs, bool &complete) override;
  void sleepMs(uint32_t ms) override;

  // Send the levels, then collect up to rxCap raw bytes received within
  // timeoutMs, and return how many. Unlike transact it keeps every byte,
  // including a reply whose address is not 0x01; for experiments such as the
  // AddressProbe example. Normal servo traffic goes through transact.
  size_t transactRaw(const Level *levels, size_t n, uint8_t *rx, size_t rxCap,
                     uint32_t timeoutMs);

 private:
  bool play(const Level *levels, size_t n, bool endHigh);

  gpio_num_t tx_, rx_;
  uart_port_t uart_;
  rmt_channel_handle_t chan_ = nullptr;
  rmt_encoder_handle_t enc_ = nullptr;
  bool uartReady_ = false, enabled_ = false;
  rmt_symbol_word_t symbols_[kMaxLevels / 2 + 1];
};

}  // namespace agfrc
