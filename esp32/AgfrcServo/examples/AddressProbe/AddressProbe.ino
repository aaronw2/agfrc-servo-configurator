// AddressProbe — which bus addresses does a servo answer on?
//
// A programming packet is  FF FF <addr> <len> <cmd> <params..> <checksum>.
// Every documented tool sends address 0x01. Disassembly of the 850-series
// firmware showed it also accepts 0x10, and the 851/855 firmware does not
// check the address at all. This sketch confirms that on a real servo: it
// sends an identify (0x8A) at a few addresses and prints the raw reply.
//
// A reply echoes the request's address, so it does NOT look like 0x01 — that
// is why this uses the raw-capture path instead of the normal Servo class.
//
// WIRING: TX_PIN and RX_PIN are two GPIOs tied together and to the servo's
// signal wire. Power the servo AFTER this sketch starts (it must come up on a
// quiet line, or it latches into normal servo-pulse mode and ignores us).
// USE THE SPARE SERVO.

#include <Arduino.h>

#include "AgfrcEsp32.h"
#include "AgfrcWire.h"

using namespace agfrc;

constexpr gpio_num_t TX_PIN = GPIO_NUM_17;
constexpr gpio_num_t RX_PIN = GPIO_NUM_16;

static Esp32Link servoLink(TX_PIN, RX_PIN);

// Look for a reply FF FF <addr> <len> 00 <data..> <checksum> in raw bytes.
// Returns the index of the FF FF, or -1. count is the number of data bytes.
static int findReply(const uint8_t *rx, size_t n, uint8_t count) {
  const size_t len = count + 6;  // FF FF addr (count+2) 00 data.. ck
  for (size_t i = 0; i + len <= n; i++) {
    if (rx[i] != 0xFF || rx[i + 1] != 0xFF || rx[i + 3] != count + 2 ||
        rx[i + 4] != 0x00)
      continue;
    // The reply echoes the request address. The 850 checksums over that echoed
    // address; the 851 checksums as if it were 0x01. Accept either.
    uint8_t body = 0;
    for (size_t j = 3; j < len - 1; j++) body += rx[i + j];
    if (rx[i + len - 1] == (uint8_t)~(body + rx[i + 2]) ||
        rx[i + len - 1] == (uint8_t)~(body + 0x01))
      return (int)i;
  }
  return -1;
}

static void probe(uint8_t addr) {
  uint8_t packet[kMaxPacket];
  const uint8_t params[2] = {0x00, 0x04};  // identify: read 4 ID bytes
  const size_t n = buildPacketAddr(addr, 0x8A, params, 2, packet);
  Level levels[kMaxLevels];
  const size_t k = buildLevels(packet, n, levels);

  // The 851 ignores the first couple of entry pulses, so try a few times.
  for (int attempt = 0; attempt < 40; attempt++) {
    uint8_t rx[64];
    servoLink.sleepMs(50);
    const size_t got = servoLink.transactRaw(levels, k, rx, sizeof rx, 25);
    const int at = findReply(rx, got, 4);
    if (at >= 0) {
      Serial.printf("  addr 0x%02X -> REPLY (try %d): echoed addr 0x%02X, "
                    "id %02X %02X %02X %02X\n",
                    addr, attempt + 1, rx[at + 2], rx[at + 5], rx[at + 6],
                    rx[at + 7], rx[at + 8]);
      return;
    }
  }
  Serial.printf("  addr 0x%02X -> no reply\n", addr);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  if (servoLink.begin() != ESP_OK) {
    Serial.println("servoLink.begin() failed");
    return;
  }
  Serial.println("AddressProbe ready. Power the SPARE servo now...");
  delay(3000);

  Serial.println("Probing identify at several bus addresses:");
  for (uint8_t addr : {0x01, 0x10, 0x20, 0x55}) probe(addr);
  Serial.println("Done. 0x01 and 0x10 should both reply; 0x20/0x55 reply only "
                 "on firmware that does not check the address (851/855).");
}

void loop() {}
