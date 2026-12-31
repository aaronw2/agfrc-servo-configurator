// AGFRC servo programming protocol as spoken on the servo's signal wire.
// Portable C++11, no ESP32 dependency: tests/esp32 runs this same code against
// the SA73 servo firmware in an emulator. See PROTOCOL.md section 11.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace agfrc {

// Timing on the wire, in microseconds.
constexpr uint16_t kBitUs = 105;    // 9600 baud nominal, 8N1, LSB first
constexpr uint16_t kGapUs = 2000;   // low before the entry pulse
constexpr uint16_t kEntryUs = 5080; // the servo accepts 4850..5306
constexpr size_t kMaxPacket = 40;   // the 851 receive buffer holds 41 bytes
constexpr size_t kMaxLevels = 2 + 10 * kMaxPacket;
constexpr size_t kMaxConfig = 95;

struct Level { bool high; uint16_t us; };

enum class Family : uint8_t { Unknown, F850, F851, F855 };
enum class Status : uint8_t {
  Ok, NoReply, Unsupported, BadArgument, VerifyFailed, HardwareError
};
const char *statusText(Status s);

// Finds one reply (FF FF 01 len 00 data.. checksum) in a byte stream. Our own
// echo and the junk bytes made by the entry pulse are skipped.
class ReplyParser {
 public:
  explicit ReplyParser(uint8_t count) : size_(count + 6u) {}
  bool feed(uint8_t b);                        // true: reply complete
  const uint8_t *data() const { return win_ + 5; }
 private:
  uint8_t win_[kMaxConfig + 6] = {};
  size_t size_, have_ = 0;
};

// What the protocol needs from the hardware.
class Link {
 public:
  virtual ~Link() {}
  // Send the levels, release the line, and feed every received byte to `reply`
  // until it is complete or timeoutMs has passed. Then hold the line LOW.
  // reply == nullptr: only send. Returns false on a driver error.
  virtual bool transact(const Level *levels, size_t n, ReplyParser *reply,
                        uint32_t timeoutMs, bool &complete) = 0;
  virtual void sleepMs(uint32_t ms) = 0;
};

class Servo {
 public:
  explicit Servo(Link &link) : link_(link) {}

  // Poll until a servo answers. It must have been powered up on a quiet line:
  // once it has accepted normal servo pulses it ignores this protocol.
  Status connect(uint32_t attempts = 40);
  const uint8_t *id() const { return id_; }
  Family family() const { return family_; }
  size_t configSize() const;                   // 0 if the family is unknown

  Status readConfig(uint8_t *cfg);             // configSize() bytes
  // Writes a full config, normally one from readConfig with bytes changed,
  // and reads it back. Nothing is written if it equals the stored config.
  Status writeConfig(const uint8_t *cfg);

 private:
  Status request(uint8_t cmd, uint8_t addr, uint8_t count, uint8_t *out);
  Status sendWrite(uint8_t addr, const uint8_t *data, uint8_t n);
  bool send(const uint8_t *body, size_t n, ReplyParser *reply, uint32_t ms,
            bool &complete);

  Link &link_;
  uint8_t id_[4] = {};
  Family family_ = Family::Unknown;
  Level levels_[kMaxLevels];
};

// Exposed for tests. Packet = FF FF 01 len cmd params.. checksum.
size_t buildPacket(uint8_t cmd, const uint8_t *params, size_t n, uint8_t *out);
// Same, with an explicit bus address. The servo answers address 0x01; the 850
// firmware also answers 0x10, and the 851/855 firmware answers any address.
// A reply echoes the request's address. Normal use sends 0x01 via buildPacket.
size_t buildPacketAddr(uint8_t addr, uint8_t cmd, const uint8_t *params,
                       size_t n, uint8_t *out);
size_t buildLevels(const uint8_t *packet, size_t n, Level *out);

}  // namespace agfrc
