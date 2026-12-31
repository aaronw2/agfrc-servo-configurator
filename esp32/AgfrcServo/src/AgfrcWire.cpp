#include "AgfrcWire.h"

#include <string.h>

namespace agfrc {

namespace {
constexpr uint8_t kPoll = 0x8A, kRead = 0xCD, kWrite = 0xCB;
constexpr uint32_t kCommandGapMs = 50;  // an A73CHLW2 misses faster commands
constexpr uint8_t kReadChunk = 32, kWriteChunk = 32;
constexpr size_t k851Size = 43, k851Written = 24;
constexpr size_t k855Scratch = 0x23;   // the 855 firmware zeroes it on a write
}  // namespace

const char *statusText(Status s) {
  switch (s) {
    case Status::Ok: return "ok";
    case Status::NoReply: return "no reply (power-cycle the servo on a quiet line)";
    case Status::Unsupported: return "unknown servo family";
    case Status::BadArgument: return "invalid config";
    case Status::VerifyFailed: return "the servo did not keep the change";
    case Status::HardwareError: return "ESP32 driver error";
  }
  return "?";
}

bool ReplyParser::feed(uint8_t b) {
  if (size_ > sizeof(win_)) return false;
  if (have_ == size_) memmove(win_, win_ + 1, --have_);
  win_[have_++] = b;
  if (have_ < size_ || win_[0] != 0xFF || win_[1] != 0xFF || win_[2] != 0x01 ||
      win_[3] != size_ - 4 || win_[4] != 0)
    return false;
  uint8_t sum = 0;
  for (size_t i = 2; i < size_ - 1; i++) sum += win_[i];
  return win_[size_ - 1] == (uint8_t)~sum;
}

size_t buildPacketAddr(uint8_t addr, uint8_t cmd, const uint8_t *params,
                       size_t n, uint8_t *out) {
  if (n + 6 > kMaxPacket) return 0;
  out[0] = out[1] = 0xFF;
  out[2] = addr;
  out[3] = (uint8_t)(n + 2);
  out[4] = cmd;
  memcpy(out + 5, params, n);
  uint8_t sum = 0;
  for (size_t i = 2; i < n + 5; i++) sum += out[i];
  out[n + 5] = (uint8_t)~sum;
  return n + 6;
}

size_t buildPacket(uint8_t cmd, const uint8_t *params, size_t n, uint8_t *out) {
  return buildPacketAddr(0x01, cmd, params, n, out);
}

size_t buildLevels(const uint8_t *packet, size_t n, Level *out) {
  size_t k = 0;
  auto add = [&](bool high, uint16_t us) {
    if (k && out[k - 1].high == high) out[k - 1].us += us;
    else out[k++] = Level{high, us};
  };
  add(false, kGapUs);
  add(true, kEntryUs);
  for (size_t i = 0; i < n; i++) {
    add(false, kBitUs);
    for (int b = 0; b < 8; b++) add(packet[i] >> b & 1, kBitUs);
    add(true, kBitUs);
  }
  return k;
}

bool Servo::send(const uint8_t *p, size_t n, ReplyParser *reply, uint32_t ms,
                 bool &complete) {
  complete = false;
  link_.sleepMs(kCommandGapMs);
  return link_.transact(levels_, buildLevels(p, n, levels_), reply, ms, complete);
}

Status Servo::request(uint8_t cmd, uint8_t addr, uint8_t count, uint8_t *out) {
  const uint8_t params[2] = {addr, count};
  uint8_t packet[kMaxPacket];
  const size_t n = buildPacket(cmd, params, 2, packet);
  ReplyParser reply(count);
  bool complete;
  // About 1.1 ms per byte, plus the servo's turnaround.
  if (!send(packet, n, &reply, 20 + (count + 6) * 5 / 4, complete))
    return Status::HardwareError;
  if (!complete) return Status::NoReply;
  memcpy(out, reply.data(), count);
  return Status::Ok;
}

Status Servo::connect(uint32_t attempts) {
  family_ = Family::Unknown;
  // An 851 counts three entry pulses before it starts to listen, so the first
  // two polls are normally unanswered.
  Status s = Status::NoReply;
  while (attempts--) {
    s = request(kPoll, 0, 4, id_);
    if (s == Status::HardwareError) return s;
    if (s == Status::Ok) break;
    link_.sleepMs(20);
  }
  if (s != Status::Ok) return s;
  if (id_[2] == 0x01) {
    if (id_[0] == 0x03) family_ = Family::F850;
    if (id_[0] == 0x33) family_ = Family::F851;
    if (id_[0] == 0x04) family_ = Family::F855;
  }
  return family_ == Family::Unknown ? Status::Unsupported : Status::Ok;
}

size_t Servo::configSize() const {
  switch (family_) {
    case Family::F851: return k851Size;
    case Family::F850:
    case Family::F855: return kMaxConfig;
    default: return 0;
  }
}

Status Servo::readConfig(uint8_t *cfg) {
  const size_t size = configSize();
  if (!size) return Status::Unsupported;
  // The 851 always sends all 43 bytes, whatever is asked for.
  const size_t chunk = family_ == Family::F851 ? size : kReadChunk;
  for (size_t off = 0; off < size; off += chunk) {
    const size_t n = size - off < chunk ? size - off : chunk;
    Status s = Status::NoReply;
    for (int i = 0; i < 3 && s == Status::NoReply; i++)
      s = request(kRead, (uint8_t)off, (uint8_t)n, cfg + off);
    if (s != Status::Ok) return s;
  }
  return Status::Ok;
}

Status Servo::sendWrite(uint8_t addr, const uint8_t *data, uint8_t n) {
  uint8_t params[kWriteChunk + 1], packet[kMaxPacket];
  params[0] = addr;
  memcpy(params + 1, data, n);
  const size_t len = buildPacket(kWrite, params, n + 1u, packet);
  bool complete;
  // Writes are not acknowledged; writeConfig reads back instead.
  return send(packet, len, nullptr, 0, complete) ? Status::Ok
                                                 : Status::HardwareError;
}

Status Servo::writeConfig(const uint8_t *cfg) {
  const size_t size = configSize();
  if (!size) return Status::Unsupported;
  bool zero = true, blank = true;
  for (size_t i = 0; i < size; i++) {
    zero = zero && cfg[i] == 0x00;
    blank = blank && cfg[i] == 0xFF;
  }
  if (zero || blank) return Status::BadArgument;

  uint8_t old[kMaxConfig], now[kMaxConfig];
  Status s = readConfig(old);
  if (s != Status::Ok) return s;
  // The 851 stores exactly 24 bytes and never the name behind them.
  const size_t written = family_ == Family::F851 ? k851Written : size;
  if (memcmp(cfg + written, old + written, size - written) != 0)
    return Status::BadArgument;
  if (memcmp(cfg, old, written) == 0) return Status::Ok;

  for (size_t off = 0; off < written; off += kWriteChunk) {
    const size_t n = written - off < kWriteChunk ? written - off : kWriteChunk;
    s = sendWrite((uint8_t)off, cfg + off, (uint8_t)n);
    if (s != Status::Ok) return s;
    link_.sleepMs(100);                // erase and reprogram the config page
  }
  s = Status::NoReply;
  for (int i = 0; i < 50 && s == Status::NoReply; i++) {
    s = readConfig(now);
    if (s == Status::NoReply) link_.sleepMs(100);
  }
  if (s != Status::Ok) return s;
  for (size_t i = 0; i < written; i++)
    if (now[i] != cfg[i] && !(family_ != Family::F851 && i == k855Scratch))
      return Status::VerifyFailed;
  return Status::Ok;
}

}  // namespace agfrc
