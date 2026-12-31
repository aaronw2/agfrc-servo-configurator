// Small EFM8BB1 emulator: enough of the CPU, timers, interrupts, port 0 and
// flash to run AGFRC servo firmware. Cycle counts are from the reference manual.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>

struct Emu {
  uint8_t code[8192], ir[256], xr[512], sfr[256];
  uint16_t pc;
  uint64_t cyc = 0;
  bool host = true;            // level the host leaves on the open-drain wire
  int contention = 0;          // servo drives high while the host pulls low
  int resets = 0, erases = 0;
  uint8_t rst = 0x02, hall = 0x40;
  int inserv = 0;              // bit0 low, bit1 high priority
  uint32_t pre0 = 0, pre1 = 0, pre2 = 0, pre3 = 0;
  bool lastInt0 = true;
  uint16_t adcPot = 32768, adcSupply = 192, adcCurrent = 10;
  std::string error;
  std::function<void(Emu &)> onStep;

  static constexpr double HZ = 24.5e6;
  Emu() { memset(code, 0xFF, sizeof code); }
  void power() { rst = 0x02; memset(ir, 0, sizeof ir); memset(xr, 0, sizeof xr); reset(); }
  void reset() {
    memset(sfr, 0, sizeof sfr);
    sfr[0x80] = sfr[0x90] = sfr[0xA0] = 0xFF;
    sfr[0x81] = 7; pc = 0x400; inserv = 0;
  }
  uint8_t &A() { return sfr[0xE0]; }
  uint8_t &psw() { return sfr[0xD0]; }
  uint8_t &R(int n) { return ir[(psw() & 0x18) + n]; }
  uint16_t dptr() { return sfr[0x83] << 8 | sfr[0x82]; }
  void setDptr(uint16_t v) { sfr[0x83] = v >> 8; sfr[0x82] = v; }
  bool cy() { return psw() & 0x80; }
  void cy(bool v) { psw() = (psw() & 0x7F) | (v ? 0x80 : 0); }

  // P0.4 and P0.5 are taken to be the same wire, the only way an 851 can both
  // receive on P0.5 and answer on P0.4.
  bool servoLow() const { return !(sfr[0x80] & 0x10) || !(sfr[0x80] & 0x20); }
  bool servoHigh() const { return (sfr[0xA4] & 0x10) && (sfr[0x80] & 0x10); }
  bool wire() const { return servoHigh() ? true : host && !servoLow(); }
  uint8_t p0() { return (sfr[0x80] & 0x07) | hall | (wire() ? 0x30 : 0); }

  uint8_t rd(uint8_t a, bool latch = false) {
    if (a < 0x80) return ir[a];
    if (a == 0x80 && !latch) return p0();
    if (a == 0xEF) return rst;
    if (a == 0xD0) { uint8_t p = A(); p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
                     return (psw() & 0xFE) | (p & 1); }
    return sfr[a];
  }
  void wr(uint8_t a, uint8_t v) {
    if (a < 0x80) { ir[a] = v; return; }
    if (a == 0xEF) { if (v & 0x10) { rst = 0x10; resets++; reset(); } return; }
    if (a == 0xE8 && (v & 0x10)) {            // ADC: convert at once
      uint8_t m = sfr[0xBB];
      uint16_t r = m == 0x0B ? adcSupply : m == 0x02 ? adcPot : adcCurrent;
      sfr[0xBD] = r; sfr[0xBE] = r >> 8; v = (v & ~0x10) | 0x20;
    }
    sfr[a] = v;
  }
  static uint8_t baddr(uint8_t b) { return b < 0x80 ? 0x20 + (b >> 3) : b & 0xF8; }
  bool rb(uint8_t b, bool latch = false) { return rd(baddr(b), latch) >> (b & 7) & 1; }
  void wb(uint8_t b, bool v) {
    uint8_t a = baddr(b), m = 1 << (b & 7), o = rd(a, true);
    wr(a, v ? o | m : o & ~m);
  }
  void push(uint8_t v) { ir[++sfr[0x81]] = v; }
  uint8_t pop() { return ir[sfr[0x81]--]; }

  static uint32_t div(uint8_t ck, bool sys) {
    static const uint8_t d[4] = {12, 4, 48, 8};
    return sys ? 1 : d[ck & 3];
  }
  void tick(uint32_t c) {
    cyc += c;
    uint8_t ck = sfr[0x8E], tm = sfr[0x89];
    bool int0 = wire() == !(sfr[0xE4] & 8 ? true : false);
    if (sfr[0xE4] & 8) int0 = !wire();
    if (lastInt0 && !int0 && (sfr[0x88] & 1)) sfr[0x88] |= 2;
    lastInt0 = int0;
    if ((sfr[0x88] & 0x10) && (!(tm & 8) || int0)) timer(0x8A, 0x8C, tm & 3, 0x20, pre0, div(ck, ck & 4), c);
    if (sfr[0x88] & 0x40) timer(0x8B, 0x8D, tm >> 4 & 3, 0x80, pre1, div(ck, ck & 8), c);
    if ((sfr[0xC8] & 0x0C) == 0x0C)
      for (pre2 += c; pre2 >= 12; pre2 -= 12)
        if (!++sfr[0xCD]) { sfr[0xCD] = sfr[0xCB]; sfr[0xC8] |= 0x80; }
    if (sfr[0x91] & 4)
      for (pre3 += c; pre3 >= 12; pre3 -= 12)
        if (!++sfr[0x94] && !++sfr[0x95]) {
          sfr[0x94] = sfr[0x92]; sfr[0x95] = sfr[0x93]; sfr[0x91] |= 0x80;
        }
    if (servoHigh() && !host) contention += c;
    if (onStep) onStep(*this);
  }
  void timer(int l, int h, int mode, uint8_t flag, uint32_t &pre, uint32_t d, uint32_t c) {
    for (pre += c; pre >= d; pre -= d)
      if (!++sfr[l]) {
        if (mode == 2) { sfr[l] = sfr[h]; sfr[0x88] |= flag; }
        else if (!++sfr[h]) sfr[0x88] |= flag;
      }
  }
  void irq() {
    if (!(sfr[0xA8] & 0x80) || (inserv & 2)) return;
    auto go = [&](uint16_t vec, bool hi) {
      if (inserv && !hi) return false;
      push(pc); push(pc >> 8); pc = 0x400 + vec; inserv |= hi ? 2 : 1; tick(5);
      return true;
    };
    uint8_t ie = sfr[0xA8], ip = sfr[0xB8];
    if ((ie & 1) && (sfr[0x88] & 2)) { if (go(0x03, ip & 1)) { sfr[0x88] &= ~2; return; } }
    if ((ie & 8) && (sfr[0x88] & 0x80)) { if (go(0x1B, ip & 8)) { sfr[0x88] &= ~0x80; return; } }
    if ((ie & 32) && (sfr[0xC8] & 0x80)) { if (go(0x2B, ip & 32)) return; }
    if ((sfr[0xE6] & 2) && ((p0() ^ sfr[0xFD]) & sfr[0xFE])) go(0x43, false);
  }
  void add(uint8_t v, bool c) {
    unsigned a = A(), r = a + v + c;
    psw() = (psw() & 0x3B) | (r > 255 ? 0x80 : 0) | ((a & 15) + (v & 15) + c > 15 ? 0x40 : 0) |
            ((~(a ^ v) & (a ^ r) & 0x80) ? 4 : 0);
    A() = r;
  }
  void sub(uint8_t v) {
    unsigned a = A(), c = cy(), r = a - v - c;
    psw() = (psw() & 0x3B) | (a < v + c ? 0x80 : 0) | ((a & 15) < (v & 15) + c ? 0x40 : 0) |
            (((a ^ v) & (a ^ r) & 0x80) ? 4 : 0);
    A() = r;
  }
  uint8_t f() { return code[pc++ & 0x1FFF]; }
  void rel(bool take, int8_t d, uint32_t c) { if (take) pc += d; tick(c + take); }

  void step() {
    irq();
    uint8_t op = f(), lo = op & 15, hi = op >> 4;
    if (lo == 1) {                                       // AJMP/ACALL
      uint16_t t = ((pc + 1) & 0xF800) | (op >> 5) << 8 | f();
      if (op & 0x10) { push(pc); push(pc >> 8); }
      pc = t; tick(3); return;
    }
    if (lo >= 4) {
      // Operand forms: 5 direct, 6/7 @Ri, 8-F Rn
      auto get = [&](uint32_t &c, uint8_t &d) -> uint8_t {
        if (lo == 5) { d = f(); c = 2; return rd(d); }
        if (lo < 8) { c = 2; return ir[R(lo & 1)]; }
        c = 1; return R(lo & 7);
      };
      auto put = [&](uint8_t d, uint8_t v) {
        if (lo == 5) wr(d, v); else if (lo < 8) ir[R(lo & 1)] = v; else R(lo & 7) = v;
      };
      uint32_t c = 1; uint8_t d = 0, v;
      switch (hi) {
        case 0: case 1:
          if (lo == 4) { A() += hi ? -1 : 1; tick(1); return; }
          v = get(c, d); if (lo == 5) v = rd(d, true);
          put(d, v + (hi ? -1 : 1)); tick(c); return;
        case 2: case 3: case 4: case 5: case 6: case 9:
          if (lo == 4) { v = f(); c = 2; } else v = get(c, d);
          if (hi == 2) add(v, false); else if (hi == 3) add(v, cy());
          else if (hi == 4) A() |= v; else if (hi == 5) A() &= v;
          else if (hi == 6) A() ^= v; else sub(v);
          tick(c); return;
        case 7:
          if (lo == 4) { A() = f(); tick(2); return; }
          if (lo == 5) { d = f(); v = f(); wr(d, v); tick(3); return; }
          put(0, f()); tick(2); return;
        case 8:
          if (lo == 4) { uint8_t a = A(), b = sfr[0xF0]; psw() &= 0x7B;
            if (b) { A() = a / b; sfr[0xF0] = a % b; } else psw() |= 4; tick(8); return; }
          if (lo == 5) { uint8_t s = f(); d = f(); wr(d, rd(s)); tick(3); return; }
          d = f(); wr(d, lo < 8 ? ir[R(lo & 1)] : R(lo & 7)); tick(2); return;
        case 10:
          if (lo == 4) { unsigned r = A() * sfr[0xF0]; A() = r; sfr[0xF0] = r >> 8;
            psw() = (psw() & 0x7B) | (r > 255 ? 4 : 0); tick(4); return; }
          if (lo == 5) break;
          put(0, rd(f())); tick(2); return;
        case 11: {
          uint8_t a, b; c = 3;
          if (lo == 4) { a = A(); b = f(); } else if (lo == 5) { a = A(); b = rd(f()); }
          else { a = lo < 8 ? ir[R(lo & 1)] : R(lo & 7); b = f(); if (lo < 8) c = 4; }
          int8_t r = f(); cy(a < b); rel(a != b, r, c); return; }
        case 12:
          if (lo == 4) { A() = A() << 4 | A() >> 4; tick(1); return; }
          v = get(c, d); put(d, A()); A() = v; tick(c); return;
        case 13:
          if (lo == 5) { d = f(); int8_t r = f(); v = rd(d, true) - 1; wr(d, v); rel(v, r, 3); return; }
          if (lo >= 8) { int8_t r = f(); v = --R(lo & 7); rel(v, r, 2); return; }
          break;
        case 14:
          if (lo == 4) { A() = 0; tick(1); return; }
          A() = get(c, d); tick(c); return;
        case 15:
          if (lo == 4) { A() = ~A(); tick(1); return; }
          if (lo == 5) { d = f(); wr(d, A()); tick(2); return; }
          put(0, A()); tick(lo < 8 ? 2 : 1); return;
      }
      return bad(op);
    }
    uint8_t b; int8_t r; uint16_t t;
    switch (op) {
      case 0x00: tick(1); return;
      case 0x02: t = f() << 8; t |= f(); pc = t; tick(4); return;
      case 0x12: t = f() << 8; t |= f(); push(pc); push(pc >> 8); pc = t; tick(4); return;
      case 0x22: pc = pop() << 8; pc |= pop(); tick(5); return;
      case 0x32: pc = pop() << 8; pc |= pop(); inserv &= inserv & 2 ? 1 : 0; tick(5); return;
      case 0x03: A() = A() >> 1 | A() << 7; tick(1); return;
      case 0x23: A() = A() << 1 | A() >> 7; tick(1); return;
      case 0x13: { bool c = A() & 1; A() = A() >> 1 | (cy() ? 0x80 : 0); cy(c); tick(1); return; }
      case 0x33: { bool c = A() & 0x80; A() = A() << 1 | cy(); cy(c); tick(1); return; }
      case 0x10: b = f(); r = f(); { bool v = rb(b, true); if (v) wb(b, false); rel(v, r, 3); } return;
      case 0x20: b = f(); r = f(); rel(rb(b), r, 3); return;
      case 0x30: b = f(); r = f(); rel(!rb(b), r, 3); return;
      case 0x40: r = f(); rel(cy(), r, 2); return;
      case 0x50: r = f(); rel(!cy(), r, 2); return;
      case 0x60: r = f(); rel(!A(), r, 2); return;
      case 0x70: r = f(); rel(A(), r, 2); return;
      case 0x80: r = f(); pc += r; tick(3); return;
      case 0x42: b = f(); wr(b, rd(b, true) | A()); tick(2); return;
      case 0x43: b = f(); wr(b, rd(b, true) | f()); tick(3); return;
      case 0x52: b = f(); wr(b, rd(b, true) & A()); tick(2); return;
      case 0x53: b = f(); wr(b, rd(b, true) & f()); tick(3); return;
      case 0x62: b = f(); wr(b, rd(b, true) ^ A()); tick(2); return;
      case 0x63: b = f(); wr(b, rd(b, true) ^ f()); tick(3); return;
      case 0x72: b = f(); cy(cy() | rb(b)); tick(2); return;
      case 0xA0: b = f(); cy(cy() | !rb(b)); tick(2); return;
      case 0x82: b = f(); cy(cy() & rb(b)); tick(2); return;
      case 0xB0: b = f(); cy(cy() & !rb(b)); tick(2); return;
      case 0xA2: cy(rb(f())); tick(2); return;
      case 0x92: wb(f(), cy()); tick(2); return;
      case 0xB2: b = f(); wb(b, !rb(b, true)); tick(2); return;
      case 0xB3: cy(!cy()); tick(1); return;
      case 0xC2: wb(f(), false); tick(2); return;
      case 0xC3: cy(false); tick(1); return;
      case 0xD2: wb(f(), true); tick(2); return;
      case 0xD3: cy(true); tick(1); return;
      case 0xC0: push(rd(f())); tick(2); return;
      case 0xD0: b = f(); wr(b, pop()); tick(2); return;
      case 0x73: pc = dptr() + A(); tick(3); return;
      case 0x83: A() = code[(pc + A()) & 0x1FFF]; tick(3); return;
      case 0x93: A() = code[(dptr() + A()) & 0x1FFF]; tick(3); return;
      case 0x90: t = f() << 8; t |= f(); setDptr(t); tick(3); return;
      case 0xA3: setDptr(dptr() + 1); tick(1); return;
      case 0xE0: A() = xr[dptr() & 0x1FF]; tick(3); return;
      case 0xF0: movx(); return;
    }
    bad(op);
  }
  void movx() {
    uint16_t a = dptr() & 0x1FFF;
    if (!(sfr[0x8F] & 1)) { xr[dptr() & 0x1FF] = A(); tick(3); return; }
    if (sfr[0x8F] & 2) { memset(code + (a & 0x1E00), 0xFF, 512); erases++; stall(0.021); }
    else { code[a] &= A(); stall(20e-6); }
  }
  void stall(double s) { for (uint64_t e = cyc + s * HZ; cyc < e;) tick(4); }
  void bad(uint8_t op) {
    char s[64]; snprintf(s, sizeof s, "bad opcode %02x near %04x", op, pc); error = s; tick(1);
  }
  void run(double us) { for (uint64_t e = cyc + us * 1e-6 * HZ; cyc < e && error.empty();) step(); }
};
