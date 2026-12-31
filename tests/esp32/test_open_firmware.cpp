// Runs open_firmware in the emulator with a simulated motor and gear train.
// usage: test_open_firmware <servo.ihx> <coast|brake|keep|neutral|reversed>
#include <cmath>
#include <cstdlib>

#include "emu8051.h"

static int failures;
static void check(bool ok, const char *what, double value) {
  printf("%s  %-52s %.0f\n", ok ? "ok  " : "FAIL", what, value);
  failures += !ok;
}

struct Rig {
  Emu e;
  double pos = 32768, speed = 0, load = 0;
  bool blocked = false, reversed = false;
  uint64_t last = 0, shorts = 0, feeds = 0;
  double maxDuty = 0;

  // Pins that can be on: held high, or handed to the PWM. Until the crossbar is
  // enabled and the pins are push-pull the chip does not drive them.
  uint8_t on() {
    if (!(e.sfr[0xE3] & 0x40)) return 0;
    return e.sfr[0xA5] & (e.sfr[0x90] | ~e.sfr[0xD5]) & 0x33;
  }
  double duty() { return (~e.sfr[0xD5] & 3) ? (256 - e.sfr[0xFC]) / 256.0 : 0; }
  const char *state() {
    const uint8_t p = on();
    return !p ? "coast" : p == 0x30 ? "brake" : p == 0x21 ? "forward" : p == 0x12 ? "backward" : "OTHER";
  }
  void step() {
    const uint8_t p = on();
    if ((p & 0x11) == 0x11 || (p & 0x22) == 0x22) shorts++;
    const double dt = (e.cyc - last) / Emu::HZ;
    if (dt < 50e-6) return;
    last = e.cyc;
    double drive = p == 0x21 ? duty() : p == 0x12 ? -duty() : 0;
    if (reversed) drive = -drive;
    maxDuty = std::fmax(maxDuty, std::fabs(drive));
    const double top = 250000;                         // counts per second, unloaded
    const double tau = p == 0 ? 0.2 : 0.02;            // coasting slows down gently
    speed += ((drive - load) * top - speed) * dt / tau;
    if (blocked) speed = 0;
    pos = std::fmin(65000, std::fmax(500, pos + speed * dt));
    e.adcPot = uint16_t(pos);
  }
  void run(double ms, double us = 0) {                 // us = 0: no signal
    for (double t = 0; t < ms; t += 20) {
      e.host = us > 0; e.run(us > 0 ? us : 1000);
      e.host = false; e.run(20000 - (us > 0 ? us : 1000));
    }
  }
  bool load_hex(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char l[600]; unsigned n, a, t, b;
    while (fgets(l, sizeof l, f))
      if (sscanf(l, ":%2x%4x%2x", &n, &a, &t) == 3 && t == 0)
        for (unsigned i = 0; i < n; i++) { sscanf(l + 9 + 2 * i, "%2x", &b); e.code[(a + i) & 0x1FFF] = b; }
    fclose(f);
    e.onStep = [this](Emu &) { step(); };
    e.host = false; e.power();
    return true;
  }
};

static double want(double us) { return 32768 + (us - 1500) * 16; }

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  const std::string mode = argv[2];
  Rig r;
  r.reversed = mode == "reversed";
  if (!r.load_hex(argv[1])) return 2;

  r.pos = 40000;
  r.run(300);
  check(std::string(r.state()) == "coast" && r.pos == 40000, "motor stays off until the first pulse", r.pos);

  if (r.reversed) {
    r.run(1000, 1500);
    check(std::string(r.state()) == "coast", "wrong motor direction: gives up", r.pos);
    check(std::fabs(r.pos - 40000) < 12000, "  after moving at most this far", std::fabs(r.pos - 40000));
    const double p = r.pos;
    r.run(500, 1800);
    check(std::string(r.state()) == "coast" && std::fabs(r.pos - p) < 3000, "  and stays off", r.pos - p);
  } else {
    for (double us : {1500., 1900., 1100., 2400., 600., 1500., 1504.}) {
      r.run(800, us);
      check(std::fabs(r.pos - want(us)) <= 100, ("position error at " + std::to_string(int(us)) + " us").c_str(),
            r.pos - want(us));
    }
    const double before = r.pos;
    r.run(200, 3000);
    check(std::fabs(r.pos - before) < 100, "a 3000 us pulse is ignored", r.pos - before);

    r.run(400, 1500);
    r.run(200, 2000 - 400);                           // moving, then the signal stops
    r.run(400);
    const std::string s = r.state();
    if (mode == "coast") check(s == "coast", "lost signal: motor off", 0);
    if (mode == "brake") check(s == "brake", "lost signal: brake", 0);
    if (mode == "keep") check(std::fabs(r.pos - want(1600)) <= 100, "lost signal: keeps position", r.pos - want(1600));
    if (mode == "neutral") check(std::fabs(r.pos - want(1500)) <= 100, "lost signal: goes to neutral", r.pos - want(1500));
    r.run(800, 1800);
    check(std::fabs(r.pos - want(1800)) <= 100, "signal back: position error", r.pos - want(1800));

    r.blocked = true;
    r.maxDuty = 0; r.run(600, 2300);
    check(r.maxDuty > 0.8, "blocked: starts at full power, %", r.maxDuty * 100);
    r.run(1000, 2300); r.maxDuty = 0; r.run(500, 2300);
    check(r.maxDuty < 0.5 && r.maxDuty > 0.4, "blocked: reduced after 1.2 s, %", r.maxDuty * 100);
    r.run(1500, 2300); r.maxDuty = 0; r.run(500, 2300);
    check(r.maxDuty < 0.26 && r.maxDuty > 0.2, "blocked: reduced again after 3 s, %", r.maxDuty * 100);
    r.blocked = false; r.run(1500, 2300);
    check(std::fabs(r.pos - want(2300)) <= 100, "unblocked: position error", r.pos - want(2300));
  }
  check(r.shorts == 0, "times both transistors of one side were on", double(r.shorts));
  check(r.e.resets == 0 && r.e.error.empty(), "emulator errors and resets", r.e.resets);
  return failures ? 1 : 0;
}
