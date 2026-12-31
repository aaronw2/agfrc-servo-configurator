#!/usr/bin/env python3
"""AGFRC V3 servo programmer dongle - protocol module and CLI (stdlib only).

See PROTOCOL.md for the wire format, the config maps, and which parts were
checked on hardware and which only read out of the official application.

CLI:
  agfrc.py read [--json]              identify the servo, print its settings
  agfrc.py params                     list what this servo lets you set
  agfrc.py set <param> <value> ...    change settings (read-modify-write)
  agfrc.py backup <file.svo>          save the whole config
  agfrc.py restore <file> [--force]   write a saved config back
  agfrc.py raw <hex>                  overwrite the first N config bytes
  agfrc.py defaults --yes             ask the servo to restore its defaults
  agfrc.py signal <mode> [pulse_us]   signal generator (FNS adapters only)
Offline, no dongle needed:
  agfrc.py show <file.svo> [--family 850|851|855|438]
"""

import glob
import json
import os
import select
import re
import struct
import sys
import time

VID = 0x0471
PID = 0x13AA
REPORT_SIZE = 64
REPORT_ID = 0x04
MAX_CHUNK = 0x3B            # data bytes per addressed frame (64 - 5)

CMD_CONNECT = 0x91
CMD_ADAPTER_INIT = 0x90
CMD_POLL = 0x8A
CMD_READ = 0xCD
CMD_WRITE = 0xCB
CMD_DEFAULTS = 0x5A
READ_TRIES = 4
COMMAND_GAP = 0.05    # an A73CHLW2 misses commands that follow without a pause
CMD_INDICATOR = 0x9A
CMD_SIG_PULSE = 0xAB
CMD_SIG_MODE = 0xAC

NO_SERVO = "servo not detected — reseat servo / replug dongle"


class AgfrcError(Exception):
    pass


# -- parameters ---------------------------------------------------------

def _int(value, name):
    try:
        f = float(value)
    except (TypeError, ValueError):
        raise AgfrcError(f"{name}: not a number: {value!r}")
    if f != int(f):
        raise AgfrcError(f"{name}: must be a whole number: {value}")
    return int(f)


class Param:
    """One named setting: how to show it, and how it maps to config bytes."""

    def __init__(self, name, label, group, kind, get, put=None, lo=None,
                 hi=None, step=1, unit="", options=None):
        self.name, self.label, self.group, self.kind = name, label, group, kind
        self._get, self._put = get, put
        self.lo, self.hi, self.step, self.unit = lo, hi, step, unit
        self.options = options

    def get(self, cfg):
        return self._get(cfg)

    def set(self, cfg, value):
        if self._put is None:
            raise AgfrcError(f"{self.name} is read-only on this servo")
        self._put(cfg, self.parse(value))

    def parse(self, value):
        if self.kind == "bool":
            v = str(value).strip().lower()
            if v in ("on", "1", "true", "yes"):
                return True
            if v in ("off", "0", "false", "no"):
                return False
            raise AgfrcError(f"{self.name} must be on/off")
        if self.kind == "enum":
            v = str(value).strip().lower()
            if v not in [o[0] for o in self.options]:
                raise AgfrcError(f"{self.name} must be one of: "
                                 + ", ".join(o[0] for o in self.options))
            return v
        if self.kind == "text":
            v = str(value).strip()
            if not v or len(v) > 8 or any(not 32 <= ord(c) < 127 for c in v):
                raise AgfrcError(f"{self.name} must be 1-8 printable ASCII characters")
            return v
        if self.kind == "int":
            v = _int(value, self.name)
        else:
            try:
                v = float(value)
            except (TypeError, ValueError):
                raise AgfrcError(f"{self.name}: not a number: {value!r}")
        if not self.lo <= v <= self.hi:         # also rejects NaN
            raise AgfrcError(
                f"{self.name} out of range {self.lo}-{self.hi}: {value}")
        return v

    def schema(self):
        return {"name": self.name, "label": self.label, "group": self.group,
                "kind": self.kind, "min": self.lo, "max": self.hi,
                "step": self.step, "unit": self.unit, "options": self.options,
                "readonly": self._put is None}


def _u8(name, label, off, lo, hi, group="motion", mirror=()):
    def put(c, v):
        for o in (off, *mirror):
            c[o] = v
    return Param(name, label, group, "int", lambda c: c[off], put, lo, hi)


def _be16(name, label, off, lo, hi, mirror=(), get=None, group="motion"):
    def put(c, v):
        for o in (off, *mirror):
            c[o], c[o + 1] = v >> 8, v & 0xFF
    return Param(name, label, group, "int",
                 get or (lambda c: c[off] << 8 | c[off + 1]), put, lo, hi)


def _pct(raw):
    return round(raw / 255 * 100, 1)


def _pct_raw(pct):
    return max(0, min(255, round(pct / 100 * 255)))


def _duty(name, label, off, group="overload"):
    def put(c, v):
        c[off] = _pct_raw(v)
    return Param(name, label, group, "float", lambda c: _pct(c[off]), put,
                 0, 100, 0.1, "%")


def _secs(name, label, off, scale, hi):
    def put(c, v):
        c[off] = min(255, round(v / scale))
    return Param(name, label, "overload", "float",
                 lambda c: round(c[off] * scale, 2), put, 0, hi, 0.01, "s")


def _pwm(put_raw, get_raw, lo=9.8):
    # The app will not go below raw 25 (9.8 %), or raw 2 on the 855.
    return Param("pwm", "PWM Power", "motion", "float",
                 lambda c: _pct(get_raw(c)),
                 lambda c, v: put_raw(c, _pct_raw(v)), lo, 100, 0.1, "%")


def _bit(name, label, off, mask, group="options"):
    def put(c, v):
        c[off] = c[off] | mask if v else c[off] & ~mask & 0xFF
    return Param(name, label, group, "bool", lambda c: bool(c[off] & mask), put)


SOFT_OPTIONS = [["off", "Off"]] + [[str(i), f"Level {i}"] for i in range(1, 11)]
LOSE_LABELS = {"release": "Release", "keep": "Keep Position",
               "neutral": "Go Neutral Position",
               "coast": "Coast (NON-STANDARD firmware only)"}
RADIO_LABELS = {"none": "Normal", "sanwa_sr": "SANWA SR",
                "futaba_sr": "FUTABA SR", "futaba_ur": "FUTABA UR"}


def _enum(name, label, get, put, values, labels):
    return Param(name, label, "options", "enum", get, put,
                 options=[[v, labels[v]] for v in values])


def _soft(off, flag=None):
    def get(c):
        on = c[off] <= 10 and (flag is None or c[flag[0]] & flag[1])
        return str(max(1, c[off])) if on else "off"

    def put(c, v):
        c[off] = 0xFF if v == "off" else int(v)
        if flag:
            o, m = flag
            c[o] = c[o] & ~m & 0xFF if v == "off" else c[o] | m
    return Param("soft_start", "Soft Start", "motion", "enum", get, put,
                 options=SOFT_OPTIONS)


def _name(off):
    def get(c):
        raw = bytes(c[off:off + 8]).split(b"\0")[0]
        return "".join(chr(b) for b in raw if 32 <= b < 127).rstrip("* ")

    def put(c, v):
        c[off:off + 8] = v.encode("ascii").ljust(8, b"*")
    return get, put


# 850 / 855 ---------------------------------------------------------------

def _inv850_put(c, on):
    # Bit 0 is flipped together with the inversion bit, as the app does.
    if bool(c[0x25] & 0x02) != on:
        c[0x25] ^= 0x03


def _lose850_get(c):
    f = c[0x25]
    return "release" if not f & 0x40 else "neutral" if f & 0x20 else "keep"


def _lose850_put(c, v):
    c[0x25] = c[0x25] & 0x9F | {"release": 0, "keep": 0x40, "neutral": 0x60}[v]


PPM_NORMAL, PPM_SANWA, PPM_FUTABA = (
    bytes.fromhex("3bd00bf6"), bytes.fromhex("0b3e031c"), bytes.fromhex("191f0ac4"))


def _radio850_get(c):
    return ("futaba_sr" if c[0x25] & 0x08 else
            "sanwa_sr" if c[0x25] & 0x04 else "none")


def _radio850_put(c, v):
    c[0x25] = c[0x25] & 0xF3 | {"none": 0, "futaba_sr": 8, "sanwa_sr": 4}[v]
    if v == "futaba_sr":
        c[0:4] = PPM_FUTABA
    elif v == "sanwa_sr":
        c[0:4] = PPM_SANWA
    elif (c[2] << 8 | c[3]) * 0.163265 < 490:   # leave wide PPM ranges alone
        c[0:4] = PPM_NORMAL


def _pwm850_put(c, raw):
    c[0x11] = c[0x12] = c[0x13] = raw
    c[0x0F] = raw - 0x14


def _pwm850_get(c):
    return c[0x13] if c[0x26] & 0x40 else c[0x12]


def _damp850_get(c):
    o = 0x27 if c[0x26] & 0x40 else 0x0A
    return c[o] << 8 | c[o + 1]


def _minpower850_put(c, v):
    c[0x14], c[0x15] = v + 8, v
    c[0x16] = v - 4 if v > 4 else 1
    c[0x17] = v - 8 if v > 8 else 1


def _neutral850_put(c, v):
    c[6] = v + 0x80


P850 = [
    _u8("travel_r", "Travel Range R", 4, 1, 255),
    _u8("travel_l", "Travel Range L", 5, 1, 255),
    Param("neutral", "Neutral", "motion", "int", lambda c: c[6] - 0x80,
          _neutral850_put, -25, 25),
    _be16("damping", "Damping Factor", 0x0A, 50, 600, (0x27, 0x29, 0x2B), _damp850_get),
    _u8("sensitivity", "Sensitivity", 0x0C, 5, 100),
    _pwm(_pwm850_put, _pwm850_get),
    _soft(7, (0x25, 0x10)),
    _bit("olp", "Overload Protection", 0x25, 0x80, "overload"),
] + [p for i in (1, 2, 3) for p in (
    _secs(f"olp{i}_time", f"Level {i} time", 0x34 + 2 * i, 0.102, 25.5),
    _duty(f"olp{i}_pct", f"Level {i} duty", 0x33 + 2 * i))] + [
    _enum("loseppm", "Lose PPM Protection", _lose850_get, _lose850_put,
          ("release", "keep", "neutral"), LOSE_LABELS),
    Param("inversion", "Inversion", "options", "bool",
          lambda c: bool(c[0x25] & 0x02), _inv850_put),
    _enum("radio", "Radio Mode", _radio850_get, _radio850_put,
          ("none", "sanwa_sr", "futaba_sr"), RADIO_LABELS),
    Param("name", "Servo Name", "options", "text", *_name(0x40)),
    Param("min_power", "Minimum Power", "advanced", "int", lambda c: c[0x15],
          _minpower850_put, 1, 247),
    _be16("sysamp", "System Amplification", 8, 6, 255, (0x19, 0x1B, 0x1D),
          group="advanced"),
]


def _proptl_put(c, v):
    c[0x36] = min(255, round(v * 10))


def _pwm855_put(c, raw):
    c[0x12] = raw


P855 = [
    _pwm(_pwm855_put, lambda c: c[0x12], 0.8),
    Param("proptl", "Protection Time", "overload", "float",
          lambda c: round(c[0x36] * 0.1, 1), _proptl_put, 0, 25.5, 0.1, "s"),
    Param("inversion", "Inversion", "options", "bool",
          lambda c: bool(c[0x25] & 0x02), _inv850_put),
]


# 851 ---------------------------------------------------------------------

def _neutral851_get(c):
    return struct.unpack_from("<h", bytes(c), 0x16)[0]


def _neutral851_put(c, v):
    c[0x16:0x18] = struct.pack("<h", v)


# "coast" needs non-standard firmware; the original firmware treats it as "release".
LOSE_851 = {"release": 0, "coast": 0x08, "keep": 0x40, "neutral": 0x48}


def _lose851_get(c):
    return next(k for k, bits in LOSE_851.items() if c[0x14] & 0x48 == bits)


def _lose851_put(c, v):
    c[0x14] = c[0x14] & 0xB7 | LOSE_851[v]


def _radio851_get(c):
    if c[0x14] & 0x10:
        return "futaba_sr"
    if c[0x14] & 0x80:
        return "futaba_ur" if c[0x12] == 0x8F else "sanwa_sr"
    return "none"


def _radio851_put(c, v):
    c[0x14] = c[0x14] & 0x6F | {"none": 0, "futaba_sr": 0x10,
                                "sanwa_sr": 0x80, "futaba_ur": 0x80}[v]
    if v == "sanwa_sr":
        c[0x12] = 0xDC
    elif v == "futaba_ur":
        c[0x12] = 0x8F


def _pwm6_put(c, raw):
    c[6] = raw


def _ocp_put(c, v):
    c[0x19] = round(v * 10)


P851 = [
    _u8("travel_r", "Travel Range R", 8, 10, 255),
    _u8("travel_l", "Travel Range L", 9, 10, 255),
    Param("neutral", "Neutral", "motion", "int", _neutral851_get,
          _neutral851_put, -25, 25),
    _u8("damping", "Damping Factor", 1, 1, 255),
    _u8("sensitivity", "Sensitivity", 2, 5, 100),
    _pwm(_pwm6_put, lambda c: c[6]),
    _soft(0x0A),
] + [p for i in (1, 2, 3) for p in (
    _secs(f"olp{i}_time", f"Level {i} time", 0x0E + i, 0.077, 18),
    _duty(f"olp{i}_pct", f"Level {i} duty", 0x0B + i))] + [
    _enum("loseppm", "Lose PPM Protection", _lose851_get, _lose851_put,
          ("release", "keep", "neutral", "coast"), LOSE_LABELS),
    _bit("inversion", "Inversion", 0x14, 0x01),
    _enum("radio", "Radio Mode", _radio851_get, _radio851_put,
          ("none", "sanwa_sr", "futaba_sr", "futaba_ur"), RADIO_LABELS),
    _u8("min_power", "Minimum Power", 7, 1, 255, "advanced"),
    _u8("sysamp", "System Amplification", 0, 6, 255, "advanced"),
]
P851_LIMITS = [     # only on servos whose ID byte says 5x or 6x
    Param("otp", "Over-temperature Limit", "overload", "int",
          lambda c: c[0x18], lambda c, v: c.__setitem__(0x18, v), 50, 100, 1, "°C"),
    Param("ocp", "Over-current Limit", "overload", "float",
          lambda c: c[0x19] / 10, _ocp_put, 1, 20, 0.1, "A"),
]


# 438 ---------------------------------------------------------------------

def _travel438_put(c, v):
    c[8] = c[9] = v


def _neutral438_get(c):
    v = (c[4] + 0x10) & 0xFF
    return v - 256 if v > 127 else v


def _neutral438_put(c, v):
    c[4], c[5] = (v - 0x10) & 0xFF, v + 0x2F


P438 = [
    Param("travel", "Travel Range", "motion", "int", lambda c: c[9],
          _travel438_put, 130, 255),
    Param("neutral", "Neutral", "motion", "int", _neutral438_get,
          _neutral438_put, -14, 14),
    _u8("damping", "Damping Factor", 1, 5, 100),
    # The app reads a raw byte here but writes a 0-3 level; until that is
    # understood on hardware the value is shown and never changed.
    Param("sensitivity", "Sensitivity (raw)", "motion", "int", lambda c: c[2],
          None, 0, 255),
    _pwm(_pwm6_put, lambda c: c[6]),
    Param("soft_start", "Soft Start", "motion", "bool", lambda c: c[0x0A] <= 10,
          lambda c, v: c.__setitem__(0x0A, 10 if v else 0xFF)),
] + [p for i in (1, 2, 3) for p in (
    _secs(f"olp{i}_time", f"Level {i} time", 0x0B + 2 * i, 0.077, 19.6),
    _duty(f"olp{i}_pct", f"Level {i} duty", 0x0A + 2 * i))] + [
    _enum("loseppm", "Lose PPM Protection",
          lambda c: "keep" if c[0x14] & 0x20 else "release",
          lambda c, v: c.__setitem__(
              0x14, c[0x14] & 0xDF | (0x20 if v == "keep" else 0)),
          ("release", "keep"), LOSE_LABELS),
    _bit("inversion", "Inversion", 0x14, 0x01),
    _enum("radio", "Radio Mode",
          lambda c: "futaba_sr" if c[0x14] & 0x10 else "none",
          lambda c, v: c.__setitem__(
              0x14, c[0x14] & 0xEF | (0x10 if v == "futaba_sr" else 0)),
          ("none", "futaba_sr"), RADIO_LABELS),
    _u8("min_power", "Minimum Power", 7, 1, 255, "advanced"),
    _u8("sysamp", "System Amplification", 0, 6, 255, "advanced"),
]


# -- families -----------------------------------------------------------

SVO_SIZE = 95


class Family:
    def __init__(self, key, length, params, addr=0, name_off=None, date_off=None):
        self.key, self.length, self.params = key, length, params
        self.addr, self.name_off, self.date_off = addr, name_off, date_off

    def servo_name(self, cfg):
        return _name(self.name_off)[0](cfg) if self.name_off is not None else ""

    def date(self, cfg):
        if self.date_off is None:
            return ""
        d, m, y = cfg[self.date_off:self.date_off + 3]
        return f"{2000 + y}-{m:02d}-{d:02d}" if 1 <= m <= 12 and 1 <= d <= 31 else ""


FAMILIES = {
    "850": Family("850", 95, P850, name_off=0x40, date_off=0x30),
    "851": Family("851", 43, P851, name_off=0x22, date_off=0x1F),
    "855": Family("855", 95, P855, name_off=0x40, date_off=0x30),
    "438": Family("438", 22, P438, addr=0x55A7),
}


def identify(servo_id):
    """Map the 4 poll ID bytes to a family key, or None if unrecognised."""
    a, _, c, _ = servo_id
    if a == 0xA5:
        return "438"
    if c == 1:
        return {0x03: "850", 0x33: "851", 0x04: "855"}.get(a)
    return None


def family_params(family, servo_id=None):
    params = list(FAMILIES[family].params)
    if family == "851" and servo_id and servo_id[1] & 0xF0 in (0x50, 0x60):
        params += P851_LIMITS
    return params


def decode(family, cfg, servo_id=None):
    return {p.name: p.get(cfg) for p in family_params(family, servo_id)}


def apply(family, cfg, changes, servo_id=None):
    """Return a copy of cfg with the named settings changed."""
    by_name = {p.name: p for p in family_params(family, servo_id)}
    out = bytearray(cfg)
    for name, value in changes.items():
        if name not in by_name:
            raise AgfrcError(f"unknown parameter for a {family}-series servo: {name}")
        by_name[name].set(out, value)
    return bytes(out)


def config_warnings(family, cfg):
    out = []
    if family == "850" and not any(cfg[0x1B:0x3B]):
        out.append(
            "Config bytes 0x1b-0x3a are all zero. Versions of this tool before "
            "the full-length fix erased them on every write (gain copies, flags, "
            "overload settings, date). Restore a backup from this servo or an "
            "identical one before relying on it.")
    return out




# -- config files -------------------------------------------------------

def save_svo(family, cfg):
    """.svo: the raw config. 851 files are padded and tagged "V3"."""
    if family == "851":
        out = bytearray(bytes(cfg).ljust(SVO_SIZE, b"\0"))
        out[0x5D:0x5F] = b"V3"
        return bytes(out)
    return bytes(cfg)


def load_svo(data, family):
    fam = FAMILIES[family]
    want = SVO_SIZE if family == "851" else fam.length
    if len(data) != want:
        raise AgfrcError(f".svo is {len(data)} bytes; a {family}-series file is {want}")
    if want == SVO_SIZE and (data[0x5D:0x5F] == b"V3") != (family == "851"):
        raise AgfrcError(f"this .svo is not for a {family}-series servo")
    return bytes(data[:fam.length])


def load_config(data, family):
    """Contents of a .svo file for the given family -> config bytes."""
    return load_svo(data, family)


def guess_family(data):
    if len(data) == 22:
        return "438"
    if len(data) == SVO_SIZE and data[0x5D:0x5F] == b"V3":
        return "851"
    if len(data) == SVO_SIZE:
        return "850"        # 855 files look the same; use --family
    raise AgfrcError(f"unrecognised config length: {len(data)}")


# -- transport ----------------------------------------------------------

def find_hidraw_node():
    """Locate the hidraw node for VID 0x0471 / PID 0x13AA via sysfs."""
    for uevent in glob.glob("/sys/class/hidraw/hidraw*/device/uevent"):
        try:
            # other devices' names are not always valid UTF-8
            with open(uevent, errors="replace") as f:
                text = f.read()
        except OSError:
            continue
        if "00000471" in text and "000013AA" in text:
            return "/dev/" + os.path.basename(os.path.dirname(os.path.dirname(uevent)))
    raise AgfrcError(
        "AGFRC V3 dongle not found (VID=0x0471 PID=0x13AA). Is it plugged in?"
    )


def usb_string(node, attr):
    """USB string descriptor (manufacturer/product) for a hidraw node."""
    path = os.path.realpath(f"/sys/class/hidraw/{os.path.basename(node)}/device")
    for _ in range(5):
        path = os.path.dirname(path)
        try:
            with open(os.path.join(path, attr), errors="replace") as f:
                return f.read().strip()
        except OSError:
            continue
    return ""


class HidrawTransport:
    def __init__(self, node=None):
        self.node = node or find_hidraw_node()
        self.vendor = usb_string(self.node, "manufacturer")
        self.product = usb_string(self.node, "product")
        self.fd = os.open(self.node, os.O_RDWR | os.O_NONBLOCK)

    def write(self, frame):
        while select.select([self.fd], [], [], 0)[0]:   # drop stale replies
            if not os.read(self.fd, REPORT_SIZE):
                break
        os.write(self.fd, frame)

    def read(self, timeout):
        if not select.select([self.fd], [], [], timeout)[0]:
            return b""
        return os.read(self.fd, REPORT_SIZE)

    def close(self):
        os.close(self.fd)


# (period, mid, min, max) in microseconds
SIGNAL_MODES = {
    "off": (0, 0, 0, 0),
    "normal": (20000, 1500, 500, 2500),
    "sanwa_shr": (2600, 1500, 900, 2100),
    "sanwa_ssr": (2600, 300, 45, 555),
    "sanwa_sur": (1300, 300, 45, 555),
    "sanwa_sxr": (650, 300, 45, 555),
    "futaba_sr": (1200, 760, 446, 1076),
    "futaba_ur": (600, 200, 40, 360),
    "fs_sfr": (1000, 500, 200, 800),
    "fs_sr": (1300, 752, 450, 1052),
}


# -- device -------------------------------------------------------------

class AgfrcDevice:
    COMMIT_TIMEOUT = 20.0   # an 850 reads back zeros for up to ~20 s

    def __init__(self, node=None, transport=None, sleep=time.sleep):
        self.node, self.io, self.sleep = node, transport, sleep
        self.servo_id = None
        self.family = None

    @property
    def is_open(self):
        return self.io is not None

    # -- frames ---------------------------------------------------------

    def _exchange(self, frame, timeout=1.0):
        self.io.write(bytes(frame).ljust(REPORT_SIZE, b"\0"))
        deadline = time.monotonic() + timeout
        while True:
            rx = self.io.read(max(0.0, deadline - time.monotonic()))
            if rx:
                if len(rx) < 6 or rx[0] != REPORT_ID:
                    raise AgfrcError(f"unexpected reply: {rx.hex(' ')}")
                return rx
            if time.monotonic() >= deadline:
                raise AgfrcError(
                    f"timeout waiting for response to cmd 0x{frame[1]:02x}")

    @staticmethod
    def _ok(rx):
        return rx[1] != 0 and rx[2] == 0

    def _addressed(self, cmd, addr, length, data=b""):
        return self._exchange(
            bytes([REPORT_ID, cmd, addr >> 8, addr & 0xFF, length]) + data)

    def _read_mem(self, cmd, addr, length):
        out = bytearray()
        while len(out) < length:
            n = min(MAX_CHUNK, length - len(out))
            for _ in range(READ_TRIES):
                self.sleep(COMMAND_GAP)
                rx = self._addressed(cmd, addr + len(out), n)
                # Status 2: the servo missed it. Anything else is final.
                if rx[2] != 2:
                    break
            if not self._ok(rx) or len(rx) < 5 + n:
                raise AgfrcError(NO_SERVO)
            out += rx[5:5 + n]
        return bytes(out)

    def _write_mem(self, cmd, addr, data):
        for off in range(0, len(data), MAX_CHUNK):
            chunk = data[off:off + MAX_CHUNK]
            self.sleep(COMMAND_GAP)
            if not self._ok(self._addressed(cmd, addr + off, len(chunk), chunk)):
                raise AgfrcError(
                    f"write not acknowledged at offset 0x{off:02x} — reseat the "
                    "servo, then read it before writing again")

    def _raw(self, cmd, data, timeout=1.0):
        """Length-prefixed frame (bootloader, indicator, signal generator)."""
        return self._exchange(bytes([REPORT_ID, cmd, len(data)]) + data, timeout)

    # -- connection -----------------------------------------------------

    def connect(self, poll_timeout=5.0, poll_interval=0.15):
        """Check the dongle, then poll until a servo identifies itself."""
        if self.io is None:
            self.io = HidrawTransport(self.node)
        self.servo_id = self.family = None
        state = self._read_mem(CMD_CONNECT, 0, 0x20)
        if state[0] == 0:       # uninitialised adapter: the app does this too
            self._write_mem(CMD_ADAPTER_INIT, 0x0100, state)
            state = self._read_mem(CMD_CONNECT, 0, 0x20)
        if state[0] != 1:
            raise AgfrcError("dongle is not ready — replug it")
        deadline = time.monotonic() + poll_timeout
        lengths = (4, 0xFE)     # 0xfe is how 438-series servos are asked
        n = 0
        while True:
            try:
                rx = self._addressed(CMD_POLL, 0, lengths[n % 2])
            except AgfrcError:
                rx = None       # no answer to this poll variant
            if rx and self._ok(rx) and any(rx[5:9]):
                self.servo_id = bytes(rx[5:9])
                self.family = identify(self.servo_id)
                return self.servo_id
            if n % 2 and time.monotonic() >= deadline:
                raise AgfrcError(NO_SERVO)
            n += 1
            self.sleep(poll_interval)

    def _require_family(self):
        if self.servo_id is None:
            raise AgfrcError("not connected to a servo")
        if self.family is None:
            raise AgfrcError(
                f"unrecognised servo (ID {self.servo_id.hex(' ')}) — its config "
                "layout is unknown, so it will not be read as settings or written")
        return FAMILIES[self.family]

    # -- config ---------------------------------------------------------

    def read_config(self, wait=2.0):
        """Read the whole config, waiting while the servo is still saving.

        A busy servo answers with zeros, and can become ready between two
        chunks, so every chunk has to contain something.
        """
        fam = self._require_family()
        waited = 0.0
        while True:
            cfg = self._read_mem(CMD_READ, fam.addr, fam.length)
            if all(any(cfg[i:i + MAX_CHUNK]) for i in range(0, len(cfg), MAX_CHUNK)):
                return cfg
            if waited >= wait:
                raise AgfrcError(
                    "servo returns zeros instead of its config — it may still be saving. "
                    "Wait 20 s, disconnect, connect and read again")
            self.sleep(0.5)
            waited += 0.5

    def _writable(self, cfg):
        """(address, bytes, config offsets covered) for writing cfg."""
        if self.family == "851":
            n = 0x1C if self.servo_id[1] & 0xF0 in (0x50, 0x60) else 0x18
            return 0, cfg[:n], range(n)
        if self.family == "438":
            body = cfg[:21]
            return 0x55A9, b"\xa9" + body + bytes([sum(body) & 0xFF]), range(21)
        return 0, cfg, range(len(cfg))

    def write_config(self, cfg, old=None):
        """Write a full config and verify it. Returns the config read back."""
        fam = self._require_family()
        if len(cfg) != fam.length:
            raise AgfrcError(f"config must be {fam.length} bytes, got {len(cfg)}")
        if not any(cfg):
            raise AgfrcError("refusing to write an all-zero config")
        old = old if old is not None else self.read_config()
        addr, data, covered = self._writable(bytes(cfg))
        self._write_mem(CMD_WRITE, addr, data)
        self._indicate(True)
        self.sleep(0.15)
        after = self.read_config(wait=self.COMMIT_TIMEOUT)
        bad = [i for i in covered if cfg[i] != old[i] and after[i] != cfg[i]]
        if bad:
            raise AgfrcError("the servo did not keep the change at config offset "
                             + ", ".join(f"0x{i:02x}" for i in bad))
        return after

    def _indicate(self, ok):
        """Dongle success/failure indicator; the app sends it to STM32 dongles."""
        if "STM32" not in getattr(self.io, "vendor", ""):
            return
        try:
            self._raw(CMD_INDICATOR, bytes([0x67 if ok else 0x72, 0x14, 0x14, 3])
                      .ljust(0x16, b"\0"))
        except AgfrcError:
            pass

    def firmware_and_name(self, cfg):
        """(firmware version, servo name, manufacture date)."""
        fam = self._require_family()
        if self.family == "438":
            info = self._read_mem(CMD_READ, 0x55AA, 0x0D)
            d = info[8] << 8 | info[9]
            date = f"{2000 + (d >> 9)}-{d >> 5 & 15:02d}-{d & 31:02d}"
            return f"V{info[10]:02d}{info[11]:02d}", _name(0)[0](info), date
        i = self.servo_id
        return f"V{i[1]:02X}{i[2]:02X}{i[3]:02X}", fam.servo_name(cfg), fam.date(cfg)

    def describe(self, cfg):
        """Everything a UI needs to show the servo, JSON-friendly."""
        fw, name, date = self.firmware_and_name(cfg)
        return {
            "family": self.family, "servo_name": name, "firmware": fw,
            "date": date, "id": self.servo_id.hex(" "), "block": cfg.hex(" "),
            "values": decode(self.family, cfg, self.servo_id),
            "schema": [p.schema() for p in family_params(self.family, self.servo_id)],
            "warnings": config_warnings(self.family, cfg),
        }

    def read_params(self):
        return self.describe(self.read_config())

    def write_params(self, changes):
        """Change only the named settings; every other byte is kept."""
        old = self.read_config()
        new = apply(self.family, old, changes, self.servo_id)
        return self.describe(old if new == old else self.write_config(new, old))

    def restore(self, data, force=False):
        """Write a saved .svo back. Returns the config read back."""
        fam = self._require_family()
        new, old = load_config(data, self.family), self.read_config()
        a, b = fam.servo_name(new), fam.servo_name(old)
        if a != b and not force:
            raise AgfrcError(f"file is from {a or 'an unnamed servo'}, this servo is "
                             f"{b or 'unnamed'} (agfrc.py restore --force overrides)")
        return old if new == old else self.write_config(new, old)

    def restore_defaults(self):
        """0x5a: factory defaults. The app has the button but disables it."""
        self._require_family()
        if self._read_mem(CMD_DEFAULTS, 0, 1)[0] != 0xAA:
            raise AgfrcError("the servo did not accept the defaults command")

    # -- signal generator -----------------------------------------------

    def signal(self, mode, pulse=None):
        if "FNS" not in getattr(self.io, "vendor", ""):
            raise AgfrcError("this dongle has no signal generator (FNS adapters only)")
        if mode not in SIGNAL_MODES:
            raise AgfrcError("signal mode must be one of: " + ", ".join(SIGNAL_MODES))
        period, mid, lo, hi = SIGNAL_MODES[mode]
        pulse = mid if pulse is None else _int(pulse, "pulse")
        if not lo <= pulse <= hi:
            raise AgfrcError(f"pulse out of range {lo}-{hi} µs for {mode}")
        self._raw(CMD_SIG_MODE, struct.pack(">HHH", period, pulse, 0))
        if period:
            self._raw(CMD_SIG_PULSE, struct.pack(">HHH", 0, pulse, 0))

    def close(self):
        if self.io is not None:
            self.io.close()
            self.io = None
        self.servo_id = self.family = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


# -- CLI ----------------------------------------------------------------

def _fmt(p, v):
    if p.kind == "bool":
        return "on" if v else "off"
    if p.kind == "enum":
        return dict(map(tuple, p.options))[v]
    return f"{v} {p.unit}".strip()


def _print_config(family, cfg, servo_id=None):
    for p in family_params(family, servo_id):
        print(f"  {p.label + ':':26}{_fmt(p, p.get(cfg)):22}{p.name}")
    print("Raw config: " + cfg.hex(" "))
    for w in config_warnings(family, cfg):
        print("WARNING: " + w)


def _print_servo(dev, cfg):
    fw, name, date = dev.firmware_and_name(cfg)
    print(f"Servo: {name or '?'}   series {dev.family}   firmware {fw}"
          f"   made {date or '?'}   ID {dev.servo_id.hex(' ')}")
    _print_config(dev.family, cfg, dev.servo_id)


def _opt(args, flag, has_value=False):
    if flag not in args:
        return None if has_value else False
    i = args.index(flag)
    args.pop(i)
    if not has_value:
        return True
    if i >= len(args):
        raise AgfrcError(f"{flag} needs a value")
    return args.pop(i)


def _offline(cmd, args):
    family = _opt(args, "--family", True)
    if len(args) != 1:
        raise AgfrcError(f"{cmd} needs exactly one file")
    with open(args[0], "rb") as f:
        data = f.read()
    family = family or guess_family(data)
    if family not in FAMILIES:
        raise AgfrcError("family must be one of: " + ", ".join(FAMILIES))
    print(f"Series: {family}")
    _print_config(family, load_svo(data, family))


def _online(dev, cmd, args):
    if cmd == "signal":
        if len(args) not in (1, 2):
            raise AgfrcError("usage: signal <mode> [pulse_us]")
        dev.io = HidrawTransport()
        dev.signal(*args)
        print("signal set")
        return
    dev.connect()
    if cmd == "params":
        dev._require_family()
        for p in family_params(dev.family, dev.servo_id):
            rng = ("read-only" if p.schema()["readonly"] else
                   "on/off" if p.kind == "bool" else
                   " ".join(o[0] for o in p.options) if p.options else
                   "text, up to 8 characters" if p.kind == "text" else
                   f"{p.lo} to {p.hi} {p.unit}")
            print(f"{p.name:14}{p.label:26}{rng}")
        return
    cfg = dev.read_config()
    if cmd == "read":
        if _opt(args, "--json"):
            print(json.dumps(dev.describe(cfg), indent=2, ensure_ascii=False))
        else:
            _print_servo(dev, cfg)
        return
    if cmd == "backup":
        if len(args) != 1:
            raise AgfrcError("usage: backup <file.svo>")
        data = save_svo(dev.family, cfg)
        with open(args[0], "xb") as f:      # never overwrite a backup
            f.write(data)
        print(f"saved {args[0]}")
        return
    if cmd == "defaults":
        if not _opt(args, "--yes"):
            raise AgfrcError("this replaces every setting, and on an 851 without a factory "
                             "copy it erases them and the name for good; make a "
                             "backup, then add --yes to go ahead")
        print("Config before: " + cfg.hex(" "))
        dev.restore_defaults()
        dev.sleep(0.5)
        _print_servo(dev, dev.read_config(wait=dev.COMMIT_TIMEOUT))
        return
    if cmd == "set":
        if not args or len(args) % 2:
            raise AgfrcError("usage: set <param> <value> [<param> <value> ...]")
        changes = dict(zip(args[::2], args[1::2]))
        new = apply(dev.family, cfg, changes, dev.servo_id)
        if changes.get("loseppm") == "coast":
            print("note: coast works only with non-standard firmware; "
                  "AGFRC's own firmware brakes instead")
    elif cmd == "raw":
        try:
            head = bytes.fromhex("".join(args))
        except ValueError:
            raise AgfrcError("raw needs hex bytes")
        if not head or len(head) > len(cfg):
            raise AgfrcError(f"raw needs 1 to {len(cfg)} bytes")
        new = head + cfg[len(head):]
    else:                                   # restore
        force = _opt(args, "--force")
        if len(args) != 1:
            raise AgfrcError("usage: restore <file> [--force]")
        with open(args[0], "rb") as f:
            data = f.read(0x10000)
        print("Config before: " + cfg.hex(" "))
        _print_servo(dev, dev.restore(data, force))
        return
    print("Config before: " + cfg.hex(" "))
    _print_servo(dev, dev.write_config(new, cfg) if new != cfg else cfg)


ONLINE = ("read", "params", "set", "backup", "restore", "raw", "defaults",
          "signal")


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return 2
    cmd, args = argv[1], argv[2:]
    try:
        if cmd == "show":
            _offline(cmd, args)
        elif cmd in ONLINE:
            with AgfrcDevice() as dev:
                _online(dev, cmd, args)
        else:
            print(f"unknown command: {cmd}", file=sys.stderr)
            return 2
    except (AgfrcError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
