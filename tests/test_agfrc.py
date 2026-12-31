"""Offline tests: python3 -m unittest discover -s tests"""

import json
import os
import shutil
import struct
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "agfrc_configurator")]

import agfrc
from agfrc import AgfrcDevice, AgfrcError
from fake_dongle import FakeDongle

ID = {"850": "03010101", "851": "33320102", "855": "04010101", "438": "a5010101",
      "851x": "33520102"}
# Frames captured from real servos (see PROTOCOL.md)
B53 = bytes.fromhex("3bd00bf6c6c67cff0050019f3c0000780c8c8c8c261e1a160a0050")
B53_NAME = bytes.fromhex("23e30000004235334448532a2a")
B44 = bytes.fromhex("3e961e48f02feb64d2d208dcca735234689cdc0a6290")


def config(kind):
    """A plausible full config; unknown bytes get distinct values."""
    fam = agfrc.FAMILIES[kind[:3]]
    cfg = bytearray((i * 7 + 13) & 0xFF for i in range(fam.length))
    if kind[:3] in ("850", "855"):
        cfg[:27] = B53
        cfg[0x1B:0x1F] = bytes.fromhex("00500050")
        cfg[0x25:0x2D] = bytes.fromhex("8100019f019f019f")
        cfg[0x3B:0x48] = B53_NAME
        cfg[0x5D:0x5F] = b"\0\0"
    elif kind[:3] == "851":
        cfg[:22] = B44
        cfg[0x16:0x18] = b"\xfb\xff"
        cfg[0x18:0x1A] = bytes([80, 45])
        cfg[0x22:0x2A] = b"B44BLS2*"
    else:
        cfg[:21] = bytes.fromhex("3e321e48f22fc864c8c80adccd348034409a dc0a20".replace(" ", ""))
    return bytes(cfg)


def device(kind, **kw):
    fam = agfrc.FAMILIES[kind[:3]]
    if fam.key == "438":
        kw["info"] = b"DS438*  " + struct.pack(">H", 24 << 9 | 5 << 5 | 17) + b"\x03\x04\0"
    io = FakeDongle(bytes.fromhex(ID[kind]), config(kind), fam.addr, **kw)
    dev = AgfrcDevice(transport=io, sleep=lambda s: None)
    dev.connect()
    return dev, io


class Captured(unittest.TestCase):
    """Values recorded on real hardware decode as they did in the official app."""

    def test_b53dhs(self):
        v = agfrc.decode("850", config("850"))
        self.assertEqual((v["travel_r"], v["travel_l"], v["neutral"], v["damping"],
                          v["sensitivity"], v["pwm"], v["sysamp"], v["min_power"]),
                         (198, 198, -4, 415, 60, 54.9, 80, 30))
        self.assertEqual(v["soft_start"], "off")
        self.assertEqual(v["name"], "B53DHS")

    def test_b44bls2(self):
        v = agfrc.decode("851", config("851"))
        self.assertEqual((v["damping"], v["sensitivity"], v["pwm"], v["travel_r"],
                          v["soft_start"]), (150, 30, 92.2, 210, "8"))
        self.assertEqual((v["olp1_time"], v["olp2_time"], v["olp3_time"]),
                         (4.0, 8.01, 12.01))
        self.assertEqual((v["olp1_pct"], v["olp2_pct"], v["olp3_pct"]),
                         (79.2, 45.1, 32.2))
        self.assertEqual((v["loseppm"], v["inversion"], v["radio"]),
                         ("keep", False, "none"))


    def test_lost_signal_851(self):
        for value, flags in (("release", 0x23), ("coast", 0x2B), ("keep", 0x63), ("neutral", 0x6B)):
            cfg = bytearray(config("851"))
            cfg[0x14] = 0x63
            new = agfrc.apply("851", cfg, {"loseppm": value})
            self.assertEqual((new[0x14], agfrc.decode("851", new)["loseppm"]), (flags, value))


class Codec(unittest.TestCase):
    def cases(self, p):
        if p.kind == "bool":
            return [True, False]
        if p.kind == "enum":
            return [o[0] for o in p.options]
        if p.kind == "text":
            return ["A", "ABCDEFGH"]
        return [p.lo, p.hi, (p.lo + p.hi) // 2]

    def test_every_param_round_trips_and_leaves_others_alone(self):
        for kind, sid in ID.items():
            sid, fam = bytes.fromhex(sid), kind[:3]
            for p in agfrc.family_params(fam, sid):
                if p.schema()["readonly"]:
                    continue
                for v in self.cases(p):
                    with self.subTest(kind=kind, param=p.name, value=v):
                        before = agfrc.decode(fam, config(kind), sid)
                        after = agfrc.decode(
                            fam, agfrc.apply(fam, config(kind), {p.name: v}, sid), sid)
                        if isinstance(v, (int, float)) and p.kind == "float":
                            self.assertAlmostEqual(after[p.name], v, delta=0.21)
                        else:
                            self.assertEqual(after[p.name], v)
                        before.pop(p.name), after.pop(p.name)
                        self.assertEqual(before, after)

    def test_writing_back_displayed_values_changes_nothing(self):
        # Every raw byte must survive display rounding.
        for kind, sid in ID.items():
            sid, fam = bytes.fromhex(sid), kind[:3]
            for p in agfrc.family_params(fam, sid):
                if p.kind != "float":
                    continue
                for raw in range(256):
                    cfg = bytearray([raw]) * agfrc.FAMILIES[fam].length
                    v = p.get(cfg)
                    if p.lo <= v <= p.hi:
                        p.set(cfg, v)
                        self.assertEqual(p.get(cfg), v, (kind, p.name, raw))

    def test_out_of_range(self):
        for name, v in (("neutral", 26), ("damping", 49), ("pwm", "nan"),
                        ("travel_r", 1.5), ("name", "TOOLONGNAME"), ("radio", "futaba_ur"),
                        ("inversion", "maybe"), ("nope", 1)):
            with self.subTest(name), self.assertRaises(AgfrcError):
                agfrc.apply("850", config("850"), {name: v})
        with self.assertRaises(AgfrcError):
            agfrc.apply("438", config("438"), {"sensitivity": 2})

    def test_850_copies_and_flags(self):
        c = agfrc.apply("850", config("850"),
                        {"damping": 300, "sysamp": 90, "pwm": 50, "min_power": 5})
        for o in (0x0A, 0x27, 0x29, 0x2B):
            self.assertEqual(c[o:o + 2], b"\x01\x2c")
        for o in (0x08, 0x19, 0x1B, 0x1D):
            self.assertEqual(c[o:o + 2], b"\x00\x5a")
        self.assertEqual(c[0x11:0x14], b"\x80\x80\x80")
        self.assertEqual(c[0x0F], 0x80 - 0x14)
        self.assertEqual(c[0x14:0x18], bytes([13, 5, 1, 1]))
        self.assertEqual(config("850")[0x25], 0x81)
        c = agfrc.apply("850", config("850"), {"inversion": True})
        self.assertEqual(c[0x25], 0x82)
        self.assertEqual(agfrc.apply("850", c, {"inversion": False})[0x25], 0x81)

    def test_850_radio_presets(self):
        c = agfrc.apply("850", config("850"), {"radio": "sanwa_sr"})
        self.assertEqual(c[:4], agfrc.PPM_SANWA)
        self.assertEqual(agfrc.apply("850", c, {"radio": "none"})[:4], agfrc.PPM_NORMAL)
        wide = b"\x33\x00\x15\x00" + config("850")[4:]
        self.assertEqual(agfrc.apply("850", wide, {"radio": "none"})[:4], wide[:4])


class Device(unittest.TestCase):
    def test_identify(self):
        for kind, sid in ID.items():
            self.assertEqual(agfrc.identify(bytes.fromhex(sid)), kind[:3])
            dev, _ = device(kind)
            self.assertEqual(dev.family, kind[:3])

    def test_set_changes_only_the_named_bytes(self):
        """Regression: the old tool zeroed 0x1b-0x3a on the 850 and neutral on the 851."""
        want = {"850": {4}, "851": {8}, "851x": {8}, "438": {8, 9}}
        for kind, changed in want.items():
            with self.subTest(kind):
                dev, io = device(kind)
                out = dev.write_params({"travel" if kind == "438" else "travel_r": 140})
                old = config(kind)
                self.assertEqual({i for i in range(len(old)) if old[i] != io.config[i]},
                                 changed)
                self.assertEqual(out["block"], io.config.hex(" "))

    def test_write_frames(self):
        def writes(kind, **kw):
            dev, io = device(kind)
            dev.write_params(kw)
            return [(f[2] << 8 | f[3], f[4]) for f in io.log if f[1] == 0xCB]
        self.assertEqual(writes("850", travel_r=140), [(0, 0x3B), (0x3B, 0x24)])
        self.assertEqual(writes("851", travel_r=140), [(0, 0x18)])
        self.assertEqual(writes("851x", otp=90), [(0, 0x1C)])
        self.assertEqual(writes("438", travel=140), [(0x55A9, 0x17)])

    def test_no_write_when_nothing_changes(self):
        dev, io = device("850")
        dev.write_params(agfrc.decode("850", config("850")) | {"soft_start": "off"})
        self.assertFalse([f for f in io.log if f[1] == 0xCB])

    def test_waits_while_servo_commits(self):
        # odd counts end the busy period between the two chunks of one read
        for busy in (1, 2, 9, 10):
            dev, _ = device("850", busy_reads=busy)
            out = dev.write_params({"travel_r": 140})
            self.assertEqual(out["values"]["travel_r"], 140)

    def test_retries_a_read_the_servo_missed(self):
        dev, _ = device("850", bus_errors=1)
        self.assertEqual(dev.read_config(), bytes(config("850")))
        dev, _ = device("850", bus_errors=99)
        with self.assertRaises(AgfrcError):
            dev.read_config()

    def test_never_writes_from_a_zero_read(self):
        dev, io = device("850")
        io.config[:] = bytes(95)
        with self.assertRaises(AgfrcError):
            dev.write_params({"travel_r": 140})
        self.assertFalse([f for f in io.log if f[1] == 0xCB])

    def test_dropped_write_is_reported(self):
        dev, io = device("850")
        io.drop_writes = True
        with self.assertRaisesRegex(AgfrcError, "0x04"):
            dev.write_params({"travel_r": 140})

    def test_unknown_servo_is_never_touched(self):
        io = FakeDongle(b"\x77\x01\x01\x01", bytes(95))
        dev = AgfrcDevice(transport=io, sleep=lambda s: None)
        dev.connect()
        with self.assertRaisesRegex(AgfrcError, "unrecognised"):
            dev.read_params()
        self.assertFalse([f for f in io.log if f[1] in (0xCB, 0xCD)])

    def test_adapter_init(self):
        io = FakeDongle(bytes.fromhex(ID["850"]), config("850"))
        io.initialised = False
        AgfrcDevice(transport=io, sleep=lambda s: None).connect()
        self.assertTrue(io.initialised)

    def test_describe(self):
        d = device("438")[0].read_params()
        self.assertEqual((d["servo_name"], d["firmware"], d["date"]),
                         ("DS438", "V0304", "2024-05-17"))

    def test_truncated_write_damage_is_flagged(self):
        bad = bytearray(config("850"))
        bad[0x1B:0x3B] = bytes(32)
        self.assertTrue(agfrc.config_warnings("850", bad))
        self.assertFalse(agfrc.config_warnings("850", config("850")))

    def test_signal_needs_fns(self):
        dev, io = device("850")
        with self.assertRaises(AgfrcError):
            dev.signal("normal")
        io.vendor = "FNS"
        dev.signal("normal", 1600)
        self.assertEqual(io.log[-2][:7].hex(), "04ac064e200640")
        self.assertEqual(io.log[-1][:7].hex(), "04ab0600000640")
        with self.assertRaises(AgfrcError):
            dev.signal("sanwa_ssr", 1500)


class Files(unittest.TestCase):
    def test_config_files(self):
        for kind in ("850", "851", "855", "438"):
            cfg = config(kind)
            self.assertEqual(agfrc.load_svo(agfrc.save_svo(kind, cfg), kind), cfg)
        with self.assertRaises(AgfrcError):
            agfrc.load_svo(agfrc.save_svo("851", config("851")), "850")
        with self.assertRaises(AgfrcError):
            agfrc.load_svo(agfrc.save_svo("850", config("850")), "851")


class Recorder(FakeDongle):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.exchanges = []

    def write(self, frame):
        super().write(frame)
        self.exchanges.append([frame.hex(), self.reply.hex()])


@unittest.skipUnless(shutil.which("node"), "node is not installed")
class BrowserPort(unittest.TestCase):
    """webhid_app/agfrc.js must send the same bytes and show the same values."""

    def record(self, name, kind, run, args, action, **kw):
        fam = agfrc.FAMILIES[kind[:3]]
        if fam.key == "438":
            kw["info"] = device("438")[1].info
        io = Recorder(bytes.fromhex(ID[kind]), config(kind), fam.addr, **kw)
        dev = AgfrcDevice(transport=io, sleep=lambda s: None)
        dev.connect()
        case = {"name": name, "run": run, "args": args}
        try:
            case["result"] = action(dev)
        except AgfrcError as e:
            case["error"] = str(e)
        case["exchanges"] = io.exchanges
        return case

    def test_replay(self):
        cases = []
        for kind, sid in ID.items():
            sid, fam = bytes.fromhex(sid), kind[:3]
            changes = [{}]
            for p in agfrc.family_params(fam, sid):
                if p.schema()["readonly"]:
                    changes.append({p.name: 1})
                    continue
                changes += [{p.name: v} for v in Codec.cases(self, p)]
                if p.kind in ("int", "float"):
                    changes += [{p.name: p.hi + 1}, {p.name: p.lo - 1}]
            for ch in changes:
                cases.append(self.record(f"{kind} {ch}", kind, "write", {"changes": ch},
                                         lambda d: d.write_params(ch)))
            cfg = config(kind)
            for data in (agfrc.save_svo(fam, cfg),):
                cases.append({"name": f"load {kind}", "run": "load", "exchanges": [],
                              "args": {"file": data.hex(), "family": fam},
                              "result": cfg.hex(" ")})
            cases.append({"name": f"save {kind}", "run": "save", "exchanges": [],
                          "args": {"family": fam, "config": cfg.hex()},
                          "result": agfrc.save_svo(fam, cfg).hex(" ")})
        cases.append(self.record("busy", "850", "write", {"changes": {"travel_r": 140}},
                                 lambda d: d.write_params({"travel_r": 140}), busy_reads=3))
        cases.append(self.record("missed read", "850", "write", {"changes": {"travel_r": 140}},
                                 lambda d: d.write_params({"travel_r": 140}), bus_errors=2))
        for kind in ID:
            fam = kind[:3]
            other = bytearray(config(kind))
            other[8] ^= 0x20
            renamed = bytearray(other)
            renamed[0x22 if fam == "851" else 0x40 if fam != "438" else 0] ^= 1
            for cfg in (other, renamed):
                data = agfrc.save_svo(fam, cfg)
                cases.append(self.record(f"restore {kind}", kind, "restore", {"file": data.hex()},
                                         lambda d: d.describe(d.restore(data))))
                self.assertEqual("error" in cases[-1], cfg is renamed and fam != "438")
        r = subprocess.run(["node", os.path.join(HERE, "replay.js")], input=json.dumps(cases),
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn(f"{len(cases)} cases match", r.stdout)


if __name__ == "__main__":
    unittest.main()
