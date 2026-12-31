"""Compile open_firmware with SDCC and run it in the emulator.

Skipped without sdcc and g++. SDCCFLAGS can point to an unpacked SDCC.
"""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.join(os.path.dirname(HERE), "open_firmware")
MODES = {"coast": "COAST", "brake": "BRAKE", "keep": "KEEP", "neutral": "NEUTRAL",
         "reversed": "COAST"}


@unittest.skipUnless(shutil.which("sdcc") and shutil.which("g++") and shutil.which("make"),
                     "needs sdcc, g++ and make")
class OpenFirmware(unittest.TestCase):
    def test_simulated_motor(self):
        with tempfile.TemporaryDirectory() as d:
            exe = os.path.join(d, "test")
            subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-o", exe,
                            os.path.join(HERE, "esp32", "test_open_firmware.cpp")], check=True)
            jobs = {}
            for mode, lost in MODES.items():
                out = os.path.join(d, mode)
                subprocess.run(["make", "-s", "-C", SOURCE, "OUT=" + out,
                                "DEFS=-DON_LOST_SIGNAL=LOST_" + lost], check=True)
                jobs[mode] = subprocess.Popen([exe, os.path.join(out, "servo.ihx"), mode],
                                              stdout=subprocess.PIPE, text=True)
            for mode, job in jobs.items():
                text = job.communicate(timeout=60)[0]
                with self.subTest(mode):
                    self.assertEqual(job.returncode, 0, text)


if __name__ == "__main__":
    unittest.main()
