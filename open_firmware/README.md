# Open servo firmware (EXPERIMENTAL)

> **Do not flash this to a servo.** It has only run in an emulator, and the wiring
> it assumes has not been checked on any board. With wrong pins the motor
> transistors can short the supply. Installing it would also erase AGFRC's
> firmware, which cannot be read out first.

Firmware for the EFM8BB1 written from scratch in C, without AGFRC code.

Works in the emulator, with a simulated motor: position control from 500-2500 us
pulses, a choice of what happens when the signal is lost (**coast**, brake, keep,
neutral), reduced power when blocked, and a stop when the motor runs the wrong way.

Missing: settings in flash, the programming protocol (so the AGFRC dongle and this
project's tools do not work with it), supply voltage, current and temperature checks.

- `board_v42.h`: pins, taken from AGFRC's **A73CHLW2 V42 (851)** firmware. The
  wiring of the 2022 A73CHLW2 (850, ID `03 01 01 11`) is **unknown**.
- `config.h`: behaviour. Sensor range and direction are placeholders.
- `make` builds it (needs `sdcc`); `tests/test_open_firmware.py` tests it.
