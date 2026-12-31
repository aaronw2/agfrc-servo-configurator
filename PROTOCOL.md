# AGFRC V3 servo programmer — protocol

How the AGFRC V3 USB dongle and its servos talk. Sources, and how far to trust
each statement:

- **[HW]** observed on a real dongle and servo (B44BLS2 and B53DHS, 2026-07-20;
  A73CHLW2, 2026-12-30).
- **[EXE]** read from the official Windows application, V3.6.0
  (`440b94ce3c534d5c.exe`, SHA-256
  `3f716ebe0a77f40cf30b028abd59c83e44df8221dac7f5f52207726ec7b402fb`), by
  static analysis. The program was not run, and nothing marked only [EXE] has
  been tried on a servo. Addresses in parentheses are code addresses in that file.
- **[FW]** read from two SA73BLWP servo firmware files and checked by running them
  in an emulator. Other models may differ.

Offsets are hexadecimal. "BE" is big-endian, "LE" little-endian.

## 1. Transport [HW]

- Dongle VID `0471`, PID `13AA`, product "USBBootloaderV1.4", vendor page `FF00`.
- Interrupt IN/OUT reports of 64 bytes including report ID `04`. No feature reports.
- Under Linux use `/dev/hidrawN`; find it through
  `/sys/class/hidraw/*/device/uevent`.
- WebHID strips the report ID, so its indices are one lower than below.
- One program at a time: two readers steal each other's replies.
- The USB manufacturer string selects dongle features [EXE]: `FNS` has the signal
  generator, `STM32` has the success indicator.

## 2. Frames

There are two frame shapes.

**Addressed** (0x406f6c read, 0x407278 write) — config and handshake:

```
TX  04 cmd addrH addrL len data...
RX  04 ok  status addrH addrL data...
```

- `len` is at most `3b` (59). Longer transfers are split and `addr` advances by
  the bytes already moved; the app waits 25 ms before each chunk.
- **`len` bytes are really transferred.** A write that declares 59 bytes but
  fills in 27 writes 32 zeros [EXE].
- Success is `ok != 0` and `status == 0`. Status `fa` = no servo, `02` = servo
  bus down, or the servo missed the command (the data is then junk).
- **Pause 50 ms before every command.** An A73CHLW2 misses any command that follows
  the previous one directly [HW].
- Plug the servo in *after* the dongle. An A73CHLW2 that was already attached when
  the dongle got power did not answer [HW].

**Raw** (0x40dec8) — bootloader, indicator, signal generator:

```
TX  04 cmd len data...
RX  04 ok  status xx xx data...
```

## 3. Commands

| Cmd | Shape | Purpose | Source |
|---|---|---|---|
| `91` | addressed, addr 0, len `20` | Dongle check; data[0] = 1 is ready | HW |
| `90` | addressed, addr `0100`, len `20` | Sent if `91` returned 0, with the 32 bytes just read; then `91` again (0x4073a0) | EXE |
| `8a` | addressed, addr 0, len `04` or `fe` | Poll for a servo; data[0..3] is its ID | HW (`04`) |
| `cd` | addressed | Read config | HW |
| `cb` | addressed | Write config | HW |
| `5a` | addressed, addr 0, len 1 | Factory defaults; `aa` = accepted. The app contains the button but always disables it. **Read the warning in section 11 first** | EXE, FW |
| `9a` | raw, len `16` | Success (`67 14 14 03`) or failure (`72 14 14 03`) indicator (0x40f3c8) | HW + EXE |
| `80`–`83` | raw | Servo bootloader, section 7 | EXE |
| `ab`–`ae` | raw | Signal generator, section 9 | EXE |
| `b1` | raw, len 0 | Put the dongle itself in update mode, section 8 | EXE |

`9a` is not a commit. The app sends it after both successes and failures, for
every servo series, and only to `STM32` dongles; B44BLS2 writes persist without it.

## 4. Identifying the servo

Alternate `8a` with len `04` and `fe` (the 438 series answers only `fe`) until
the status is 0. The four ID bytes give a **series**, not a model; the model is
the name stored in the config.

| ID | Series | Known servo | Config read | Config write |
|---|---|---|---|---|
| `03 xx 01 xx` | 850 | B53DHS (`03 01 01 01`), A73CHLW2 (`03 01 01 11`) | addr 0, len `5f` | addr 0, len `5f` |
| `33 xx 01 xx` | 851 | B44BLS2 (`33 32 01 02`), SA73BLWP V32 [FW] | addr 0, len `2b` | addr 0, len `18` or `1c` |
| `04 xx 01 xx` | 855 ("UPL") | SRA73BLWP, continuous rotation (`04 02 xx xx`) [FW] | addr 0, len `5f` | addr 0, len `5f` |
| `a5 01 xx xx` | 438 | | addr `55a7`, len `16` | addr `55a9`, len `17` |
| `02 xx 01 xx` | 760 | | addr 0, len `5f` | the app has no decoder |

- Firmware version is ID bytes 1–3, each printed as two hex digits and run
  together: ID `33 32 01 02` shows as `V320102`. The digits are **hex, not
  decimal** — `0x11` shows as `11`, which is 17 decimal.
- ID **byte 1** alone is AGFRC's version label (the "V32"/"V42" on a `.sfw`):
  SA73BLWP `33 32 ..` = V32, A73CHLW2 `33 42 ..` = V42, A73CHLW2 850 `03 01 ..`
  = V01 (both confirmed [FW]). Bytes 2–3 are the minor/build.
- An 851 whose ID byte 1 is `5x` or `6x` has temperature and current limits and
  is written with len `1c`.
- Never write to an ID that is not in this table.

The app always writes by reading the whole config, changing fields, and writing
the whole config back. After a write the servo answers reads with zeros: about
150 ms on a B44BLS2, up to 20 s on a B53DHS [HW]. It can become ready between two
chunks, so a zero first chunk followed by a valid second one is possible.

## 4b. The servo's command set [FW]

The 850-series application firmware (checked on SA18, SA30BHM, SA33, SA66BVMW,
SA81FHMW/FHSW/FHXW and SA86BVMW) dispatches on the command byte through one
computed jump and accepts **only four commands**: `8a` identify, `cd` read,
`cb` write and `5a` factory settings. Every other value is ignored. There is no
undocumented application command. Firmware update is handled by a separate
bootloader below `0400`, which is not in the `.sfw` files, so its command set is
not known from them.

Undocumented addressing (confirmed against real firmware in the emulator, and
testable on hardware with the AddressProbe ESP32 example):

- The **850** firmware answers an identify on address `01` **or** `10`, and
  rejects any other address. The `XRL A,#10 / XRL A,#01` check is explicit in
  the disassembly.
- The **851** and **855** firmware do not check the address byte at all: they
  answer on any value.
- In every case the reply **echoes the request's address**. The 850 then
  computes the reply checksum over that echoed address; the 851/855 compute it
  as if the address were `01`.

The dongle only ever sends `01`, so reaching another address needs the
direct-wire ESP32 library.

## 5. Config maps

Fields marked † were confirmed on hardware; the rest are [EXE]. Bytes not listed
are unknown and must be preserved.

### 850 series — 95 bytes (decode 0x407490, encode 0x409ef8)

| Offset | Field |
|---|---|
| 00–01, 02–03 | PPM maximum and minimum, BE, × 0.163265 µs. Presets: normal `3bd0 0bf6`, SANWA SR `0b3e 031c`, FUTABA SR `191f 0ac4` |
| 04, 05 † | Travel R, L (1–255). The app sets both to one value |
| 06 † | Neutral + `80` (−25…25) |
| 07 | Soft start 1–10, `ff` = off; see also flag `10` |
| 08–09 | System amplification, BE (6–255). Copies at 19, 1b, 1d |
| 0a–0b † | Damping, BE (50–600). Copies at 27, 29, 2b |
| 0c † | Sensitivity (5–100) |
| 11, 12, 13 † | PWM power, three copies, raw/255 (raw ≥ 25) |
| 0f | PWM power − `14` |
| 14, 15, 16, 17 | Minimum power +8, +0, −4, −8 (the last two at least 1) |
| 25 | Flags, below |
| 26 | Bit `40`: PWM and damping are displayed from 13 and 27 instead of 12 and 0a |
| 30, 31, 32 | Manufacture day, month, year − 2000 |
| 35/36, 37/38, 39/3a | Overload level 1–3: duty raw/255, time raw × 0.102 s |
| 40–47 † | Name, 8 characters, padded with `*` |

Flags at 25: `80` overload protection on · `40` lose-PPM action on, with `20` =
go neutral and without = keep position (`40` clear = release) · `10` soft start on
· `08` FUTABA SR · `04` SANWA SR · `02` inversion, and whenever it changes bit
`01` is flipped too.

Choosing "normal" radio mode only restores the normal PPM range if the stored
minimum is under 490 µs.

Reference, first 27 bytes of a B53DHS [HW]:

```
3b d0 0b f6 c6 c6 7c ff 00 50 01 9f 3c 00 00 78 0c 8c 8c 8c 26 1e 1a 16 0a 00 50
```

### 851 series — 43 bytes (decode 0x4084b8, encode 0x40ad80)

| Offset | Field |
|---|---|
| 00 | System amplification (6–255) |
| 01 † | Damping (1–255) |
| 02 † | Sensitivity (5–100) |
| 03 | Extra duty allowed per unit of motor speed [FW] |
| 04, 05 | Longest and shortest accepted pulse × 10.45 µs [FW] |
| 06 † | PWM power, raw/255 (raw ≥ 25) |
| 07 | Minimum power |
| 08, 09 † | Travel R, L (10–255) |
| 0a † | Soft start 1–10, `ff` = off |
| 0b | Lost-signal delay × 0.3 ms [FW] |
| 0c–0e † | Overload duty, levels 1–3, raw/255 |
| 0f–11 † | Overload time, levels 1–3, raw × 0.077 s (to 18 s) |
| 12 | `dc` for SANWA SR, `8f` for FUTABA UR: longest accepted pulse × 2.61 µs in those modes; 13 is the shortest [FW] |
| 14 | Flags, below. `40` clear with `08` set is "coast", for non-standard firmware only |
| 15 | Position for "go neutral", × 10.45 µs (`90` = 1505 µs) [FW] |
| 16–17 | Neutral, signed 16-bit **LE** (−25…25) in the app. The SA73 reads it as BE, i.e. the app's value × 256 of 65536 [FW] |
| 18 | Over-temperature limit, °C (50–100), `5x`/`6x` servos only |
| 19 | Over-current limit × 10 (1–20 A), `5x`/`6x` servos only |
| 18–19 | On other 851 servos: BE count of config writes, kept by the servo [FW] |
| 1f, 20, 21 | Manufacture day, month, year − 2000 |
| 22–29 † | Name, 8 characters (outside the written range) |

Flags at 14: `01` † inversion · `40` lose-PPM action on, with `08` † = go neutral
(`40` clear = release) · `10` FUTABA SR · `80` SANWA SR or FUTABA UR, told apart by
offset 12. The radio modes exclude each other. Further bits [FW]: `02` motor
direction, set at the factory, **do not change** · `04` average two pulses · `20`
allow higher gain.

Known-good B44BLS2 bytes 00–15 [HW]:

```
3e 96 1e 48 f0 2f eb 64 d2 d2 08 dc ca 73 52 34 68 9c dc 0a 62 90
```

### 855 series — 95 bytes (0x409404, 0x40b514)

12 PWM power (raw ≥ 2) · 25 inversion, as on the 850 · 36 protection time ×
0.1 s. The app shows nothing else. Name and date are where the 850 has them [FW].
Other bytes do **not** have their 850 meaning.

### 438 series — 22 bytes (decode 0x40949c, encode 0x40b5d0)

| Offset | Field |
|---|---|
| 00 | System amplification |
| 01 | Damping (5–100) |
| 02 | Sensitivity. **Unclear:** decoded as a raw byte with thresholds `0f`, `1d`, `35`, but encoded as a level 0–3. This tool does not change it |
| 04, 05 | Neutral − `10`, neutral + `2f` (−14…14) |
| 06, 07 | PWM power, minimum power |
| 08, 09 | Travel, both the same (130–255) |
| 0a | Soft start: `0a` on, `ff` off |
| 0c/0d, 0e/0f, 10/11 | Overload level 1–3: duty raw/255, time raw × 0.077 s |
| 14 | `01` inversion, `10` FUTABA SR, `20` keep position on lost PPM (clear = release) |

- Write payload: `a9`, config bytes 00–14, then the 8-bit sum of those 21 bytes.
- Identity: read addr `55aa` len `0d` → name (8), date (BE word: year − 2000 in
  bits 15–9, month 8–5, day 4–0), firmware as two decimal bytes.

## 6. Config files [EXE]

**`.svo`** is the raw config: 95 bytes, or 22 for the 438. 851 files are padded to
95 and carry `V3` at 5d; the app refuses an 850 file that has the tag and an 851
file without it.

**`.svc`** is 512 bytes, AES-128-CBC, zero IV, with a static key (omitted from
this public repo). The plaintext is CRLF text padded with zeros:
`SUCESS` (sic), `1`, servo name, byte count, then one hex byte per line.

## 7. Servo firmware (`.sfw`) [EXE, upload untested]

**File** (confirmed on two real SA73 files). AES-128 with a static key (omitted
from this public repo). The first block decrypts on its own to
a LE 32-bit text length and `xx`; the rest is CBC with a zero IV. The text is:

```
@HHLLNAME....     target chip ID (2 bytes) and servo name (8 characters)
$HHLL             a flash page to erase
:LLAAAATT...CC    Intel HEX; only type 00 records are sent
```

**Procedure** (0x40c2a4). All frames are raw; padding is random.

1. `80`, frame `04 80 04 xx 01 02 03`. Reply `V` `d` `.` `d`, then the chip ID.
   Version 0.2 is refused as too old.
2. `81` with 22 random bytes; the reply is 22 bytes. **Session key = sent XOR
   received.** Every `82` payload is XORed with it.
3. The app checks chip ID (error 1030) and name (error 1031) against the `@` line.
   **That is not enough:** AGFRC uses one name for servos of different series. An
   A73CHLW2 from 2022 is an 850, the A73CHLW2 V42 file is an 851, and the SA73BLWP
   and SRA73BLWP files (851 and 855) both say `SA73BLWP`. The tools here also find
   the first ID byte in the firmware's poll reply and refuse another series, or a
   file where it cannot be found.
4. For each `$` line: `82`, payload `0a HH LL` + padding to 22. Reply `55`.
5. For each record: `82`, payload `3a LL AA AA TT data` + padding to 22. The
   checksum is *not* sent; the servo's reply must equal it.
6. `83`, payload `ff 55 aa` + padding: leave the bootloader.

If the servo has not been identified and the product string contains `1.2`, the
app sends `04 90 00` first and `04 90 01` at the end.

*Hardware note:* earlier experiments sent `83` and `80` in the addressed shape
(length byte 0). `04 83 00 00 ff 55 aa` made the servo stop answering and
`04 80 00 00 01 02 03 04 05` brought it back. Those frames are malformed by the
description above, so they neither confirm nor contradict it.

**The application contains no servo or dongle firmware.** It only loads `.sfw`
and `.pcf` files the user picks. The EXE was searched for appended data, archives,
executables, Intel HEX/S-records, ARM vector tables, data hidden behind images,
and blocks that decrypt to a valid header with those keys. Its
high-entropy data is AES, CRC-32 and compression-library tables.

## 8. Dongle firmware (`.pcf`) [EXE, untested]

- AES-128-CBC with a static key and IV (both omitted from this public repo).
- First `400` bytes: text, `@01` and then `$XX` lines naming 1 KB pages. The
  binary image follows.
- `b1` restarts the dongle as VID `0472`, PID `13AA` (only if the product string
  ends in `u`). Frames are `04 cmd lenH lenL addrH addrL data`: `10` erase page,
  `11` fill the 1 KB buffer in `3a`-byte pieces, `12` program it, `15` start.

## 9. Signal generator [EXE, untested]

Only for dongles whose manufacturer string contains `FNS`. Values are BE
microseconds.

- `ac`, len 6: `period pulse 0000` selects a mode; all zero turns it off.
- `ab`, len 6: `0000 pulse 0000` moves the pulse.
- `ad`, len `0f`: `c8 96 c8 max mid min` starts a slow sweep; `ae` polls it
  (data[0] = 1 while running).

| Mode | Period | Mid | Range |
|---|---|---|---|
| Normal | 20000 | 1500 | 500–2500 |
| SANWA SHR | 2600 | 1500 | 900–2100 |
| SANWA SSR | 2600 | 300 | 45–555 |
| SANWA SUR | 1300 | 300 | 45–555 |
| SANWA SXR | 650 | 300 | 45–555 |
| FUTABA SR | 1200 | 760 | 446–1076 |
| FUTABA UR | 600 | 200 | 40–360 |
| FS SFR | 1000 | 500 | 200–800 |
| FS SR | 1300 | 752 | 450–1052 |

## 10. Corrections to earlier versions of this document

These follow from comparing the old frames with the official application's; the
effect on a servo has not been checked on hardware.

- **B53DHS writes erased settings.** The frames appear to come from a USB
  capture cut off at 32 bytes per packet: only 27 of 59 (and 13 of 36) bytes were
  filled in. Offsets 1b–3a and 48–5e were written as zeros: gain copies, flags,
  date and overload settings. The "reference frame" rescue did the same.
- The same cut-off is why overload, lose-PPM and inversion looked "not
  programmable" on the B53DHS: their bytes were beyond the captured part.
- B53DHS soft start is offset 07. Offset 02 is the high byte of the PPM minimum.
- B44BLS2 writes declared 24 bytes and sent 22, resetting neutral to 0 each time.
- Lose-PPM has a third state, release, and the names are 8 characters.
- `83` does not erase, `81` does not carry firmware, and `.sfw` files are
  encrypted: the old upload procedure could not have worked.
- Unknown servos must not be treated as a B44BLS2.

## 11. The signal wire, without the dongle [FW]

What the dongle and the servo say to each other on the servo's signal wire. The
ESP32 library in `esp32/AgfrcServo` implements it. It was derived from the servo's
side, so the dongle's own timing may differ, and it has not yet been tried on a
real servo.

**Electrical.** One wire, both directions, open drain with a pull-up. The SA73's
chip is a 3.3 V part with 5 V tolerant pins; other servos are unchecked. A
bidirectional MOSFET level shifter (BSS138) with a 5 V servo side should suit both.
An 851 drives the wire high while it answers, so put about 330 Ω in series.

**Bytes.** 9600 baud, 8N1, LSB first, not inverted.

**Every request** starts from a *low* line:

```
low ≥ 2 ms │ high 5.08 ms │ packet, first start bit ends the high │ release, listen
```

- The servo accepts 4.85–5.31 ms for the high part. That pulse is what tells
  programming from normal use, where pulses are shorter.
- After the reply wait 0.4 ms, then pull the line low again until the next request.
- An 851 ignores everything for about 250 ms after power-up, and starts to listen
  at the third such pulse (first, if flag `80` is set). An 855 needs one pulse for
  each packet.
- **Only a freshly powered servo listens.** After three normal servo pulses, or
  after about 40 ms of high line inside programming mode on an 851, it runs
  normally until the next power-up.

**Packets.** `len` counts everything after itself; the checksum is the inverted sum
of all bytes from `01` up to the last parameter.

```
request  FF FF 01 len cmd params... checksum
reply    FF FF 01 len 00  data...   checksum
```

| Command | Parameters | Reply data |
|---|---|---|
| `8a` identify | `00 04` | 4 ID bytes |
| `cd` read | address, count | 851: always all 43 bytes, so ask for `00 2b`. 855: as asked |
| `cb` write | address, data | **None.** Read back to verify |
| `5a` factory settings | `00 01` | `aa` |

Example, identify: `FF FF 01 04 8A 00 04 6C`.

- **Writes on an 851** always store 24 bytes from offset 0 and ignore the address.
  A shorter packet would store leftovers from earlier packets. Its receive buffer
  holds 41 bytes.
- Writes on an 855 may be any part; the servo merges them, and clears offset 23.
- Each write erases and reprograms the settings page. Losing power during it can
  lose the settings.
- **`5a` can wipe an 851.** It copies `1F90` over the settings without checking it.
  If a servo has no factory copy there, every setting and the name become `ff`.
  Save a backup first; the name cannot be written back.

The bootloader is not in the firmware files, so `80`–`83` are unknown on the wire
and firmware updates still need the dongle. The 850 presumably works like the 855;
the SA86BVMW file is 850 firmware and could confirm it, but its wire code has not been
analysed. Its lost-signal code has: with "release" the drive goes to zero, and once
the motor turns by one Hall step the windings are shorted, so it brakes [emulated].

## Still unknown

- Everything marked [EXE] needs checking on hardware, 438 sensitivity first.
- Unlisted config bytes, and the 760 series.
- How the bootloader commands `80`–`83` look on the signal wire (section 11).
