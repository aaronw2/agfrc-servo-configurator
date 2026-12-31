# AGFRC V3 Servo Configurator

An independent, open-source configurator for the **AGFRC V3 USB servo-programmer
dongle** and its programmable servos. The protocol comes from USB traffic and
from analysis of the official Windows application. [`PROTOCOL.md`](PROTOCOL.md)
documents it and marks what has been checked on real hardware.

> **If you wrote to a B53DHS with an earlier version of this tool, check it.**
> Those versions sent incomplete frames that, by the protocol, erase part of the
> config on every write (overload protection, flags, gain copies) and reset neutral
> on the B44BLS2. This has not been confirmed on a servo. Reading the
> servo now shows a warning if a B53DHS was affected. See
> [the corrections](PROTOCOL.md#10-corrections-to-earlier-versions-of-this-document).

Two front-ends are included — pick whichever fits:

| | Python backend + web UI | WebHID standalone app |
|---|---|---|
| Directory | `agfrc_configurator/` | `webhid_app/` |
| Requirements | Python 3 + one venv package (`websocket-server`) | Chrome/Edge only, zero dependencies |
| How it talks to the dongle | Linux `hidraw` | Browser WebHID (works on Windows/Linux/macOS) |
| Best for | Linux desktop, scripting/CLI | Any machine with Chrome — nothing to install |

## Supported servos

Servos are recognised by series; the model name is read from the servo.

| Series | Known servo | Status |
|---|---|---|
| **850** | B53DHS, A73CHLW2 | A73CHLW2: reading verified, and changing the sensitivity and back. B53DHS: basic settings seen on hardware; the full-length write and the other settings are untested |
| **851** | B44BLS2 | Basic settings verified on hardware; the full-length write and the other settings are untested |
| **855**, **438** | | From the official application only, untested |

All series have PWM power and inversion. The 850, 851 and 438 add travel, neutral,
damping, sensitivity (read-only on the 438), soft start, three-level overload
protection, lose-PPM action, radio mode, minimum power and system amplification.
The 850 also has the servo name, the 855 a protection time, and some 851 servos
temperature and current limits. `agfrc.py params` lists what yours accepts.

- After a write a B53DHS answers with zeros for up to 20 s while it saves. The
  tool waits for it.
- A servo with an unrecognised ID is never read as settings or written.

For a broader list of AGFRC servos that are programmable with the AGF-SPV3
dongle, see the community catalog page
[AGFRC programmable servos on Amazon](https://deneskelenyi.github.io/agfrc-servo-configurator/agfrc_servos.html)
(approximate prices; not affiliated with AGFRC or Amazon —
[source](agfrc_servos.html)).

[Live programmer](https://denes.kelenyi.com/experiments/agfrc_servo/index.html)
[Servo list](https://denes.kelenyi.com/experiments/agfrc_servo/agfrc_servos.html)

## Quickstart

### WebHID app (recommended, no installation)

```
cd webhid_app
python3 server.py        # tiny static server; WebHID needs localhost or https
```

Open http://localhost:8094/ in Chrome/Edge, click **Connect**, pick the
"USBBootloaderV1.4" dongle. The static server binds to all interfaces, so the
app also works from another machine on your LAN (Chrome on Windows talking to a
dongle plugged into that machine).

### Python backend + web UI (Linux)

```
cd agfrc_configurator
python3 -m venv venv && venv/bin/pip install websocket-server
venv/bin/python backend.py &     # WebSocket backend on ws://localhost:8093
venv/bin/python server.py        # static UI on http://localhost:8092/
```

Open http://localhost:8092/ (redirects to `backend.html`).

### CLI (Linux, stdlib only)

```
python3 agfrc.py read                       # all settings and the raw config
python3 agfrc.py backup before.svo          # do this first
python3 agfrc.py set damping 160 pwm 80     # change settings
python3 agfrc.py restore before.svo         # put the backup back
python3 agfrc.py show before.svo            # look inside a file, no dongle needed
```

Run `python3 agfrc.py` for the rest: `params`, `raw`, `defaults`, `signal`.
Backups use the official application's `.svo` format.

### Linux permissions

The dongle's `/dev/hidrawN` belongs to root. Give the logged-in desktop user access:

```
echo 'KERNEL=="hidraw*", ATTRS{idVendor}=="0471", ATTRS{idProduct}=="13aa", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/70-agfrc-dongle.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=hidraw
```

### ESP32, no dongle

`esp32/AgfrcServo` is an Arduino library (ESP32 core 3.0 or later) that reads and
writes settings directly over the servo's signal wire. Wiring is in the example
`AgfrcConsole`, the protocol in [section 11](PROTOCOL.md#11-the-signal-wire-without-the-dongle-fw).
It works against SA73 firmware in an emulator and has not been tried on a real servo.

## Coast on lost signal: non-standard firmware only

The 851 setting *Lose PPM Protection* has an extra choice, **Coast (non-standard
firmware only)**, which switches the motor off when the signal is lost. **AGFRC's
own firmware does not support it** and brakes instead, the same as *Release*. It
needs non-standard servo firmware; this repository does not include any firmware.

## Tests

```
python3 -m unittest discover -s tests
```

They run against a simulated dongle. With Node installed they also check that the
browser version sends exactly the same bytes as the Python one. With `sdcc`, `g++`
and `make` they also build the open firmware and run it in an 8051 emulator.

## Safety notes

- Only one client may use the dongle at a time (backend, WebHID app, official
  app, or CLI) — close the others first.
- Every write reads the full config, changes only the settings you changed, writes
  it back and checks the result. Unknown bytes are kept.
- Writes are permanent. Save a backup first.

## Disclaimer

AGFRC is a trademark of its owner. This is an independent, unofficial project
created for interoperability; it is not affiliated with or endorsed by AGFRC.
No AGFRC software, firmware, or decompiled code is distributed here; the protocol
was documented from observed USB traffic and analysis of the official
application. Use at your own risk.

## License

MIT — see [LICENSE](LICENSE).
