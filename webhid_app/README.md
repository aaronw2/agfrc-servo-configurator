# AGFRC V3 Servo Configurator — WebHID edition

Standalone Chrome/Edge app. Talks to the AGFRC V3 dongle **directly from the
browser** via WebHID — no Python backend, no WebSocket server, no
dependencies. The only server is a tiny static file server, needed because
WebHID requires a secure context (`http://localhost` qualifies).

## Run

```
python3 server.py
```

then open http://localhost:8094/ in Chrome or Edge, click **Connect**, and
pick the "USBBootloaderV1.4" dongle in Chrome's device picker.

## Notes

- Chrome/Edge only (WebHID). Firefox/Safari do not implement it.
- Do not use this at the same time as the Python backend (`agfrc_configurator/`) —
  only one client should use the dongle at a time.
- `agfrc.js` is a port of `agfrc_configurator/agfrc.py`; `tests/` checks that both
  send the same bytes. Both files here (`index.html`, `agfrc.js`) must be deployed
  together.
- Tested against a simulated servo only since the full-length write fix. Save a
  backup before the first write.
- Firmware upload has never been run on a real servo and can brick it.
- After writing, a B53DHS answers with zeros for up to 20 s while it saves; the
  app waits for it.
