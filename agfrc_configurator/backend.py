#!/usr/bin/env python3
"""AGFRC V3 Servo Configurator - WebSocket backend.

Bridges the browser UI (backend.html) to the dongle via the verified
hidraw protocol in agfrc.py. Runs on ws://localhost:8093.

JSON messages from the browser:
  {"cmd": "connect"}                  -> {"ok": true, "params": {...}}
  {"cmd": "read"}                     -> {"ok": true, "params": {...}}
  {"cmd": "write", "params": {...}}   -> {"ok": true, "params": {...}}
                                       (send only the settings to change)
  {"cmd": "backup"}                   -> {"ok": true, "name": ..., "data": b64}
  {"cmd": "restore", "data": b64}     -> {"ok": true, "params": {...}}
  {"cmd": "disconnect"}               -> {"ok": true}
Errors: {"ok": false, "error": "..."}
"params" is AgfrcDevice.describe(): values, their schema, and servo details.

Usage: venv/bin/python backend.py
"""

import base64
import binascii
import json
import threading
import traceback

from websocket_server import WebsocketServer

from agfrc import AgfrcDevice, AgfrcError, save_svo

PORT = 8093


class Backend:
    def __init__(self):
        self.dev = None
        self.lock = threading.Lock()

    def connect(self):
        with self.lock:
            if self.dev is None:
                self.dev = AgfrcDevice()
            self.dev.connect()
            return {"ok": True, "params": self.dev.read_params()}

    def disconnect(self):
        with self.lock:
            if self.dev is not None:
                self.dev.close()
                self.dev = None
            return {"ok": True}

    def read(self):
        with self.lock:
            self._require()
            return {"ok": True, "params": self.dev.read_params()}

    def write(self, params):
        with self.lock:
            self._require()
            return {"ok": True, "params": self.dev.write_params(params)}

    def backup(self):
        with self.lock:
            self._require()
            cfg = self.dev.read_config()
            name = self.dev.firmware_and_name(cfg)[1] or "servo"
            return {"ok": True, "name": f"{name}.svo",
                    "data": base64.b64encode(save_svo(self.dev.family, cfg)).decode()}

    def restore(self, data_b64):
        data = self._decode(data_b64)
        with self.lock:
            self._require()
            return {"ok": True, "params": self.dev.describe(self.dev.restore(data))}

    @staticmethod
    def _decode(data_b64):
        try:
            return base64.b64decode(data_b64, validate=True)
        except (binascii.Error, ValueError, TypeError):
            raise AgfrcError("corrupt file data received from the browser")

    def _require(self):
        if self.dev is None or not self.dev.is_open:
            raise AgfrcError("not connected — press Connect first")


backend = Backend()


def on_message(client, server, message):
    cmd = None
    try:
        msg = json.loads(message)
        cmd = msg.get("cmd")
        if cmd == "connect":
            result = backend.connect()
        elif cmd == "read":
            result = backend.read()
        elif cmd == "write":
            result = backend.write(msg.get("params", {}))
        elif cmd == "backup":
            result = backend.backup()
        elif cmd == "restore":
            result = backend.restore(msg.get("data", ""))
        elif cmd == "disconnect":
            result = backend.disconnect()
        else:
            result = {"ok": False, "error": f"unknown command: {cmd}"}
        result["cmd"] = cmd
    except (AgfrcError, OSError, ValueError) as e:
        result = {"ok": False, "error": str(e), "cmd": cmd}
    except Exception:
        # Never let an unexpected error kill the socket; report it cleanly.
        traceback.print_exc()
        result = {"ok": False, "error": f"internal error: {traceback.format_exc(limit=1).strip().splitlines()[-1]}", "cmd": cmd}
    server.send_message(client, json.dumps(result))


def on_connect(client, server):
    print(f"client connected: {client['id']}")


def on_disconnect(client, server):
    print(f"client disconnected: {client['id']}")


def main():
    server = WebsocketServer(host="127.0.0.1", port=PORT)
    server.set_fn_message_received(on_message)
    server.set_fn_new_client(on_connect)
    server.set_fn_client_left(on_disconnect)
    print(f"AGFRC V3 Servo Configurator backend")
    print(f"WebSocket server on ws://localhost:{PORT}")
    print(f"Open http://localhost:8092/backend.html in any browser")
    server.run_forever()


if __name__ == "__main__":
    main()
