"""A simulated dongle + servo that follows PROTOCOL.md, for offline tests."""


class FakeDongle:
    vendor = "STM32 test"
    product = "fake"

    def __init__(self, servo_id, config, addr=0, info=b"", busy_reads=0, bus_errors=0):
        self.bus_errors = bus_errors    # reads answered with status 02 first
        self.servo_id, self.config = bytes(servo_id), bytearray(config)
        self.addr, self.info = addr, info
        self.busy_reads, self.busy = busy_reads, 0
        self.log, self.reply, self.drop_writes = [], b"", False
        self.initialised = True
        # bootloader
        self.chip, self.key, self.flash = b"\x12\x34", bytes(range(100, 122)), {}
        self.erased, self.exited, self.corrupt = [], False, False
        self.session = None

    def close(self):
        pass

    def write(self, frame):
        assert len(frame) == 64 and frame[0] == 4
        self.log.append(bytes(frame))
        cmd = frame[1]
        status, data = 0, b""
        if cmd >= 0x80 and cmd <= 0x83 or cmd in (0x9A, 0xAB, 0xAC):
            n, body = frame[2], frame[3:]
            data = self.boot(cmd, bytes(body[:n]))
        else:
            addr, n, body = frame[2] << 8 | frame[3], frame[4], frame[5:]
            if cmd == 0x91:
                data = bytes([1 if self.initialised else 0]).ljust(n, b"\x07")
            elif cmd == 0x90:
                assert addr == 0x100 and n == 0x20
                self.initialised = True
            elif cmd == 0x8A:
                want = 0xFE if self.servo_id[0] == 0xA5 else 4
                if n == want:
                    data = self.servo_id
                else:
                    status = 0xFA
            elif cmd == 0xCD:
                assert n <= 0x3B
                if self.bus_errors:
                    self.bus_errors -= 1
                    status, data = 2, b"\x12\xbf\xff"     # junk, as seen on hardware
                elif self.info and addr == 0x55AA:
                    data = self.info[:n]
                elif self.busy:
                    self.busy -= 1
                    data = bytes(n)
                else:
                    data = bytes(self.config[addr - self.addr:addr - self.addr + n])
            elif cmd == 0xCB:
                assert n <= 0x3B
                if not self.drop_writes:
                    if self.addr:       # 438: a9 marker, 21 bytes, checksum
                        assert addr == 0x55A9 and n == 0x17 and body[0] == 0xA9
                        assert sum(body[1:22]) & 0xFF == body[22]
                        self.config[:21] = body[1:22]
                    else:
                        self.config[addr:addr + n] = body[:n]
                self.busy = self.busy_reads
            elif cmd == 0x5A:
                data = b"\xaa"
            else:
                raise AssertionError(f"unexpected command {cmd:#x}")
        self.reply = (bytes([4, 1, status, frame[3], frame[4]]) + data).ljust(64, b"\0")

    def boot(self, cmd, data):
        if cmd == 0x80:
            return b"V1.0" + self.chip
        if cmd == 0x81:
            assert len(data) == 22
            self.session = bytes(a ^ b for a, b in zip(data, self.key))
            return self.key
        if cmd == 0x82:
            d = bytes(a ^ b for a, b in zip(data, self.session))
            if d[0] == 0x0A:
                self.erased.append(d[1:3])
                return b"\x55"
            assert d[0] == 0x3A and d[4] == 0
            self.flash[d[2] << 8 | d[3]] = d[5:5 + d[1]]
            csum = -sum(d[1:5 + d[1]]) & 0xFF
            return bytes([csum ^ (1 if self.corrupt else 0)])
        if cmd == 0x83:
            assert data[:3] == b"\xff\x55\xaa"
            self.exited = True
        return b""

    def read(self, timeout):
        r, self.reply = self.reply, b""
        return r
