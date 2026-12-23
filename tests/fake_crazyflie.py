"""A stand-in Crazyflie with a Lighthouse deck, for testing the bench scripts without
hardware. It speaks enough of the CRTP protocol over UDP for cflib to connect, read and
set parameters, stream logs, echo packets and stream Lighthouse angles, with known
noise, dropout and delay. It only imitates the protocol: passing against it does not
show that a real drone behaves the same."""
import random
import socket
import struct
import threading
import time

FLOAT_LOG, U8_LOG = 7, 1
U8, U16, F32 = 0x08, 0x09, 0x06
READ_ONLY = 0x40
FORMATS = {U8: "<B", U16: "<H", F32: "<f"}

LOGS = [("stateEstimate", "x", FLOAT_LOG), ("stateEstimate", "y", FLOAT_LOG),
        ("stateEstimate", "z", FLOAT_LOG), ("stabilizer", "roll", FLOAT_LOG),
        ("stabilizer", "pitch", FLOAT_LOG), ("lighthouse", "x", FLOAT_LOG),
        ("lighthouse", "y", FLOAT_LOG), ("lighthouse", "z", FLOAT_LOG),
        ("lighthouse", "posRt", FLOAT_LOG), ("lighthouse", "status", U8_LOG)]
STATION_PERIODS = (959000 / 48e6, 957000 / 48e6)    # V2 channels 1 and 2


class FakeCrazyflie:
    def __init__(self, noise_m=0.002, dropout=0.1, sweep_noise=0.0002, filter_hz=45.0,
                 echo_delay=0.0, echo_loss=0.0, status=2):
        self.noise_m, self.dropout, self.sweep_noise = noise_m, dropout, sweep_noise
        self.echo_delay, self.echo_loss = echo_delay, echo_loss
        self.rng = random.Random(1)
        self.values = {"stateEstimate.x": 1.0, "stateEstimate.y": 2.0,
                       "stateEstimate.z": 0.0, "lighthouse.x": 0.0, "lighthouse.y": 0.0,
                       "lighthouse.z": 0.0, "lighthouse.posRt": filter_hz * 8,
                       "lighthouse.status": status}
        self.params = [["stabilizer", "estimator", U8, 2],
                       ["deck", "bcLighthouse4", U8 | READ_ONLY, 1],
                       ["lighthouse", "method", U8, 1],
                       ["lighthouse", "systemType", U8, 2],
                       ["lighthouse", "sweepStd2", F32, 0.001],
                       ["locSrv", "enLhAngleStream", U8, 0]]
        self.written = []       # every parameter write, in order
        self.ports_seen = set()
        self.setpoints = []     # raw payloads on the setpoint port
        self.blocks = {}        # id -> [variables, period in s or None, next time]
        self.client = None
        self.running = True
        self.t0 = time.monotonic()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.uri = f"udp://127.0.0.1:{self.sock.getsockname()[1]}"
        self.threads = [threading.Thread(target=f, daemon=True)
                        for f in (self._receive, self._stream)]
        for t in self.threads:
            t.start()

    def close(self):
        self.running = False
        for t in self.threads:
            t.join()
        self.sock.close()

    def param(self, name):
        return next(p[3] for p in self.params if f"{p[0]}.{p[1]}" == name)

    def _send(self, port, channel, data):
        if self.client and self.running:
            self.sock.sendto(bytes([port << 4 | channel]) + bytes(data), self.client)

    # --- requests from cflib ---

    def _receive(self):
        while self.running:
            try:
                raw, self.client = self.sock.recvfrom(64)
            except (socket.timeout, ConnectionError):
                continue
            port, channel, data = raw[0] >> 4, raw[0] & 3, raw[1:]
            self.ports_seen.add(port)
            if port == 3:
                self.setpoints.append(bytes(data))
            elif port == 15 and channel == 1:
                self._send(15, 1, b"Bitcraze Crazyflie\0")
            elif port == 15 and channel == 0:
                self._echo(data)
            elif port == 13 and channel == 1:
                self._send(13, 1, bytes([data[0], 10]))
            elif port == 4 and channel == 0:
                self._send(4, 0, bytes([data[0], 0]))
            elif port in (2, 5) and channel == 0:
                self._toc(port, data)
            elif port == 5 and channel == 1:
                self._log_command(data)
            elif port == 2 and channel in (1, 2):
                self._param_access(channel, data)

    def _echo(self, data):
        if data[0] == 0:            # cflib's own ping
            self._send(15, 0, data)
        elif self.rng.random() >= self.echo_loss:
            threading.Timer(self.echo_delay, self._send, (15, 0, data)).start()

    def _toc(self, port, data):
        items = LOGS if port == 5 else self.params
        if data[0] == 3:
            crc = 0xFA4E0000 + port     # unknown to any real TOC cache
            self._send(port, 0, struct.pack("<BHI", 3, len(items), crc) + b"\x10\x80")
        elif data[0] == 2:
            i = struct.unpack("<H", data[1:3])[0]
            group, name, kind = items[i][:3]
            self._send(port, 0, struct.pack("<BHB", 2, i, kind)
                       + f"{group}\0{name}\0".encode())

    def _log_command(self, data):
        cmd, block = data[0], data[1] if len(data) > 1 else 0
        if cmd == 6:
            names = []
            for k in range(2, len(data), 3):
                group, name, _ = LOGS[struct.unpack("<H", data[k + 1:k + 3])[0]]
                names.append(f"{group}.{name}")
            self.blocks[block] = [names, None, 0.0]
        elif cmd == 3:
            self.blocks[block][1:] = [data[2] / 100.0, time.monotonic()]
        elif cmd in (2, 4):
            self.blocks.pop(block, None)
        elif cmd == 5:
            self.blocks.clear()
        self._send(5, 1, bytes([cmd, block, 0]))

    def _param_access(self, channel, data):
        i = struct.unpack("<H", data[:2])[0]
        p = self.params[i]
        fmt = FORMATS[p[2] & 0x0F]
        if channel == 2:
            p[3] = struct.unpack(fmt, data[2:])[0]
            self.written.append((f"{p[0]}.{p[1]}", p[3]))
            self._send(2, 2, data)
        else:
            self._send(2, 1, data[:2] + b"\0" + struct.pack(fmt, p[3]))

    # --- streams from the drone ---

    def _stream(self):
        due = [time.monotonic()] * len(STATION_PERIODS)
        while self.running:
            now = time.monotonic()
            for b, period in enumerate(STATION_PERIODS):
                while due[b] <= now:
                    due[b] += period
                    if self.rng.random() >= self.dropout:
                        self._reading(b)
            for block, (names, period, nxt) in list(self.blocks.items()):
                while period and nxt <= now:
                    stamp = int((nxt - self.t0) * 1000)
                    nxt += period
                    if block in self.blocks:
                        self.blocks[block][2] = nxt
                    self._send(5, 2, bytes([block]) + struct.pack("<I", stamp)[:3]
                               + struct.pack(f"<{len(names)}f",
                                             *(self.values.get(n, 0.0) for n in names)))
            time.sleep(0.001)

    def _reading(self, station):
        if self.param("locSrv.enLhAngleStream"):
            # One V2 sweep has noise s: horizontal = mean of two sweeps, s / sqrt(2)
            h = [0.3 + self.rng.gauss(0, self.sweep_noise / 2 ** 0.5) for _ in range(4)]
            v = [0.1 + self.rng.gauss(0, self.sweep_noise * 1.22) for _ in range(4)]
            self._send(6, 1, struct.pack(
                "<BBfeeefeee", 10, station, h[0], *(h[0] - a for a in h[1:]),
                v[0], *(v[0] - a for a in v[1:])))
        # The unfiltered position only updates when the beams are intersected on board
        if station == 0 and self.param("lighthouse.method") == 0:
            for axis, true in (("x", 1.0), ("y", 2.0), ("z", 0.0)):
                self.values[f"lighthouse.{axis}"] = true + self.rng.gauss(0, self.noise_m)
