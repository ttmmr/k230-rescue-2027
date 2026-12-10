"""K230 / STM32 protocol V2. Pure Python, also tested on the PC.

Telemetry uses cumulative counters and integrated gyro from STM32. Transport
batching and a lost frame do not change the measured distance/rotation.
"""
import struct

VERSION = "2026-12-09-v2"

def crc16(data):
    crc = 0xffff
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc

def delta(value, previous, bits):
    half = 1 << (bits-1)
    return ((value-previous+half) & ((1 << bits)-1))-half

class ControlLink:
    def __init__(self, uart):
        self.uart = uart
        self.seq = 0
        self.claw = "7"
        self.camera = "b"

    def any(self): return self.uart.any()
    def read(self, size=1): return self.uart.read(size)

    def send(self, text):
        """Stage servo targets; a stop always transmits immediately."""
        c = text.strip()
        if c in ("6", "7"):
            self.claw = c
        elif c in ("b", "c"):
            self.camera = c
        elif c == "4":
            self.drive("4")
        else:
            raise ValueError("use drive() for motion")

    def drive(self, motion, ttl_ms=300):
        if motion not in ("0", "1", "2", "3", "4", "5", "8", "9"):
            raise ValueError("invalid motion")
        ttl = max(20, min(500, int(ttl_ms)))
        self.seq = (self.seq+1) & 255
        frame = struct.pack("<BBBBBBHBB", 0xaa, 0x55, 2, 12, self.seq,
                            ord(motion), ttl, ord(self.claw), ord(self.camera))
        self.uart.write(frame + struct.pack("<H", crc16(frame)))

class TelemetryDecoder:
    def __init__(self):
        self.buffer = b""
        self.previous = None
        self.frames = self.bad = self.dropped = self.lost = 0

    def feed(self, data):
        self.buffer += bytes(data)
        out = []
        while len(self.buffer) >= 4:
            if self.buffer[:4] != b"\xa5\x5a\x02\x20":
                self.buffer = self.buffer[1:]
                self.dropped += 1
                continue
            if len(self.buffer) < 32:
                break
            b = self.buffer[:32]
            if crc16(b[:30]) != (b[30] | (b[31] << 8)):
                self.bad += 1
                self.buffer = self.buffer[1:]
                continue
            self.buffer = self.buffer[32:]
            seq, flags, ack, tick, gz, c0, c1, c2, c3, integral, motion, claw, camera, errors = struct.unpack("<HBBIhHHHHIBBBB", b[4:30])
            counters = (c0, c1, c2, c3)
            r = dict(seq=seq, flags=flags, ack=ack, tick=tick, gz=gz,
                     counters=counters, integral=integral, motion=chr(motion),
                     claw=chr(claw), camera=chr(camera), errors=errors,
                     dt_ms=0, dc=(0,0,0,0), dg=0, reboot=False)
            old = self.previous
            if old is not None:
                dt = (tick-old['tick']) & 0xffffffff
                gap = (seq-old['seq']) & 0xffff
                if dt == 0:
                    continue
                if dt > 0x7fffffff:
                    # A restarted MCU cannot share the old pose origin.
                    r['reboot'] = True
                elif gap == 0:
                    continue
                else:
                    r['dt_ms'] = dt
                    r['dc'] = tuple(delta(counters[i], old['counters'][i], 16) for i in range(4))
                    r['dg'] = delta(integral, old['integral'], 32)
                    if gap < 0x8000: self.lost += gap-1
            self.previous = r
            self.frames += 1
            out.append(r)
        return out
