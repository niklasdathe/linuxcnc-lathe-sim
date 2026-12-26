#!/usr/bin/env python3
"""Stand-in for the Mesa 7I96S and all that is wired to it on the Intui lathe (HAL component `bench`).

Original code (proprietary, see LICENSE). It answers LinuxCNC's own `hm2_eth` driver over UDP, so the real
configuration of the machine runs without the board. Sources: Mesa's published register map of HostMot2 (`regmap`), the
manual of the 7I96S for LBP16 and the terminals, LinuxCNC's man pages hostmot2(9), hm2_eth(9), hm2_pktuart(3), and what
the running driver writes and reads. No driver source was used. Behind the terminals: `a6_drive_sim.py`, `lid_sim.py`,
`intui_turret_sim.py`.

What it shows: LinuxCNC's driver, our wiring list, scales, Modbus file and sequences fit together. What it cannot show:
timing on a real network, noise, and whether the real drives do what their manual says.
"""

from __future__ import annotations

import os
import signal
import socket
import struct
import sys
import time

from a6_drive_sim import AxisDrive, SpindleDrive, StopCircuit, TurretBoard

PORT = 27181
CLOCK = 100_000_000
STEPS, INPUTS = 5, 11
# tag, version, instances, base, registers, bit map of the registers with one word per instance
MODULES = ((26, 0, 1, 0x7000, 7, 0), (2, 0, 1, 0x0C00, 3, 0), (3, 0, 3, 0x1000, 5, 0x1F), (45, 0, 1, 0xB000, 1, 0),
           (6, 0, 1, 0x4100, 5, 0x03), (5, 2, STEPS, 0x2000, 10, 0x1FF), (4, 2, 1, 0x3000, 5, 0x03), (195, 0, 1, 0x7D00, 2, 0),
           (35, 0, 1, 0x8500, 5, 0), (128, 0, 1, 0x0200, 1, 0), (27, 3, 1, 0x6100, 4, 0x0F), (28, 3, 1, 0x6500, 4, 0x0F))
FAST_CLOCK = (6,)  # the analog output's pulses come from the fast clock


def identity() -> bytearray:
    """The board's description of itself, which the driver reads first."""
    mem = bytearray(0x10000)
    word = lambda at, *v: struct.pack_into(f"<{len(v)}I", mem, at, *v)  # noqa: E731
    word(0x100, 0x55AACAFE)
    mem[0x104:0x10C] = b"HOSTMOT2"
    word(0x10C, 0x400)
    word(0x400, 3, 0x40, 0x200)
    mem[0x40C:0x414] = b"MESA7I96"
    word(0x414, 9, 256, 3, 51, 17, CLOCK, 2 * CLOCK, 4, 64, 256, 4)
    for k, (tag, version, count, base, regs, per) in enumerate(MODULES):
        struct.pack_into("<BBBBHBBI", mem, 0x440 + 12 * k, tag, version, 2 if tag in FAST_CLOCK else 1, count, base, regs, 0, per)
    OUT = 0x80
    pins = [(n + 1, 35, 0) for n in range(INPUTS)] + [(OUT + 1 + n, 195, 0) for n in range(4)] + [(OUT + 5 + n, 45, 0) for n in range(2)]
    for s in range(STEPS):
        pins += [(OUT + 1, 5, s), (OUT + 2, 5, s)]
    pins += [(1, 4, 0), (2, 4, 0), (3, 4, 0), (1, 28, 0), (OUT + 1, 27, 0), (OUT + 2, 27, 0), (OUT + 0x20, 195, 0)]
    pins += [(0, 0, 0)] * (51 - len(pins))
    for k, (pin, tag, unit) in enumerate(pins):
        struct.pack_into("<BBBB", mem, 0x600 + 4 * k, pin, tag, unit, 3)
    return mem


class Board:
    """The registers of the board. `inputs` is a bit field; `outputs`, `analog` and `steps` are what comes out."""

    def __init__(self, bus=(), per_rev: int = 2400):
        self.per_rev = per_rev  # encoder counts from index to index
        self.mem = identity()
        self.space = {k: bytearray(0x10000) for k in range(1, 8)}
        self.space[7][:16] = b"7I96S".ljust(16, b"\0")
        struct.pack_into("<HHH", self.space[7], 16, 3, 19, 0)
        self.at = [0] * 8
        self.bus = bus  # Modbus stations
        self.inputs = 0
        self.wheel = 0  # counter of the hand wheel, on inputs 0 and 1
        self.steps = [0.0] * STEPS  # pulses sent, with sign
        self._rate = [0.0] * STEPS
        self.counts = 0.0  # of the encoder
        self._speed = 0.0  # counts per second
        self._latched = self._control = 0
        self._zero = 0
        self.packets = 0
        self.now = self._cookie = 0.0
        self.bitten = False
        self.tx: list[int] = []
        self.rx: list[bytes] = []
        self._coming: list[tuple[float, bytes]] = []
        self._data: list[int] = []
        self.baud = 0
        self.frames = 0

    # ---- what comes out
    def _w(self, at: int) -> int:
        return struct.unpack_from("<I", self.mem, at)[0]

    @property
    def outputs(self) -> int:
        """OUT0 .. OUT5. All open when the watchdog has bitten."""
        return 0 if self.bitten else self._w(0x7D00) & 0x0F | self._w(0xB000) & 0x30

    @property
    def analog(self) -> float:
        """Share of the voltage that is fed into SPINDLE+."""
        on = not self.bitten and self._w(0x4500) & 1
        return (self._w(0x4100) & 0x7FFFFFFF) / 0x0FFF0000 if on else 0.0

    # ---- time
    def run(self, now: float, counts: float, speed: float) -> None:
        """`counts` of the encoder at this moment and its counts per second."""
        dt, self.now = now - self.now if self.now else 0.0, now
        timer = self._w(0x0C00)
        if self._cookie and not timer >> 31 and now - self._cookie > (timer + 1) / CLOCK:
            self.bitten = True
        for k in range(STEPS):
            if not self.bitten:
                self.steps[k] += self._rate[k] * dt
        self._speed = speed
        rev = self.per_rev
        if self._control & 0x10 and counts // rev != self.counts // rev:  # the index passed
            edge = (max(counts // rev, self.counts // rev)) * rev
            self._latched = int(edge - self._zero) & 0xFFFF
            if self._control & 0x20:
                self._zero = int(edge)
            if self._control & 0x40:
                self._control &= ~0x70
        self.counts = counts
        while self._coming and self._coming[0][0] <= now:
            self.rx.append(self._coming.pop(0)[1])

    def _stamp(self, t: float) -> int:
        return int(t * CLOCK / ((self._w(0x3200) & 0xFFFF) + 2)) & 0xFFFF

    # ---- registers of the board, 32 bit
    def read(self, at: int) -> int:
        if 0x2100 <= at < 0x2100 + 4 * STEPS:
            return int(self.steps[(at - 0x2100) // 4] * 65536) & 0xFFFFFFFF
        if at == 0x3000:
            n = int(self.counts // 1)
            edge = self.now
            if self._speed:
                edge -= ((self.counts - n) if self._speed > 0 else (n + 1 - self.counts)) / abs(self._speed)
            return self._stamp(edge) << 16 | (n - self._zero) & 0xFFFF
        if at == 0x3100:
            return self._latched << 16 | self._control & 0xFFFF
        if at == 0x3300:
            return self._stamp(self.now)
        if at in (0x8700, 0x8800):  # filtered, raw
            return self.inputs
        if at == 0x8900:  # four 8 bit counters
            return self.wheel & 0xFF
        if at == 0x0D00:
            return int(self.bitten)
        if at == 0x6400:
            return 0
        if at == 0x6800:
            return (0x200000 if self.rx or self._data else 0) | min(len(self.rx), 16) << 16
        if at == 0x6600:
            if not self.rx:
                return 0
            f = self.rx.pop(0)
            f4 = f + b"\0" * (-len(f) % 4)
            self._data += struct.unpack(f"<{len(f4) // 4}I", f4)
            return len(f)
        if at == 0x6500:
            return self._data.pop(0) if self._data else 0
        return self._w(at)

    def write(self, at: int, v: int) -> None:
        struct.pack_into("<I", self.mem, at, v)
        if 0x2000 <= at < 0x2000 + 4 * STEPS:
            self._rate[(at - 0x2000) // 4] = (v - (v >> 31 << 32)) * CLOCK / 2**32
        elif 0x2100 <= at < 0x2100 + 4 * STEPS:
            self.steps[(at - 0x2100) // 4] = v / 65536
        elif at == 0x3100:
            self._control = v & 0xFFFF
        elif at == 0x0E00 and v >> 24 == 0x5A:
            self._cookie = self.now or time.monotonic()
        elif at == 0x0D00:
            self.bitten = False
        elif at == 0x6100:
            self.tx.append(v)
        elif at == 0x6300:
            self.baud = v
        elif at == 0x6200:
            n = v & 0x3FF
            self._send(struct.pack(f"<{len(self.tx)}I", *self.tx)[:n])
            del self.tx[: (n + 3) // 4]
        elif at == 0x6400 and v & 0x10000:
            self.tx.clear()
        elif at == 0x6800 and v & 0x10000:
            self.rx.clear(), self._coming.clear(), self._data.clear()

    def _send(self, frame: bytes) -> None:
        """RS485: 115200 baud, and 1 ms until a drive answers (C0A.03)."""
        self.frames += 1
        for s in self.bus:
            reply = s.answer(frame)
            if reply:
                self._coming.append((self.now + (len(frame) + len(reply)) * 10 / 115200 + 0.001, reply))

    # ---- LBP16
    def packet(self, d: bytes) -> bytes:
        i, out, at = 0, bytearray(), self.at
        self.packets += 1
        struct.pack_into("<H", self.space[6], 8, self.packets & 0xFFFF)
        while i + 2 <= len(d):
            c = d[i] | d[i + 1] << 8
            i += 2
            write, info, space, size, step, n = c >> 15, c >> 13 & 1, c >> 10 & 7, 1 << (c >> 8 & 3), c >> 7 & 1, c & 127
            if c >> 14 & 1:
                at[space] = d[i] | d[i + 1] << 8
                i += 2
            for _ in range(n):
                p = at[space]
                if write:
                    if space == 0:
                        self.write(p, int.from_bytes(d[i : i + size], "little"))
                    elif space in (4, 6):
                        self.space[space][p : p + size] = d[i : i + size]
                    i += size
                elif info:
                    out += bytes(size)
                elif space == 0:
                    out += self.read(p).to_bytes(4, "little")[:size]
                else:
                    out += self.space[space][p : p + size]
                if step:
                    at[space] = p + size & 0xFFFF
        return bytes(out)


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
    num = lambda s, k: float(ini.find(s, k))  # noqa: E731
    lead, pulses = num("DRIVES", "LEAD"), num("DRIVES", "PULSES_PER_TURN")
    axes = {}
    for k, (name, station) in enumerate((("x", 1), ("z", 2))):
        d = AxisDrive(station, pulses, 0.0)
        # where the slide stands when the lathe is switched on, and how its encoder was mounted
        d.sign = num("DRIVES", f"{name.upper()}_SIGN")
        d.turns = d.sign * (num("BENCH", f"{name.upper()}_START") + num("DRIVES", f"{name.upper()}_ZERO")) / lead
        d.zero, d.channel = num("DRIVES", f"{name.upper()}_ZERO"), k
        axes[name] = d
    spindle = SpindleDrive(3, num("SPINDLE_DRIVE", "RPM_AT_10V"), num("SPINDLE_DRIVE", "BELT"), num("BENCH", "SPINDLE_RAMP"))
    counts_per_rev = num("SPINDLE_DRIVE", "ENCODER_COUNTS")
    turret, stop = TurretBoard(4), StopCircuit()
    board = Board((*axes.values(), spindle, turret), int(counts_per_rev))
    turret_steps = num("TURRET", "MOTOR_STEPS")

    h = hal.component("bench")
    for name in ("latch", "magnet", "stop", "seated", "weld-1", "weld-2", "stop-2-stuck", "spindle-silent", "spindle-trip", "probe", "x-silent", "z-silent",
                 "x-battery-empty", "z-battery-empty", "wheel-on-x", "wheel-on-z"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    h.newpin("station", hal.HAL_S32, hal.HAL_IN)
    h.newpin("wheel", hal.HAL_S32, hal.HAL_IN)  # clicks of the hand wheel
    h.newpin("spindle-torque", hal.HAL_FLOAT, hal.HAL_IN)  # share of the rated torque
    for name in ("x-push", "z-push"):  # mm that somebody has pushed the slide by hand, or a crash has
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("mains", "k1", "k2", "coil", "coolant"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for name in ("x", "z", "rpm", "revs", "volts", "turret-motor"):  # what is really there
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    for name in ("packets", "frames"):
        h.newpin(name, hal.HAL_U32, hal.HAL_OUT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((ini.find("BOARD", "ADDRESS"), PORT))
    sock.settimeout(0.02)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    pushed = {"x": 0.0, "z": 0.0}
    last, seen = time.monotonic(), 0.0

    def world(now: float) -> None:
        """Everything behind the terminals."""
        nonlocal last
        dt, last = now - last, now
        out = board.outputs
        stop.weld1, stop.weld2, stop.stop2_stuck = h["weld-1"], h["weld-2"], h["stop-2-stuck"]
        stop.step(h["latch"], h["magnet"], h["stop"], bool(out & 4))
        for name, d in axes.items():
            d.silent, d.battery = h[f"{name}-silent"], not h[f"{name}-battery-empty"]
            push = h[f"{name}-push"]
            d.turns += d.sign * (push - pushed[name]) / lead
            pushed[name] = push
            d.step(dt, stop.mains, bool(out & 16), board.steps[d.channel])
            h[name] = d.sign * d.turns * lead - d.zero
        spindle.silent, spindle.tripped, spindle.torque = h["spindle-silent"], h["spindle-trip"], h["spindle-torque"]
        spindle.step(dt, stop.mains, bool(out & 8), 5.0 * board.analog, bool(out & 32))
        turret.station_no, turret.seated = h["station"], h["seated"]
        ready = stop.mains and all(d.alive and not d.fault for d in axes.values()) and not spindle.tripped
        # IN0 and IN1 hand wheel, IN2 latch, IN3 magnet, IN4 behind the stop button, IN5 contactors released,
        # IN6 spindle stands, IN7 drives without alarm, IN8 probe, IN9 and IN10 axis switch of the hand wheel
        board.wheel = h["wheel"]
        bits = (0, 0, h["latch"], h["magnet"], h["latch"] and not h["stop"], stop.released, spindle.still, ready, h["probe"],
                h["wheel-on-x"], h["wheel-on-z"])
        board.inputs = sum(1 << k for k, b in enumerate(bits) if b)
        h["mains"], h["k1"], h["k2"], h["coil"], h["coolant"] = stop.mains, stop.k1, stop.k2, bool(out & 2), bool(out & 1)
        h["rpm"], h["revs"], h["volts"] = spindle.rpm / spindle.belt, spindle.revs, 5.0 * board.analog
        h["turret-motor"] = board.steps[3] / turret_steps
        h["packets"], h["frames"] = board.packets & 0xFFFFFFFF, board.frames & 0xFFFFFFFF

    world(last)
    h.ready()
    try:
        while True:
            try:
                d, sender = sock.recvfrom(1500)
            except TimeoutError:
                d = b""
            now = time.monotonic()
            rps = spindle.rpm / spindle.belt / 60.0
            board.run(now, (spindle.revs + rps * (now - last)) * counts_per_rev, rps * counts_per_rev)
            if d and (reply := board.packet(d)):
                sock.sendto(reply, sender)
            if now - seen >= 0.001:
                seen = now
                world(now)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
