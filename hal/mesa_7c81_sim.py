#!/usr/bin/env python3
"""Stand-in for the Mesa 7C81 and all that is wired to it on the Intui lathe (HAL component `bench`).

Original code (proprietary, see LICENSE). It answers LinuxCNC's own `hm2_spix` driver, whose SPI port `spidev_bench.c` leads
here, so the real configuration of the machine runs without the board. Sources: Mesa's published register map of HostMot2
(`regmap`), the manual of the 7C81 for the SPI frames, the headers and the configuration 5ABOBX3, LinuxCNC's man pages
hostmot2(9) and hm2_spix(9), and what the running driver writes and reads. No driver source was used. Behind the headers: the
interface board (not designed yet, IntuiLATHE `mechanics/docs/control-board.md`), `a6_drive_sim.py`, `lid_sim.py`,
`intui_turret_sim.py`. The RS485 bus is a pseudo terminal, where the lathe has a USB adapter.

The lathe's time goes on with LinuxCNC's servo cycles (class `Time`), so a computer that stops for a moment stops the lathe too.
Only the board's watchdog and the bus look at the real clock.

What it shows: LinuxCNC's driver, our wiring list, scales, the bus and the sequences fit together. What it cannot show:
timing on a real Raspberry Pi, noise, and whether the real drives do what their manual says.
"""

from __future__ import annotations

import os
import pty
import select
import signal
import socket
import struct
import sys
import time
import tty

from a6_drive_sim import AxisDrive, SpindleDrive, StopCircuit, TurretBoard

PORT = 27181  # of spidev_bench.c
CLOCK = 100_000_000
WIDTH, PINS = 19, 57  # pins per header with its serial port, and in all
STEPS, ENCODERS, PWMS = 12, 3, 3  # of the configuration 5ABOBX3
# tag, version, instances, base, registers, bit map of the registers with one word per instance
MODULES = ((26, 0, 1, 0x7000, 7, 0), (2, 0, 1, 0x0C00, 3, 0), (3, 0, 3, 0x1000, 5, 0x1F), (4, 2, ENCODERS, 0x3000, 5, 0x03),
           (5, 2, STEPS, 0x2000, 10, 0x1FF), (6, 0, PWMS, 0x4100, 5, 0x03), (128, 0, 1, 0x0200, 1, 0))
FAST_CLOCK = (6,)  # the PWM comes from the fast clock
# pin of a header as on a DB25 plug -> bit of its port (manual of the 7C81, tables of P1, P2, P7)
BIT = {1: 0, 14: 1, 2: 2, 15: 3, 3: 4, 16: 5, 4: 6, 17: 7, 5: 8, 6: 9, 7: 10, 8: 11, 9: 12, 10: 13, 11: 14, 12: 15, 13: 16}
HEADER = {"P1": 0, "P2": 19, "P7": 38}


def gpio(name: str) -> int:
    """Number of a pin in LinuxCNC (`hm2_7c81.0.gpio.NNN`), written as header and DB25 pin: "P2-16" is 24."""
    header, pin = name.split("-")
    return HEADER[header] + BIT[int(pin)]


# What hangs on the headers. Outputs are on while their pin is low: the board pulls its pins up before LinuxCNC runs and after
# the watchdog, so everything is off then.
PWM, SPINDLE_ON, AXES_ON, BACKWARDS = gpio("P1-1"), gpio("P1-14"), gpio("P1-16"), gpio("P1-17")
COOLANT, LATCH, CONTACTORS = gpio("P2-1"), gpio("P2-14"), gpio("P2-16")
INPUTS = {"probe": gpio("P1-10"), "wheel-on-x": gpio("P2-10"), "wheel-on-z": gpio("P2-13"), "latch": gpio("P2-2"), "magnet": gpio("P2-3"),
          "after-stop": gpio("P2-4"), "released": gpio("P2-5"), "spindle-still": gpio("P2-6"), "no-alarm": gpio("P2-7")}


def identity() -> bytearray:
    """The board's description of itself, which the driver reads first."""
    mem = bytearray(0x10000)
    word = lambda at, *v: struct.pack_into(f"<{len(v)}I", mem, at, *v)  # noqa: E731
    word(0x100, 0x55AACAFE)
    mem[0x104:0x10C] = b"HOSTMOT2"
    word(0x10C, 0x400)
    word(0x400, 3, 0x40, 0x200)
    mem[0x40C:0x414] = b"MESA7C81"
    word(0x414, 9, 144, 3, PINS, WIDTH, CLOCK, 2 * CLOCK, 4, 64, 256, 4)
    for k, (tag, version, count, base, regs, per) in enumerate(MODULES):
        struct.pack_into("<BBBBHBBI", mem, 0x440 + 12 * k, tag, version, 2 if tag in FAST_CLOCK else 1, count, base, regs, 0, per)
    out, pins = 0x80, [(0, 0, 0)] * PINS
    for h, header in enumerate(HEADER):  # the same on all three: PWM on 1, four step and direction pairs from 2, encoder on 11 to 13
        pins[gpio(f"{header}-1")] = (out + 1, 6, h)
        for k in range(4):
            pins[gpio(f"{header}-{2 + 2 * k}")], pins[gpio(f"{header}-{3 + 2 * k}")] = (out + 1, 5, 4 * h + k), (out + 2, 5, 4 * h + k)
        for k in range(3):
            pins[gpio(f"{header}-{11 + k}")] = (k + 1, 4, h)
    for k, (pin, tag, unit) in enumerate(pins):
        struct.pack_into("<BBBB", mem, 0x600 + 4 * k, pin, tag, unit, 3)
    return mem


class Bus:
    """RS485 line: takes what comes in, answers in the name of the stations 1 ms after a request ends (C0A.03)."""

    def __init__(self, stations, baud: int = 115200):
        self.stations, self.byte = stations, 10 / baud
        self.frames, self._in, self._last = 0, b"", 0.0
        self._out: list[tuple[float, bytes]] = []

    def take(self, now: float, data: bytes) -> None:
        if now - self._last > 0.005:  # a gap starts a new frame (Modbus over serial line V1.02, 2.5.1.1)
            self._in = b""
        self._in, self._last = self._in + data, now
        if len(self._in) >= 8:  # every request to read has eight bytes
            frame, self._in = self._in[:8], self._in[8:]
            self.frames += 1
            for s in self.stations:
                if reply := s.answer(frame):
                    self._out.append((now + (8 + len(reply)) * self.byte + 0.001, reply))

    def give(self, now: float) -> bytes:
        return self._out.pop(0)[1] if self._out and self._out[0][0] <= now else b""


class Time:
    """The lathe's own time. Pulses go on at the last speed until LinuxCNC's next cycle. By the real clock a computer busy with
    something else for 15 ms would let a slide at 167 mm/s run 2.5 mm too far, a following error that says nothing about the
    lathe. So every cycle is worth its period, and the real clock counts only while no cycles come: before LinuxCNC starts
    and after it has died, when the watchdog has bitten."""

    def __init__(self, period: float, alone: float, real: float):
        self.period, self.alone = period, alone  # s: of the servo thread; without a cycle until the real clock counts
        self.now = self._real = self._cycle_at = real
        self._cycles = 0

    def look(self, real: float, cycles: int) -> float:
        """`cycles`: how many LinuxCNC has begun in all. Returns the time that has passed for the lathe."""
        before = self.now
        if cycles != self._cycles:
            self.now += (cycles - self._cycles) * self.period
            self._cycles, self._cycle_at = cycles, real
        elif real - self._cycle_at > self.alone:
            self.now += real - self._real
        self._real = real
        return self.now - before


class Board:
    """The registers of the board. `inputs` holds the level of every pin from outside, `steps` the pulses that came out."""

    def __init__(self, per_rev: int = 2400):
        self.per_rev = per_rev  # encoder counts from index to index
        self.mem = identity()
        self.inputs = (1 << PINS) - 1  # pulled up
        self.wheel = 0  # counts of the second encoder, the hand wheel
        self.steps = [0.0] * STEPS  # pulses sent, with sign
        self._rate = [0.0] * STEPS
        self.counts = 0.0  # of the first encoder, the spindle
        self._speed = 0.0  # counts per second
        self._latched = self._control = 0
        self._zero = 0
        self.packets = 0
        self.now = self._real = self._cookie = 0.0
        self.bitten = False

    # ---- what comes out
    def _w(self, at: int) -> int:
        return struct.unpack_from("<I", self.mem, at)[0]

    def _bit(self, register: int, pin: int) -> int:
        return self._w(register + 4 * (pin // WIDTH)) >> pin % WIDTH & 1

    def driven(self, pin: int) -> bool:
        return not self.bitten and bool(self._bit(0x1100, pin))

    def low(self, pin: int) -> bool:
        """Whether the board pulls this pin down, which switches on what hangs on it."""
        return self.driven(pin) and not self._bit(0x1000, pin) ^ self._bit(0x1400, pin)

    @property
    def analog(self) -> float:
        """Share of the time that the PWM pin is low."""
        if not self.driven(PWM) or not self._bit(0x1200, PWM):
            return 0.0
        high = (self._w(0x4100) & 0x7FFFFFFF) / 0x0FFF0000 if self._w(0x4500) & 1 else 0.0
        return high if self._bit(0x1400, PWM) else 1.0 - high

    # ---- time
    def run(self, now: float, counts: float, speed: float, real: float | None = None) -> None:
        """`counts` of the encoder at this moment and its counts per second. `real`: the clock of the watchdog, if another."""
        dt, self.now = now - self.now if self.now else 0.0, now
        self._real = now if real is None else real
        timer = self._w(0x0C00)
        if self._cookie and not timer >> 31 and self._real - self._cookie > (timer + 1) / CLOCK:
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

    def _stamp(self, t: float) -> int:
        return int(t * CLOCK / ((self._w(0x3200) & 0xFFFF) + 2)) & 0xFFFF

    # ---- registers of the board, 32 bit
    def read(self, at: int) -> int:
        if 0x1000 <= at < 0x100C:
            k, value = (at - 0x1000) // 4, 0
            for b in range(WIDTH):
                pin = k * WIDTH + b
                value |= (not self.low(pin) if self.driven(pin) else self.inputs >> pin & 1) << b
            return value
        if 0x2100 <= at < 0x2100 + 4 * STEPS:
            return int(self.steps[(at - 0x2100) // 4] * 65536) & 0xFFFFFFFF
        if at == 0x3000:
            n = int(self.counts // 1)
            edge = self.now
            if self._speed:
                edge -= ((self.counts - n) if self._speed > 0 else (n + 1 - self.counts)) / abs(self._speed)
            return self._stamp(edge) << 16 | (n - self._zero) & 0xFFFF
        if at == 0x3004:
            return self._stamp(self.now) << 16 | self.wheel & 0xFFFF
        if at == 0x3100:
            return self._latched << 16 | self._control & 0xFFFF
        if at == 0x3300:
            return self._stamp(self.now)
        if at == 0x0D00:
            return int(self.bitten)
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
            self._cookie = self._real or time.monotonic()
        elif at == 0x0D00:
            self.bitten = False

    # ---- SPI
    def message(self, d: bytes) -> bytes:
        """32 bit words, high byte first: address, A (read) or B (write), step, number of words; then that many words."""
        q = struct.unpack(f">{len(d) // 4}I", d)
        self.packets += 1
        out, i = [0] * len(q), 0
        while i < len(q):
            head, i = q[i], i + 1
            at, command, step, n = head >> 16, head >> 12 & 15, 4 * (head >> 11 & 1), head >> 4 & 127
            if command not in (10, 11):
                break  # the board waits for the next chip select
            for _ in range(min(n, len(q) - i)):
                if command == 10:
                    out[i] = self.read(at) & 0xFFFFFFFF
                else:
                    self.write(at, q[i])
                i, at = i + 1, at + step & 0xFFFF
        return struct.pack(f">{len(out)}I", *out)

    @staticmethod
    def body(d: bytes) -> bytes:
        """What spidev_bench.c sends: the length and the bytes of each transfer of one message."""
        i, body = 0, bytearray()
        while i + 4 <= len(d):
            n = struct.unpack_from("<I", d, i)[0]
            body += d[i + 4 : i + 4 + n]
            i += 4 + n
        return bytes(body)

    @staticmethod
    def begins_cycle(d: bytes) -> bool:
        """Whether this message reads the step counters, which LinuxCNC's driver does once in every servo cycle."""
        i = 0
        while i + 4 <= len(d):
            head = struct.unpack_from(">I", d, i)[0]
            command, n = head >> 12 & 15, head >> 4 & 127
            if command not in (10, 11):
                break
            if command == 10 and head >> 16 == 0x2100:
                return True
            i += 4 + 4 * n
        return False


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
    board, bus = Board(int(counts_per_rev)), Bus((*axes.values(), spindle, turret))
    line, far = pty.openpty()  # LinuxCNC's side opens it by the name [BUS]PORT
    tty.setraw(far)
    port = ini.find("BUS", "PORT")
    if os.path.islink(port):
        os.unlink(port)
    os.symlink(os.ttyname(far), port)
    os.chmod(os.ttyname(far), 0o666)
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
    sock.bind(("127.0.0.1", PORT))
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    pushed = {"x": 0.0, "z": 0.0}
    clock, cycles, seen = Time(num("EMCMOT", "SERVO_PERIOD") / 1e9, 1.25 * num("BOARD", "WATCHDOG_NS") / 1e9, time.monotonic()), 0, 0.0

    def world(dt: float) -> None:
        """Everything behind the terminals, `dt` later."""
        stop.weld1, stop.weld2, stop.stop2_stuck = h["weld-1"], h["weld-2"], h["stop-2-stuck"]
        stop.step(h["latch"], h["magnet"], h["stop"], board.low(CONTACTORS))
        for name, d in axes.items():
            d.silent, d.battery = h[f"{name}-silent"], not h[f"{name}-battery-empty"]
            push = h[f"{name}-push"]
            d.turns += d.sign * (push - pushed[name]) / lead
            pushed[name] = push
            d.step(dt, stop.mains, board.low(AXES_ON), board.steps[d.channel])
            h[name] = d.sign * d.turns * lead - d.zero
        spindle.silent, spindle.tripped, spindle.torque = h["spindle-silent"], h["spindle-trip"], h["spindle-torque"]
        spindle.step(dt, stop.mains, board.low(SPINDLE_ON), 5.0 * board.analog, board.low(BACKWARDS))
        turret.station_no, turret.seated = h["station"], h["seated"]
        ready = stop.mains and all(d.alive and not d.fault for d in axes.values()) and not spindle.tripped
        board.wheel = 4 * h["wheel"]  # four counts per click
        # the interface board pulls a pin down while its input is on
        level = {"probe": h["probe"], "wheel-on-x": h["wheel-on-x"], "wheel-on-z": h["wheel-on-z"], "latch": h["latch"], "magnet": h["magnet"],
                 "after-stop": h["latch"] and not h["stop"], "released": stop.released, "spindle-still": spindle.still, "no-alarm": ready}
        board.inputs = (1 << PINS) - 1 - sum(1 << pin for n, pin in INPUTS.items() if level[n])
        h["mains"], h["k1"], h["k2"], h["coil"], h["coolant"] = stop.mains, stop.k1, stop.k2, board.low(LATCH), board.low(COOLANT)
        h["rpm"], h["revs"], h["volts"] = spindle.rpm / spindle.belt, spindle.revs, 5.0 * board.analog
        h["turret-motor"] = board.steps[2] / turret_steps
        h["packets"], h["frames"] = board.packets & 0xFFFFFFFF, bus.frames & 0xFFFFFFFF

    world(0.0)
    h.ready()
    try:
        while True:
            some, _, _ = select.select((sock, line), (), (), 0.001)
            d, sender = sock.recvfrom(65000) if sock in some else (b"", None)
            now = time.monotonic()
            if line in some:
                bus.take(now, os.read(line, 256))
            if reply := bus.give(now):
                os.write(line, reply)
            d = board.body(d)
            cycles += board.begins_cycle(d)
            passed = clock.look(now, cycles)
            rps = spindle.rpm / spindle.belt / 60.0
            board.run(clock.now, (spindle.revs + rps * passed) * counts_per_rev, rps * counts_per_rev, now)
            if d and (reply := board.message(d)):
                sock.sendto(reply, sender)
            if passed or now - seen >= 0.001:  # inputs change without LinuxCNC too
                seen = now
                world(passed)
    except KeyboardInterrupt:
        os.unlink(port)
        return 0


if __name__ == "__main__":
    sys.exit(main())
