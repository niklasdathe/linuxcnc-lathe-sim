#!/usr/bin/env python3
"""Simulated wiring behind the interface board on the Intui lathe: servo drives, contactors, spindle.

Original code (proprietary, see LICENSE). Behaviour from StepperOnline's A6-RS manual (V1.x, files.omc-stepperonline.com):
Modbus registers (chapter 9: address = group << 8 | offset, low word first with C0A.06 = 0), signals of chapter 3, and the
position U40.18 of the 17 bit encoder, which a battery keeps through a loss of power. Circuit: IntuiLATHE
`mechanics/docs/safety.md`. `mesa_7c81_sim.py` is the board in front of it.
"""

from __future__ import annotations

import math
import struct

ENCODER = 131072  # counts per turn, 17 bit
BOOT_S = 5.0  # the encoder answers this long after the drive has power (manual, absolute position mode)
STILL_RPM = 10.0  # FunOUT.12 zero speed, C03.2E, at the motor


def crc16(data: bytes) -> bytes:
    """Modbus over serial line V1.02, 6.2.2."""
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = c >> 1 ^ 0xA001 if c & 1 else c >> 1
    return struct.pack("<H", c)


def words(value: int, n: int = 1) -> list[int]:
    """An integer as n registers, low word first."""
    return [value >> 16 * k & 0xFFFF for k in range(n)]


class Slave:
    """A Modbus RTU station that only answers reads (0x03); `registers()` gives address -> word."""

    def __init__(self, station: int):
        self.station, self.silent = station, False

    @property
    def alive(self) -> bool:
        return not self.silent

    def registers(self) -> dict[int, int]:
        raise NotImplementedError

    def answer(self, frame: bytes) -> bytes | None:
        if len(frame) < 4 or frame[0] != self.station or not self.alive or crc16(frame[:-2]) != frame[-2:]:
            return None
        head, reg = frame[:2], self.registers()
        if frame[1] != 3 or len(frame) != 8:
            body = bytes([frame[0], frame[1] | 0x80, 1])
        else:
            start, n = struct.unpack(">HH", frame[2:6])
            if all(a in reg for a in range(start, start + n)):
                body = head + bytes([2 * n]) + b"".join(struct.pack(">H", reg[a]) for a in range(start, start + n))
            else:
                body = bytes([frame[0], frame[1] | 0x80, 2])
        return body + crc16(body)


class AxisDrive(Slave):
    """Position mode: follows its pulses while it has power and S-ON. `turns` is the shaft, whoever turns it."""

    def __init__(self, station: int, pulses_per_turn: float, turns: float):
        super().__init__(station)
        self.per_pulse, self.turns, self.battery = 1.0 / pulses_per_turn, turns, True
        self.powered, self._since, self._pulses = False, 0.0, None
        self.lost_turns = 0.0  # what an empty battery has lost
        self.fault = False  # Er20.9, encoder multi-turn error: alarm until somebody resets the encoder (F31.10)

    @property
    def alive(self) -> bool:
        return self.powered and not self.silent and self._since >= BOOT_S

    def step(self, dt: float, mains: bool, on: bool, pulses: float) -> None:
        if not mains and not self.battery:
            self.lost_turns, self.fault = math.floor(self.turns), True  # only the angle within the turn is left
        self._since = self._since + dt if mains else 0.0
        self.powered = mains
        if self._pulses is not None and self.alive and on and not self.fault:
            self.turns += (pulses - self._pulses) * self.per_pulse
        self._pulses = pulses

    def registers(self) -> dict[int, int]:
        low, high = words(round((self.turns - self.lost_turns) * ENCODER), 2)
        return {0x4018: low, 0x4019: high}


class SpindleDrive(Slave):
    """Speed mode: AI1 sets the speed, a DI the direction. Its control supply stays on when the contactors are open."""

    def __init__(self, station: int, rpm_at_10v: float, belt: float, ramp: float = 9000.0, coast: float = 400.0):
        super().__init__(station)
        self.rpm_at_10v, self.belt, self.ramp, self.coast = rpm_at_10v, belt, ramp, coast  # rpm per s at the motor
        self.rpm = 0.0  # motor
        self.torque = 0.0  # share of the rated torque, set by the bench
        self.revs = 0.0  # spindle
        self.tripped = False

    def step(self, dt: float, mains: bool, on: bool, volts: float, reverse: bool) -> None:
        drives = mains and on and not self.tripped
        goal = volts / 10.0 * self.rpm_at_10v * (-1 if reverse else 1) if drives else 0.0
        most = (self.ramp if drives else self.coast) * dt
        old = self.rpm
        self.rpm += max(-most, min(most, goal - self.rpm))
        self.revs += (old + self.rpm) / 2 / 60.0 * dt / self.belt

    @property
    def still(self) -> bool:
        return self.alive and abs(self.rpm) < STILL_RPM

    def registers(self) -> dict[int, int]:
        return {0x4001: round(self.rpm) & 0xFFFF, 0x4002: 0, 0x4003: round(1000 * self.torque) & 0xFFFF}


class TurretBoard(Slave):
    """Sensor board of the turret. Register 0: station (0 = between two), register 1: bit 0 = seated. Our own proposal, the
    board is not designed yet (IntuiLATHE)."""

    station_no, seated = 1, True

    def registers(self) -> dict[int, int]:
        return {0: self.station_no, 1: int(self.seated)}


class StopCircuit:
    """Two channels, each with its own contacts and its own contactor; the board's output closes the common return."""

    def __init__(self):
        self.k1 = self.k2 = False
        self.weld1 = self.weld2 = False  # contacts welded together: the contactor never opens again
        self.mirror_bridged = False  # the wire of the mirror contacts is shorted: always says "open"
        self.stop2_stuck = False  # the stop button's second contact does not open

    def step(self, latch: bool, magnet: bool, stop: bool, ret: bool) -> None:
        self.k1 = latch and not stop and ret or (self.k1 and self.weld1)
        self.k2 = magnet and (not stop or self.stop2_stuck) and ret or (self.k2 and self.weld2)

    @property
    def mains(self) -> bool:
        return self.k1 and self.k2

    @property
    def released(self) -> bool:
        """Mirror contacts of both in series."""
        return self.mirror_bridged or not self.k1 and not self.k2
