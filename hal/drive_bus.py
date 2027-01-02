#!/usr/bin/env python3
"""RS485 bus of the real Intui lathe (HAL component `bus`): Modbus RTU through a USB adapter on the Raspberry Pi.

Original code (proprietary, see LICENSE). Sources: Modbus over serial line V1.02, Modbus application protocol V1.1b3, 6.3 (read
registers), and StepperOnline's A6-RS manual, chapter 9: 115200 baud, no parity, one stop bit and low word first as delivered
(C0A.01 = 7, C0A.02 = 0, C0A.06 = 0), address = group << 8 | offset.

Nothing here has to be on time: X and Z move by pulses, the positions are read while they stand. The axis drives are asked only
while `talk` is on, because they have no power behind open contactors.
"""

from __future__ import annotations

import os
import select
import struct
import sys
import termios
import time

from a6_drive_sim import crc16

BAUD = 115200
# name -> station, first register, how struct reads the registers after their bytes are put in low word order
DEVICES = {
    "x": (1, 0x4018, "<i"),  # U40.18 position of the absolute encoder, 32 bit
    "z": (2, 0x4018, "<i"),
    "spindle": (3, 0x4001, "<hhh"),  # U40.01 speed in rpm, U40.02, U40.03 torque in 0.1 % of the rated torque
    "turret": (4, 0x0000, "<hh"),  # its sensor board, our own proposal: station, bit 0 of the next one = seated
}
AXES = ("x", "z")


def request(station: int, start: int, n: int) -> bytes:
    d = struct.pack(">BBHH", station, 3, start, n)
    return d + crc16(d)


def values(frame: bytes, station: int, layout: str) -> tuple | None:
    """The registers of an answer, or None if it is broken, from somebody else or an exception."""
    size = struct.calcsize(layout)
    if len(frame) != 5 + size or frame[:3] != bytes((station, 3, size)) or crc16(frame[:-2]) != frame[-2:]:
        return None
    return struct.unpack(layout, struct.pack(f"<{size // 2}H", *struct.unpack(f">{size // 2}H", frame[3:-2])))


def find(got: bytes, station: int, layout: str) -> tuple | None:
    """The answer of `station` among what came in. A late answer to an earlier request may stand before it: an answer from
    another station does not end the waiting (Modbus over serial line V1.02, 2.4.1). Taken for the answer, it would be a miss,
    and so would every following one, each asked while the one before is still on its way."""
    size = 5 + struct.calcsize(layout)
    return next((v for k in range(len(got) - size + 1) if (v := values(got[k : k + size], station, layout)) is not None), None)


class Bus:
    """`ask` reads one device. A device is lost when three answers in a row were missing or wrong."""

    def __init__(self, port: str, timeout: float = 0.03):
        self.port, self.timeout, self.fd = port, timeout, None
        self.misses = dict.fromkeys(DEVICES, 3)

    def open(self) -> bool:
        if self.fd is None:
            try:
                self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                raw = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0, termios.B115200, termios.B115200, [b"\0"] * 32]
                termios.tcsetattr(self.fd, termios.TCSANOW, raw)
            except (OSError, termios.error):
                self.close()
        return self.fd is not None

    def close(self) -> None:
        if self.fd is not None:
            os.close(self.fd)
        self.fd = None

    def ask(self, name: str) -> tuple | None:
        station, start, layout = DEVICES[name]
        size, got, v = struct.calcsize(layout), b"", None
        if self.open():
            try:
                termios.tcflush(self.fd, termios.TCIFLUSH)
                os.write(self.fd, request(station, start, size // 2))
                end = time.monotonic() + self.timeout
                while v is None and select.select((self.fd,), (), (), max(0.0, end - time.monotonic()))[0]:
                    got += os.read(self.fd, 64)
                    v = find(got, station, layout)
            except (OSError, termios.error):  # the adapter was pulled out
                self.close()
        self.misses[name] = 0 if v is not None else min(self.misses[name] + 1, 3)
        return v

    def answers(self, name: str) -> bool:
        return self.misses[name] < 3


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    bus = Bus(linuxcnc.ini(os.environ["INI_FILE_NAME"]).find("BUS", "PORT"))
    h = hal.component("bus")
    h.newpin("talk", hal.HAL_BIT, hal.HAL_IN)
    for name in DEVICES:
        h.newpin(f"{name}-answers", hal.HAL_BIT, hal.HAL_OUT)
    for name in ("x-counts", "z-counts", "spindle-rpm", "spindle-torque", "turret-station"):
        h.newpin(name, hal.HAL_S32, hal.HAL_OUT)
    h.newpin("turret-seated", hal.HAL_BIT, hal.HAL_OUT)
    h.ready()
    talked = False
    try:
        while True:
            start, talk = time.monotonic(), h["talk"]
            if talk and not talked:  # what they said before the power went is worth nothing
                for a in AXES:
                    bus.misses[a] = 3
            talked = talk
            for name in DEVICES:
                if name in AXES and not talk:
                    h[f"{name}-answers"] = False
                    continue
                v = bus.ask(name)
                if v is not None:
                    if name in AXES:
                        h[f"{name}-counts"] = v[0]
                    elif name == "spindle":
                        h["spindle-rpm"], h["spindle-torque"] = v[0], v[2]
                    else:
                        h["turret-station"], h["turret-seated"] = v[0], bool(v[1] & 1)
                h[f"{name}-answers"] = bus.answers(name)
            if not bus.answers("turret"):
                h["turret-station"], h["turret-seated"] = 0, False
            time.sleep(max(0.001, 0.01 - (time.monotonic() - start)))
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
