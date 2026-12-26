#!/usr/bin/env python3
"""Load on the Intui lathe's spindle motor, estimated from the cut (HAL component `spindle-load`).

Original code (proprietary, see LICENSE). LinuxCNC knows no cutting forces, so the component
keeps a turned profile of the stock, takes away what the tool passes over and works out the
torque of the cut:

    Fc = kc1.1 * A * h^-mc    A chip section, h chip thickness = feed per turn (edge near 90 deg)
    M  = Fc * r

Reference: O. Kienzle, VDI-Z 94 (1952).

The motor then does what a servo drive does: up to its rated torque it holds the speed for ever,
above it an overload counter runs until the drive trips, above its peak torque the speed drops.

Not estimated (load 0): threads (G33, G76), drills, and tools without orientation Q1 to Q4 in the
tool table. Coordinates are those of the program: X 0 is the spindle axis, Z 0 the front face.
`SpindleLoad` holds the model without LinuxCNC.
"""

from __future__ import annotations

import math
import os
import sys
import time
from dataclasses import dataclass, fields

JOG, RAPID, FEED, ARC = 0, 1, 2, 3  # motion.motion-type; 0 also stands for no motion
CELL = 0.1  # mm, length of one cell of the stock profile
MIN_CHIP = 0.01  # mm; Kienzle's law is not used below this thickness
STEEL = 7.85e-6  # kg/mm^3


@dataclass
class DriveConfig:
    """[SPINDLE_LOAD] of machine.inc: motor and drive at the spindle, and the cut."""

    rated_nm: float
    base_rpm: float  # constant power above
    peak_ratio: float  # peak / rated torque
    overload_s: float  # seconds at peak torque until the drive trips
    inertia: float  # kg m^2 without the stock
    edge_mm: float  # longest edge in the cut
    kc11: float  # N/mm^2
    mc: float

    @classmethod
    def from_ini(cls, find) -> "DriveConfig":
        values = {}
        for f in fields(cls):
            raw = find("SPINDLE_LOAD", f.name.upper())
            if raw is None:
                raise SystemExit(f"spindle-load: [SPINDLE_LOAD]{f.name.upper()} is missing in the ini")
            values[f.name] = float(raw)
        return cls(**values)

    def rated(self, rpm: float) -> float:
        """Continuous torque at a speed, Nm."""
        return self.rated_nm * min(1.0, self.base_rpm / max(abs(rpm), 1.0))


class SpindleLoad:
    def __init__(self, cfg: DriveConfig):
        self.cfg = cfg
        self.outer: list[float] = []  # radius per cell, cell 0 at the front, going towards the chuck
        self.inner: list[float] = []
        self.front = 0.0
        self.inertia = cfg.inertia
        self.torque = self.percent = self.peak_percent = 0.0
        self.slip = 0.0  # rpm lost against the commanded speed
        self.overload = 0.0  # 1 = the drive trips
        self.tripped = self.stalled = False
        self._at: tuple[float, float] | None = None

    def new_stock(self, diameter: float, length: float, front: float) -> None:
        n = max(0, round(length / CELL)) if diameter > 0.0 else 0
        self.outer, self.inner, self.front = [diameter / 2.0] * n, [0.0] * n, front
        r = diameter / 2.0
        self.inertia = self.cfg.inertia + (0.5 * STEEL * math.pi * r**4 * length * 1e-6 if n else 0.0)
        self._at = None

    def reset_drive(self) -> None:
        self.tripped = self.stalled = False
        self.overload = self.slip = 0.0

    # ---- the cut
    def _cells(self, z0: float, z1: float) -> range:
        """Cells whose middle lies in z0 .. z1."""
        n = len(self.outer)
        lo = math.ceil((self.front - z1) / CELL - 0.5 - 1e-9)
        hi = math.floor((self.front - z0) / CELL - 0.5 + 1e-9)
        return range(max(0, lo), min(n, hi + 1))

    def _pass(self, r: float, z: float, vx: float, vz: float, q: int, width: float) -> tuple[float, float]:
        """Chip section per second (mm^2/s) and its mean radius with the tip at (z, r); removes the material."""
        inside, left = q in (3, 4), q in (1, 4)
        cells = self._cells(z - width, z) if left else self._cells(z, z + width)
        rate = moment = 0.0
        # feeding along Z: the material above (outside) or below (inside) the tip, one cell ahead
        if (vz > 0.0) if left else (vz < 0.0):
            for k in self._cells(z, z + CELL) if left else self._cells(z - CELL, z):
                a, b = (self.inner[k], min(r, self.outer[k])) if inside else (max(r, self.inner[k]), self.outer[k])
                w = min(b - a, width)  # a blade fed along Z (face grooving) cuts over its own width
                if w > 1e-6:
                    rate = w * abs(vz)
                    moment = rate * (b - w / 2.0 if inside else a + w / 2.0)
                break
        # feeding along X: the length of material under the edge
        if (vx > 0.0) if inside else (vx < 0.0):
            if inside:
                n = sum(self.inner[k] < r - 1e-6 and self.outer[k] > r for k in cells)
            else:
                n = sum(self.outer[k] > r + 1e-6 and self.inner[k] < r for k in cells)
            rate += n * CELL * abs(vx)
            moment += n * CELL * abs(vx) * r
        for k in cells:
            if inside:
                self.inner[k] = min(self.outer[k], max(self.inner[k], r))
            else:
                self.outer[k] = min(self.outer[k], max(r, self.inner[k]))
        return rate, (moment / rate if rate else 0.0)

    def step(self, dt: float, x: float, z: float, vx: float, vz: float, rpm: float, motion: int, q: int,
             width: float | None = None, threading: bool = False) -> None:
        """One cycle. x radius and z in mm, vx and vz in mm/s, rpm without the slip."""
        c, turning = self.cfg, max(abs(rpm) - self.slip, 0.0)
        torque = 0.0
        last, self._at = self._at, (x, z)
        if self.outer and last and not threading and q in (1, 2, 3, 4) and motion in (JOG, RAPID, FEED, ARC):
            dx, dz = x - last[0], z - last[1]
            n = max(1, math.ceil(math.hypot(dx, dz) / CELL))
            rate = moment = 0.0
            for i in range(1, n + 1):
                a, r = self._pass(max(last[0] + dx * i / n, 0.0), last[1] + dz * i / n, vx, vz, q,
                                  min(width or c.edge_mm, c.edge_mm))
                rate, moment = rate + a / n, moment + a * r / n
            if rate > 0.0:
                per_s = max(turning, 1.0) / 60.0
                h = max(math.hypot(vx, vz) / per_s, MIN_CHIP)
                torque = c.kc11 * h**-c.mc * moment / per_s * 1e-3
        self._drive(dt, torque, turning, abs(rpm))

    # ---- motor and drive
    def _drive(self, dt: float, torque: float, turning: float, commanded: float) -> None:
        c = self.cfg
        rated = c.rated(turning)
        ratio = torque / rated
        self.torque, self.percent = torque, 100.0 * ratio
        self.peak_percent = max(self.peak_percent, self.percent)
        # above the peak torque the speed drops, below it the drive catches up again
        rpm_s = (torque - c.peak_ratio * rated) / self.inertia * 30.0 / math.pi
        self.slip = min(max(self.slip + rpm_s * dt, 0.0), commanded)
        # heat of the winding goes with the square of the torque; 1 = overload_s at peak torque
        carried = min(ratio, c.peak_ratio)
        self.overload += (carried**2 - 1.0) / (c.peak_ratio**2 - 1.0) * dt / c.overload_s
        self.overload = min(max(self.overload, 0.0), 1.0)
        self.stalled = commanded > 1.0 and self.slip >= commanded and torque > 0.0
        if self.overload >= 1.0 - 1e-9 or self.stalled:
            self.tripped = True


def groove_tools(text: str | None) -> dict[int, float]:
    """`7:3.0 12:2.0` -> tool number: width of the blade in mm."""
    return {int(t): float(w) for t, w in (item.split(":") for item in (text or "").split())}


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
    load = SpindleLoad(DriveConfig.from_ini(ini.find))
    blades = groove_tools(ini.find("SPINDLE_LOAD", "GROOVE_TOOLS"))
    h = hal.component("spindle-load")
    for name in ("x", "z", "vx", "vz", "tool-x", "tool-z", "rpm", "stock-diameter", "stock-length", "stock-front"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("motion-type", "tool"):
        h.newpin(name, hal.HAL_S32, hal.HAL_IN)
    for name in ("on", "threading", "new-stock", "reset"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    for name in ("torque", "rated", "percent", "peak-percent", "overload", "slip", "slip-rpm"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    for name in ("overloaded", "fault", "thread-done"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for key in ("diameter", "length", "front"):
        h[f"stock-{key}"] = float(ini.find("STOCK", key.upper()) or 0.0)
    h.ready()

    stat = command = None
    offset, q = (0.0, 0.0), 0
    stock, was_new, was_running, pass_ran = None, False, False, False
    last, next_poll, off_since = time.monotonic(), 0.0, None
    try:
        while True:
            time.sleep(0.004)
            now = time.monotonic()
            dt, last = now - last, now
            start = False
            if now >= next_poll:
                next_poll = now + 0.02
                try:
                    stat = stat or linuxcnc.stat()
                    stat.poll()
                    offset = (stat.g5x_offset[0], stat.g5x_offset[2])
                    q = stat.tool_table[0].orientation
                    running = stat.task_mode == linuxcnc.MODE_AUTO and stat.interp_state != linuxcnc.INTERP_IDLE
                    start, was_running = running and not was_running, running
                except linuxcnc.error:
                    stat = None  # task is not up yet
            # new stock: other size, button, or a program starts
            size = (h["stock-diameter"], h["stock-length"], h["stock-front"])
            pressed = h["new-stock"]
            if size != stock or (pressed and not was_new) or start:
                stock = size
                load.new_stock(*size)
                load.peak_percent = 0.0
            was_new = pressed

            # a thread pass is over at the first rapid after its feed (the latch can be set during the rapid before it)
            threading = h["threading"]
            rpm, motion, vx, vz = h["rpm"], h["motion-type"], h["vx"], h["vz"]
            load.step(dt, h["x"] - offset[0] - h["tool-x"], h["z"] - offset[1] - h["tool-z"], vx, vz,
                      rpm, motion, q, blades.get(h["tool"]), threading)
            pass_ran = threading and (pass_ran or motion == FEED)
            h["thread-done"] = pass_ran and motion == RAPID

            # the drive's alarm is reset by the button, or once the machine has been off for a second
            off_since = None if h["on"] else (off_since or now)
            if h["reset"] or (load.tripped and off_since and now - off_since > 1.0):
                load.reset_drive()
            if load.tripped and not h["fault"]:
                command = command or linuxcnc.command()
                need = ("The cut stopped the spindle" if load.stalled else f"The cut needs {load.torque:.1f} Nm")
                command.error_msg(f"Spindle drive: overload. {need}, the motor holds "
                                  f"{load.cfg.rated(abs(rpm) - load.slip):.1f} Nm. Take a smaller depth or feed.")
            h["torque"], h["percent"], h["peak-percent"] = load.torque, load.percent, load.peak_percent
            h["rated"] = load.cfg.rated(abs(rpm) - load.slip)
            h["overload"], h["overloaded"] = 100.0 * load.overload, load.percent > 100.0
            h["slip"] = load.slip
            h["slip-rpm"] = math.copysign(load.slip, rpm)
            h["fault"] = load.tripped
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
