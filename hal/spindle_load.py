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

The tip is a sharp corner, and both edges lie as the tool table gives them: I the edge that leads along
Z and J the one that trails, counted from Z+ (LinuxCNC's "Lathe User Information"). A 93 degree tool
with a 55 degree insert has I 87 and J 32, a blade I 90 and J 0.

Not estimated (load 0): threads (G33, G76), drills, and tools without orientation Q1 to Q4 or
without the angles I and J. A drill (Q0) with its diameter D leaves its hole. Coordinates are
those of the program: X 0 is the spindle axis, Z 0 the front face.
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
DRILL_POINT = 118.0  # degrees, DIN 1897 drill
ON_AXIS = 0.05  # mm, radius up to which a drill stands on the spindle axis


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


@dataclass(frozen=True)
class Tool:
    """The tool in the cut, as the tool table and the list of blades give it."""

    q: int  # orientation of the tip
    front: float  # I, degrees from Z+: the edge that leads along Z
    back: float  # J, degrees from Z+: the edge that trails along Z
    edge_mm: float  # longest edge in the cut; for a blade its width
    drill_mm: float = 0.0  # diameter of a drill (Q0)

    @property
    def cuts(self) -> bool:
        return self.q in (1, 2, 3, 4) and self.front != self.back

    @property
    def slope(self) -> float:
        """Rise of the trailing edge along X for each mm behind the tip."""
        return abs(math.tan(math.radians(self.back)))

    @property
    def reach(self) -> float:
        """Length of the trailing edge along Z."""
        return self.edge_mm * abs(math.cos(math.radians(self.back)))

    @property
    def lag(self) -> float:
        """How far the leading edge falls back along Z for each mm above the tip; 0 when it leans forwards."""
        away = -1.0 if self.q in (1, 4) else 1.0
        angle = math.radians(self.front)
        return max(0.0, round(away * math.cos(angle) / max(abs(math.sin(angle)), 1e-9), 9))

    @property
    def height(self) -> float:
        """Length of the leading edge along X."""
        return self.edge_mm * abs(math.sin(math.radians(self.front)))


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
        self._in_thread = False
        self._before: dict[int, float] = {}  # radius of the cells under the edge when the tip came to them

    def new_stock(self, diameter: float, length: float, front: float) -> None:
        n = max(0, round(length / CELL)) if diameter > 0.0 else 0
        self.outer, self.inner, self.front = [diameter / 2.0] * n, [0.0] * n, front
        r = diameter / 2.0
        self.inertia = self.cfg.inertia + (0.5 * STEEL * math.pi * r**4 * length * 1e-6 if n else 0.0)
        self._at, self._before, self._in_thread = None, {}, False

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

    def _middle(self, k: int) -> float:
        return self.front - (k + 0.5) * CELL

    def _drill(self, z: float, radius: float) -> None:
        """Takes the hole of a drill with its point at z out of the bar."""
        for k in self._cells(z, self.front):
            hole = min(radius, (self._middle(k) - z) * math.tan(math.radians(DRILL_POINT / 2.0)))
            self.inner[k] = min(self.outer[k], max(self.inner[k], hole))

    def _pass(self, r: float, z: float, vx: float, vz: float, tool: Tool) -> tuple[float, float]:
        """Chip section per second (mm^2/s) and its mean radius with the tip at (z, r); removes the material."""
        inside, left = tool.q in (3, 4), tool.q in (1, 4)
        metal, other = (self.inner, self.outer) if inside else (self.outer, self.inner)
        away = -1.0 if left else 1.0  # along Z, away from the feed
        out = -1.0 if inside else 1.0  # along X, into the material
        cells = self._cells(z - tool.reach, z) if left else self._cells(z, z + tool.reach)
        behind = {k: abs(self._middle(k) - z) for k in cells}
        edge = {k: r + out * tool.slope * s for k, s in behind.items()}
        if vz * away < 0.0:  # the tip itself has just passed the middle of a cell that is new under the edge
            edge.update({k: r for k, s in behind.items() if s <= CELL and k not in self._before})
        rate = moment = 0.0
        # The first moves after a thread take the tool out of its groove, which the profile does not show.
        if self._in_thread:
            self._in_thread = any(out * (metal[k] - e) > 1e-6 for k, e in edge.items())
            return 0.0, 0.0

        # The edge that leads along Z: at a height h over the tip it runs h * lag behind it, so it is still in what
        # stood in a cell when the tip came to it (`_before`).
        forward = -away * vz + out * vx * tool.lag
        if forward > 1e-9:
            near = self._cells(z, z + 2.0 * CELL)[::-1] if left else self._cells(z - 2.0 * CELL, z)
            ahead = next((k for k in near if k not in behind), None)
            offsets = behind if tool.lag > 0.0 else {}
            if ahead is not None:
                offsets = {**offsets, ahead: -abs(self._middle(ahead) - z)}
            for k, s in offsets.items():
                low, high = 0.0, tool.height
                if tool.lag > 0.0:
                    low, high = max(low, (s - CELL / 2.0) / tool.lag), min(high, (s + CELL / 2.0) / tool.lag)
                low = max(low, out * (other[k] - r))
                high = min(high, out * (self._before.get(k, metal[k]) - r))
                if high - low > 1e-6:
                    rate += (high - low) * forward
                    moment += (high - low) * forward * (r + out * (low + high) / 2.0)

        # The edge that trails along Z goes into the material: its speed along X, less what its slope gives way.
        into = -out * vx + away * vz * tool.slope
        if into > 1e-9:
            cut = [e for k, e in edge.items() if out * (metal[k] - e) > 1e-6 and out * (other[k] - e) < 0.0]
            rate += len(cut) * CELL * into
            moment += sum(cut) * CELL * into

        before = {}
        for k, e in edge.items():
            old = metal[k]
            plunged = forward <= 1e-9 and out * (old - e) > 1e-6  # the tip itself took what stood here
            before[k] = old if plunged or k not in self._before else self._before[k]
            if inside:
                self.inner[k] = min(self.outer[k], max(old, e))
            else:
                self.outer[k] = min(old, max(e, self.inner[k]))
        self._before = before
        return rate, (moment / rate if rate else 0.0)

    def step(self, dt: float, x: float, z: float, vx: float, vz: float, rpm: float, motion: int, tool: Tool,
             threading: bool = False) -> None:
        """One cycle. x radius and z in mm, vx and vz in mm/s, rpm without the slip."""
        c, turning = self.cfg, max(abs(rpm) - self.slip, 0.0)
        torque = 0.0
        last, self._at = self._at, (x, z)
        self._in_thread |= threading
        if tool.drill_mm > 0.0 and abs(x) < ON_AXIS:
            self._drill(z, tool.drill_mm / 2.0)
        if self.outer and last and not threading and tool.cuts and motion in (JOG, RAPID, FEED, ARC):
            dx, dz = x - last[0], z - last[1]
            n = max(1, math.ceil(math.hypot(dx, dz) / CELL))
            rate = moment = 0.0
            for i in range(1, n + 1):
                a, r = self._pass(max(last[0] + dx * i / n, 0.0), last[1] + dz * i / n, vx, vz, tool)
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
    offset, tool = (0.0, 0.0), Tool(0, 0.0, 0.0, 0.0)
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
                    row = stat.tool_table[0]
                    edge = min(blades.get(row.id, load.cfg.edge_mm), load.cfg.edge_mm)
                    drill = row.diameter if row.orientation == 0 else 0.0
                    tool = Tool(row.orientation, row.frontangle, row.backangle, edge, drill)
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
                      rpm, motion, tool, threading)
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
