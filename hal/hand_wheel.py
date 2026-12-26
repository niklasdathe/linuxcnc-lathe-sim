#!/usr/bin/env python3
"""Manual machining on the Intui lathe with its hand wheel (HAL component `wheel`).

Original code (proprietary, see LICENSE). A switch beside the wheel picks X, off or Z. The component stands between the wheel and
LinuxCNC's own wheel jogging: it passes on only as much way as is safe, so LinuxCNC is never told to go where it must not, and
nothing has to be stopped in time. Without the component nothing moves.

Safe mode (`safe`, on from the start) needs the bar: diameter and length in front of the jaws. It keeps the bar's turned shape
and refuses, before the tool gets there:

- the ends of the travel, the chuck with its jaws, the tailstock, and the tools beside the one at work running into any of them,
- touching the bar while the spindle stands or turns backwards, with the holder, or with a tool or a direction that cannot cut,
- a cut that is too deep, a spindle too fast for tool and bar, a bar that stands out too far,
- a cut that needs more torque than the motor holds, or would bend the bar.

In the cut the slide goes no faster than the feed allows; turning the wheel faster is dropped, so the slide stops with the wheel.
Backing out of the cut is always possible. While manual machining is on, programs, typed moves and jogs from the keyboard are held.

What programs, typed moves, keyboard jogs and the wheel without safe mode take off the bar is followed too. Where that cannot be
known, the bar has to be entered again: a tool that is not known or not measured near the bar, a tool that ran into the bar while
the spindle stood, a part cut off. The shape is kept in a file for the next start; it counts only after *Same bar* is pressed.

    Fc = kc1.1 * w * f * h^-mc    w width of the chip, f feed per turn, h chip thickness = f (edge near 90 deg)

Reference: O. Kienzle, VDI-Z 94 (1952). Bending: beam held at the jaws (closed form), with a centre also held at its end.

Not seen: a wrong diameter or length, a tool that was measured wrongly, another tool in the station than the table says, wear, how
firmly the chuck holds. X is the radius here. `HandWheel` holds the logic without LinuxCNC. Lengths in mm.
"""

from __future__ import annotations

import json
import math
import os
import signal
import sys
import time
from dataclasses import dataclass, field, fields
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tailstock import Tailstock  # noqa: E402

# wheel.state
(FREE, OFF, NOT_READY, BAR, TOOL, LIMIT, CHUCK, TAILSTOCK, NEIGHBOUR, SPINDLE, TOO_DEEP, TOO_FAST, HOLDER, CANNOT_CUT, SLENDER,
 LOAD, FEED, CENTRE, TOO_HEAVY) = range(19)

CELL = 0.1  # length of one cell of the bar's shape
SHANK_R = 12.0  # of a cylinder that holds an outside tool; its axis runs this far inside the circle of the tips
SKIN = 0.005  # mm that a tool may take off on its way back over a surface that it has turned
UNIT = 0.0001  # mm per count handed to LinuxCNC
DEEP_STATION = 1  # IntuiLATHE turret.yaml slot.deep
STILL_S = 0.2  # the slides stand once their place has not changed for this long
NEAR = 5.0  # mm over the bar within which a tool of unknown shape may have cut it
LAG = 5.0  # mm that LinuxCNC may be behind; at 40 mm/s and 500 mm/s^2 it is 1.6 (v^2 / 2a)


@dataclass(frozen=True)
class Material:
    """Cutting force and top speeds as in IntuiCAM (`intuicam-tooling`: ISCAR catalogue page 1112; its reference speeds for finishing;
    Hoffmann 113150 for drills of high-speed steel, unit there unverified), stiffness as in its `slenderness`."""

    kc11: float  # N/mm^2
    mc: float
    vc_carbide: float  # m/min
    vc_hss: float
    e: float  # N/mm^2
    strength: float  # yield, N/mm^2


MATERIALS = (
    Material(1725, 0.24, 224, 24, 210_000, 235),  # any steel: the force of 42CrMo4, the strength of S235
    Material(2150, 0.20, 200, 12, 200_000, 190),  # stainless, 1.4301
    Material(800, 0.25, 700, 80, 70_000, 250),  # aluminium, EN AW-6082
    Material(700, 0.27, 490, 56, 96_000, 250),  # brass, CuZn39Pb3
    Material(300, 0.20, 630, 72, 2_800, 65),  # plastic, POM-C
)


@dataclass
class WheelConfig:
    """[WHEEL] of machine.inc."""

    counts_per_click: float
    fast: float  # mm/s in the air
    chuck_d: float
    jaw_step: float  # that the jaws stand out over the surface of the bar
    jaw_reach: float  # radius that they reach at most
    largest: float  # diameter of that bar
    longest: float  # bar in front of the jaws
    clear_z: float  # in front of the jaws and of the tailstock
    clear_x: float
    bore_r: float  # circle of the turret's bores, from the index axis
    centre_out: float  # live centre in front of the quill, its diameter and that of its tip
    centre_d: float
    centre_tip: float
    depth: float  # of a cut along or across the bar
    depth_back: float  # away from the chuck
    depth_bore: float
    feed: float  # mm per turn: turning, boring; parting; drills per mm of their diameter
    feed_part: float
    feed_drill: float
    feed_least: float
    torque_share: float  # of what the motor holds for ever
    stress_share: float  # of the bar's yield strength
    bend: float  # mm
    offset_near: float  # mm that a tool's offset may differ from where its shape puts the tip; 0: not checked
    slender: float  # length over diameter without a centre
    load_limit: float  # percent, measured
    load_s: float

    @classmethod
    def from_ini(cls, find) -> "WheelConfig":
        values = {}
        for f in fields(cls):
            raw = find("WHEEL", f.name.upper())
            if raw is None:
                raise SystemExit(f"wheel: [WHEEL]{f.name.upper()} is missing in the ini")
            values[f.name] = float(raw)
        return cls(**values)


@dataclass(frozen=True)
class Piece:
    """Part of a tool beside the bar: over z0 .. z1 from the tip it fills lo .. hi, radii from the tip, each a line."""

    z0: float
    z1: float
    lo: tuple[float, float]  # at z0, z1
    hi: tuple[float, float]
    edge: bool  # may touch the bar

    def at(self, dz: float) -> tuple[float, float]:
        t = (dz - self.z0) / (self.z1 - self.z0)
        return self.lo[0] + t * (self.lo[1] - self.lo[0]), self.hi[0] + t * (self.hi[1] - self.hi[0])


OUT = (1e3, 1e3)


@dataclass
class Tool:
    """A tool as the safe mode sees it, from hal/intui_tools.json."""

    number: int
    kind: str
    station: int
    name: str
    pieces: list[Piece] = field(default_factory=list)
    d: float = 0.0
    depth: float = 1e3  # how far it goes into the bar
    inside: bool = False
    front: float | None = None  # tip in front of the tool plane, for tools in a bore of the turret
    beside: float = 0.0  # tip beside the axis of that bore

    @property
    def drills(self) -> bool:
        return self.kind in ("drill", "centre")

    @classmethod
    def read(cls, number: int, q: dict) -> "Tool":
        t = cls(number, q["kind"], q["station"], q["name"])
        t.front, t.beside = q.get("front"), q.get("f", 0.0)
        slope = lambda deg: math.tan(math.radians(deg))  # noqa: E731
        if t.kind == "turning":
            back, trail = q["back"], 180.0 - q["kapr"] - q["epsr"]
            t.pieces = _split(0.0, back, slope(trail), True)
            if q["kapr"] < 90.0:  # the edge that leads stands back too
                t.pieces += _split(0.0, -back, slope(q["kapr"]), True)
        elif t.kind == "parting":
            w, r = q["width"], q["reach"]
            t.pieces = [Piece(0.0, w, (0.0, 0.0), OUT, True), Piece(w, q["back"], (r, r), OUT, False)]
        elif t.kind == "threading":
            e = q["edge_x"]
            h = e * slope(60.0)
            t.pieces = [Piece(-e, 0.0, (h, 0.0), OUT, False), Piece(0.0, e, (0.0, h), OUT, False), Piece(e, q["back"], (h, h), OUT, False)]
        elif t.drills:
            t.d, t.depth = q["d"], q["depth"]
            t.pieces = [Piece(a, b, (-r, -r), (r, r), a == 0) for a, b, r in q["body"]]
        elif t.kind == "stop":  # the bar stop: a pin in a square shank, and no edge at all
            r, back, front = q["d"] / 2.0, q["front"] + 16.0, q["front"] + 16.0 - q["shank"]
            t.pieces = [Piece(0.0, front, (-r, -r), (r, r), False), Piece(front, back, (-r, -r), OUT, False)]
        else:
            t.inside = True
            r, f, out, collar = q["d"] / 2.0, q["f"], q["out"], q["collar"]
            t.depth, far = out - 1.0, -(f + r)
            edge = 6.0
            if t.kind == "boring":
                low = -edge * slope(180.0 - q["kapr"] - q["epsr"])
                t.pieces = [Piece(0.0, edge, (far, far), (0.0, low), True)]
            else:
                t.pieces = [Piece(0.0, edge, (far, far), (0.0, 0.0), False)]
            t.pieces += [Piece(edge, out, (far, far), (r - f, r - f), False),
                         Piece(out, q["body"][-1][1], (-f - collar,) * 2, (-f + collar,) * 2, False)]
        t.inside |= t.drills
        return t


def _split(z0: float, z1: float, slope: float, edge: bool, n: int = 4) -> list[Piece]:
    """A sloped edge in short pieces, so that the least radius of each is near all of it."""
    out = []
    for k in range(n):
        a, b = z0 + (z1 - z0) * k / n, z0 + (z1 - z0) * (k + 1) / n
        lo = (abs(a - z0) * slope, abs(b - z0) * slope)
        out.append(Piece(a, b, lo, OUT, edge) if a < b else Piece(b, a, lo[::-1], OUT, edge))
    return out


def tools(path: str) -> dict[int, Tool]:
    with open(path, encoding="utf-8") as fh:
        return {int(n): Tool.read(int(n), q) for n, q in json.load(fh)["tools"].items()}


def beside(path: str) -> dict[int, list[tuple[float, float, float]]]:
    """What can stand in each station: (front, back, radius) from the tool plane, for every tool that belongs there. Outside tools count
    as a cylinder about their shank, flush with the turret's lugs, as wide as shank and wedge (12 mm each, IntuiLATHE turret.yaml)."""
    with open(path, encoding="utf-8") as fh:
        rows = json.load(fh)["tools"].values()
    out: dict[int, list[tuple[float, float, float]]] = {}
    for q in rows:
        for a, b, r in q.get("body", ()):
            out.setdefault(q["station"], []).append((a - q["front"], b - q["front"], r))
        if "body" not in q:
            ahead = q["ahead"] if "ahead" in q else q["back"] if q.get("kapr", 90) < 90 else q.get("edge_x", 0.0)
            out.setdefault(q["station"], []).append((-ahead, 16.0, SHANK_R))
    return out


class Bar:
    """The bar in front of the jaws as the hand wheel has turned it. z is the machine's, for a tip without offset."""

    def __init__(self, diameter: float, length: float, jaw_z: float):
        n = round(length / CELL)
        self.r, self.jaw_z, self.front = diameter / 2.0, jaw_z, jaw_z + n * CELL
        self.outer, self.inner = [self.r] * n, [0.0] * n  # cell 0 at the jaws

    def cells(self, z0: float, z1: float) -> range:
        """Cells whose middle lies in z0 .. z1."""
        lo = math.ceil((z0 - self.jaw_z) / CELL - 0.5 - 1e-6)
        hi = math.floor((z1 - self.jaw_z) / CELL - 0.5 + 1e-6)
        return range(max(0, lo), min(len(self.outer), hi + 1))

    def touch(self, tool: Tool, x: float, z: float, cut: bool = False) -> tuple[float, float]:
        """Section (mm^2) that the tool with its tip at x, z shares with the bar: at its edge and elsewhere. `cut` takes it away."""
        edge = other = 0.0
        for p in tool.pieces:
            for k in self.cells(z + p.z0, z + p.z1):
                lo, hi = p.at(self.jaw_z + (k + 0.5) * CELL - z)
                a, b, i, o = x + lo, x + hi, self.inner[k], self.outer[k]
                if o - i < 1e-9:
                    continue
                shared = max(0.0, min(b, o) - max(a, i)) + max(0.0, min(b, -i) - max(a, -o))
                if shared < (1e-6 if cut else SKIN):
                    continue
                if p.edge:
                    edge += shared * CELL
                else:
                    other += shared * CELL
                if cut:
                    if tool.inside:
                        self.inner[k] = min(o, max(i, b, -a))
                    else:
                        self.outer[k] = max(i, a)
        return edge, other

    def cut_off(self) -> bool:
        """Whether a piece in front has come off: nothing is left at a place that has bar in front of it."""
        left = [o - i > 1e-9 for o, i in zip(self.outer, self.inner)]
        return False in left and True in left[left.index(False):]

    def save(self, path: str, material: int) -> None:
        with open(path + ".new", "w", encoding="utf-8") as fh:
            json.dump({"jaw_z": self.jaw_z, "r": self.r, "material": material, "outer": self.outer, "inner": self.inner}, fh)
        os.replace(path + ".new", path)  # whole or not at all

    @classmethod
    def load(cls, path: str, jaw_z: float, cfg: WheelConfig) -> tuple["Bar", int] | None:
        """The bar of the last run and its material; None if there is none, or nothing that can be a bar on this lathe."""
        try:
            with open(path, encoding="utf-8") as fh:
                q = json.load(fh)
            r, material, outer, inner = float(q["r"]), int(q["material"]), [float(v) for v in q["outer"]], [float(v) for v in q["inner"]]
            good = (q["jaw_z"] == jaw_z and 0.0 < r <= cfg.largest / 2.0 and 0 <= material < len(MATERIALS)
                    and 1.0 <= len(outer) * CELL <= cfg.longest + CELL and len(inner) == len(outer)
                    and all(0.0 <= i <= o <= r for i, o in zip(inner, outer)))
        except (OSError, ValueError, TypeError, KeyError):
            return None
        if not good:
            return None
        bar = cls(2.0 * r, len(outer) * CELL, jaw_z)
        bar.outer, bar.inner = outer, inner
        return bar, material

    def thinnest(self, z: float) -> float:
        """Smallest radius between the jaws and z."""
        n = len(self.cells(self.jaw_z, z))
        return min(self.outer[: max(n, 1)], default=self.r)


@dataclass
class Move:
    """What the checks say about a piece of way."""

    state: int = FREE
    limit: float = 0.0  # what the message needs: depth, rpm, mm/rev
    speed: float = 0.0  # mm/s
    feed: float = 0.0  # mm per turn, 0 in the air


class HandWheel:
    """`step` takes `on`, `safe`, `ready` (machine on, homed, in manual mode, lid shut, nothing runs), `axis` (0 X, 1 Z, None off),
    `clicks` since the last call, `click` (mm that the display changes by: X as a diameter), `at` (commanded machine x, z), `rpm`
    (measured, M3 positive), `load` (percent), `tool`, `offset` (applied, x and z), `offset_ok`, `table` (the tool's own offset in the
    tool table, applied or not), `homed`, `tail` and `quill` (the
    tailstock on its scale) and `centred` (its centre is in the bar)."""

    def __init__(self, cfg: WheelConfig, tail: Tailstock, limits, rated, library: dict[int, Tool], neighbours: dict, stations: int = 8):
        self.cfg, self.tail, self.limits, self.rated = cfg, tail, limits, rated  # limits ((x0, x1), (z0, z1)), rated(rpm) in Nm
        self.library, self.neighbours, self.stations = library, neighbours, stations
        self.bar: Bar | None = None
        self.kept: Bar | None = None  # the bar before the lid was open or LinuxCNC was started: perhaps another one now
        self.material_no = 0
        self.changed = False  # the bar since the caller has last put this back
        self.issued = [0, 0]  # way handed on, in UNIT
        self.state, self.limit, self.feed, self.torque = OFF, 0.0, 0.0, 0.0
        self._target: list[float] | None = None
        self._pending = 0.0
        self._axis: int | None = None
        self._tool = -1
        self._told, self._still, self._sent = 0.0, STILL_S, float("-inf")
        self._at: tuple[float, float] | None = None
        self._behind, self._lost = 0.0, False
        self._loaded = self._left = 0.0
        self._wide = (-1, 0.0, 0.0)  # axis, place and width of the widest chip lately

    # ---- the bar
    def new_bar(self, diameter: float, length: float, material: int) -> bool:
        c = self.cfg
        good = 0.0 < diameter <= c.largest and 1.0 <= length <= c.longest and 0 <= material < len(MATERIALS)
        self.bar, self.kept, self.changed = Bar(diameter, length, self.tail.jaw_z) if good else None, None, True
        self.material_no = material if good else 0
        self._target = None
        return good

    @property
    def material(self) -> Material:
        return MATERIALS[self.material_no]

    def forget_bar(self) -> None:
        self.bar = self.kept = None
        self.changed = True

    def doubt_bar(self) -> None:
        """It may be another one now: `same_bar` takes it back."""
        if self.bar is not None:
            self.bar, self.kept = None, self.bar

    def same_bar(self) -> None:
        if self.kept is not None:
            self.bar, self.kept, self._target = self.kept, None, None

    def _follow(self, s, tool: Tool | None, before: tuple[float, float]) -> None:
        """Something else than the wheel has moved the slides. What the tool passed is taken off where that is sure: at the places
        where it was seen, and between two of them if only Z moved. Otherwise a little too much bar is believed, never too little."""
        bar = self.bar or self.kept
        if bar is None or not s.homed:
            return
        if tool is None or not self.measured(s, tool, s.table):
            # after a start no tool is known yet: straight away from the axis with the spindle at rest it takes nothing off
            away = abs(s.rpm) < 50.0 and s.at[0] > before[0] and abs(s.at[1] - before[1]) < UNIT
            if s.at[0] < bar.r + NEAR and not away:
                self.forget_bar()
            return
        x, z = s.at[0] - s.table[0], s.at[1] - s.table[1]
        if x + min(min(p.lo) for p in tool.pieces) > bar.r or z + min(p.z0 for p in tool.pieces) > bar.front:
            return
        if abs(s.rpm) < 50.0 and sum(bar.touch(tool, x, z)) > 1e-6:
            self.forget_bar()  # it stands where the bar should be: the bar was moved, or is not what was entered
            return
        places = [z]
        if abs(before[0] - s.at[0]) < UNIT and abs(before[1] - s.at[1]) < LAG:  # the tip over the middle of each cell on its way
            places += [bar.jaw_z + (k + 0.5) * CELL for k in bar.cells(*sorted((before[1] - s.table[1], z)))]
        if sum(sum(bar.touch(tool, x, place, cut=True)) for place in places) > 1e-6:
            self.changed = True
            if bar.cut_off():
                self.forget_bar()

    # ---- obstacles
    def _gaps(self, s, tool: Tool, x: float, z: float) -> tuple[tuple[int, float], ...]:
        """Room to every obstacle with the machine at x, z: less than 0 is too near."""
        c, t = self.cfg, self.tail
        tx, tz = x - s.offset[0], z - s.offset[1]
        (x0, x1), (z0, z1) = self.limits
        limit = min(x - x0, x1 - x, z - z0, z1 - z)
        jaw = max(c.chuck_d / 2.0, min(c.jaw_reach, self.bar.r + c.jaw_step))
        chuck = (-1e3, t.jaw_z, jaw)
        head = s.tail - t.jaw_face + t.jaw_z  # front of the tailstock in machine Z
        nose = head - s.quill
        cone = (c.centre_d - c.centre_tip) / 2.0 / math.tan(math.radians(30.0))
        tip = nose - c.centre_out
        centre = [(tip + cone * k / 4, tip + cone * (k + 1) / 4, (c.centre_tip + (c.centre_d - c.centre_tip) * (k + 1) / 4) / 2.0) for k in range(4)]
        tailstock = [*centre, (tip + cone, nose, c.centre_d / 2.0), (nose, head, t.quill_d / 2.0), (head, head + t.head_l, t.head_d / 2.0)]

        def room(body: tuple[float, float, float], a: float, b: float, lo: float, hi: float, side: float) -> float:
            along = max(body[0] - b, a - body[1])
            across = (0.0 if lo <= 0.0 <= hi else min(abs(lo), abs(hi))) - body[2]
            return max(along - c.clear_z, across - side)

        parts = [(tz + p.z0, tz + p.z1, tx + min(p.lo), tx + max(p.hi)) for p in tool.pieces]
        to_chuck = min(room(chuck, *p, c.clear_x) for p in parts)
        to_tail = min(room(b, *p, c.clear_x) for p in parts for b in tailstock)
        to_tail = min(to_tail, t.room(x, z, s.tail, s.quill) - c.clear_z)
        # the turret itself: its place follows from the tip and the tool's shape. Its disc passes over the bar behind the tool.
        index, plane = self.place(tool, tx, tz)
        to_tail = min(to_tail, t.room(index - t.index_x, plane, s.tail, s.quill) - c.clear_z)
        over = 1e3
        reach = t.disc_d / 2.0 if tool.station == DEEP_STATION else t.lug_reach  # the blade's place has no lugs
        for a, b, high in ((t.disc_front, t.disc_back, t.disc_d / 2.0), (t.disc_front, t.lug_back, reach), (t.slide_front, t.slide_back, t.slide_reach)):
            to_chuck = min(to_chuck, max(plane + a - t.jaw_z - c.clear_z, index - high - jaw - c.clear_x))
            under = self.bar.cells(plane + a - c.clear_z, plane + b + c.clear_z)
            if under:
                over = min(over, index - high - c.clear_x - max(self.bar.outer[under.start:under.stop]))
        # the tools beside the one at work
        beside = 1e3
        bar = (self.bar.jaw_z, self.bar.front, self.bar.r)
        for station, bodies in self.neighbours.items():
            turn = 2.0 * math.pi * (station - tool.station) / self.stations
            if station == tool.station:
                continue
            circle = c.bore_r if station % 2 == 0 else t.index_x - SHANK_R  # bores in the even stations, outside tools in the odd ones
            away = math.hypot(index - circle * math.cos(turn), circle * math.sin(turn))
            for a, b, r in bodies:
                for body in (chuck, bar, *tailstock):
                    beside = min(beside, room(body, plane + a, plane + b, away - r, away + r, c.clear_x))
        return (LIMIT, limit), (CHUCK, to_chuck), (TAILSTOCK, to_tail), (HOLDER, over), (NEIGHBOUR, beside)

    def place(self, tool: Tool, x: float, z: float) -> tuple[float, float]:
        """Index axis of the turret over the spindle axis, and its tool plane in Z, with the tool's tip at x, z."""
        if tool.front is None:
            return x + self.tail.index_x, z
        return x - tool.beside + self.cfg.bore_r, z + tool.front

    def measured(self, s, tool: Tool, offset: tuple[float, float] | None = None) -> bool:
        """Whether the tool's offset is near what its shape says: one that nobody measured is not."""
        index, plane = self.place(tool, 0.0, 0.0)
        x, z = offset or s.offset
        near = max(abs(x - (index - self.tail.index_x)), abs(z - plane))
        return self.cfg.offset_near <= 0.0 or near <= self.cfg.offset_near

    # ---- the cut
    def _force(self, width: float, feed: float) -> float:
        m = self.material
        return m.kc11 * width * feed * max(feed, 0.01) ** -m.mc

    def _holds(self, s, tool: Tool, axis: int, width: float, feed: float, x: float, z: float) -> tuple[bool, float]:
        """Whether motor and bar bear the cut, and its torque (Nm)."""
        c, m, rpm = self.cfg, self.material, abs(s.rpm)
        if tool.drills:
            # two lips: M = kc D^2 f / 8 (Sandvik's formula, as in IntuiCAM)
            torque = m.kc11 * max(feed / 2.0, 0.01) ** -m.mc * tool.d**2 * feed / 8000.0
            return torque <= c.torque_share * self.rated(rpm), torque
        force = self._force(width, feed)
        r = max(abs(x), 0.1) + (width if axis == 1 and not tool.inside else 0.0)  # all of it at the outer edge, to be safe
        torque = force * r / 1000.0
        if torque > c.torque_share * self.rated(rpm):
            return False, torque
        arm = max(z - self.bar.jaw_z, 0.0)
        thin = max(self.bar.thinnest(z), 0.05)
        stress = 4.0 * force * arm / (math.pi * thin**3)
        stiff = m.e * math.pi * thin**4 / 4.0
        bend = force * arm**3 / (3.0 * stiff)
        if s.centred:  # held at both ends: at most 0.0098 F L^3 / E I and 0.193 F L over the length
            arm = self.bar.front - self.bar.jaw_z
            thin = max(self.bar.thinnest(self.bar.front), 0.05)
            stress = 0.193 * 4.0 * force * arm / (math.pi * thin**3)
            bend = 0.0098 * force * arm**3 / (m.e * math.pi * thin**4 / 4.0)
        return stress <= c.stress_share * m.strength and bend <= c.bend, torque

    def _cut(self, s, tool: Tool, axis: int, way: float, x: float, z: float) -> Move:
        """The next CELL of the way from tip x, z."""
        c, bar = self.cfg, self.bar
        ahead = [x, z]
        ahead[axis] += math.copysign(CELL, way)
        edge, other = bar.touch(tool, *ahead)
        if not tool.inside and ahead[0] < -c.clear_x + 1e-9 and way < 0 and axis == 0:
            return Move(CENTRE)
        if edge + other < 1e-6:
            return Move(speed=c.fast)
        width = (edge + other) / CELL
        if tool.kind in ("threading", "threading_in", "threading_bar", "grooving_in"):
            return Move(CANNOT_CUT)
        if tool.drills:
            if axis == 0 or other > 1e-6:
                return Move(HOLDER if other > 1e-6 else CANNOT_CUT)
            if abs(x) > 0.05:
                return Move(CENTRE)
            if bar.front - ahead[1] > tool.depth + CELL:
                return Move(TOO_DEEP, tool.depth)
        elif other > 1e-6:
            return Move(HOLDER)
        if tool.kind == "parting" and axis == 1:
            return Move(CANNOT_CUT)
        if s.rpm < 50.0:
            return Move(SPINDLE)
        far = tool.d / 2.0 if tool.drills else abs(ahead[0]) + (CELL if axis == 0 or tool.inside else width)
        around = 2.0 * math.pi * far / 1000.0  # m per turn
        vc = self.material.vc_hss if tool.drills else self.material.vc_carbide
        if around * s.rpm > 1.05 * vc:
            return Move(TOO_FAST, math.floor(vc / around / 10.0) * 10.0)
        if self._loaded > c.load_s:
            return Move(LOAD, c.load_limit)
        most = c.feed
        if tool.kind == "parting":
            most = c.feed_part
        elif tool.drills:
            most = min(c.feed_drill * tool.d, 0.12)
        else:
            depth = c.depth_bore if tool.inside else c.depth_back if axis == 1 and way > 0 else c.depth
            if width > depth + 0.011:
                return Move(TOO_DEEP, depth)
        if not tool.drills and not s.centred and bar.front - bar.jaw_z > c.slender * 2.0 * bar.r:
            return Move(SLENDER, c.slender * 2.0 * bar.r)
        # part of the cell ahead is cut already, so the force takes the widest chip of the last cell of way
        if self._wide[0] != axis or abs(ahead[axis] - self._wide[1]) >= CELL or width >= self._wide[2]:
            self._wide = (axis, ahead[axis], width)
        width = self._wide[2]
        feed, held = most, (False, 0.0)
        while feed >= c.feed_least and not (held := self._holds(s, tool, axis, width, feed, ahead[0], ahead[1]))[0]:
            feed /= 1.2
        if not held[0]:
            return Move(TOO_HEAVY)
        self.torque = held[1]
        return Move(FREE, feed, feed * s.rpm / 60.0, feed)

    # ---- one cycle
    @property
    def still(self) -> bool:
        return self._still >= STILL_S

    def step(self, dt: float, now: float, s) -> None:
        c = self.cfg
        self._loaded = self._loaded + dt if s.load > c.load_limit else max(0.0, self._loaded - 0.2 * dt)
        moved = self._at is not None and any(abs(a - b) > 0.1 * UNIT for a, b in zip(self._at, s.at))
        before, self._at = self._at, tuple(s.at)
        self._still = 0.0 if moved else self._still + dt
        tool = self.library.get(s.tool)
        idle = OFF if not s.on else NOT_READY if not s.ready else FREE
        if idle == FREE and s.safe:
            idle = BAR if self.bar is None else TOOL if tool is None or not s.offset_ok or not self.measured(s, tool) else FREE
        if moved and not (idle == FREE and s.safe and self._target is not None and not self._lost):
            self._follow(s, tool, before)
            if idle == FREE and s.safe and self.bar is None:
                idle = BAR
        if idle != FREE or s.tool != self._tool:
            self._target, self._pending, self._tool = None, 0.0, s.tool
            if idle != FREE:
                self._tell(now, idle, 0.0, True)
                self.feed = 0.0
                return
        # The slides follow what was handed on a little later. Falling behind without a new count means that something else moves
        # them: then nothing more is handed on until they stand, and it starts again from there. So it does when LinuxCNC has left
        # way out. Never while they still move: way that is under way would be handed on twice.
        if self._target is not None:
            behind = max(abs(a - b) for a, b in zip(self._target, s.at))
            self._lost |= behind > LAG or behind > self._behind + UNIT and now - self._sent > 0.1
            self._behind = behind
        if self._target is None or self._lost or self._behind > 2.0 * UNIT:
            if self._still >= STILL_S and (self._target is None or now - self._sent > STILL_S):
                self._target, self._behind, self._lost, self._pending = list(s.at), 0.0, False, 0.0
                if s.safe:
                    self.bar.touch(tool, s.at[0] - s.offset[0], s.at[1] - s.offset[1], cut=True)  # where the tool stands is no bar
                    self.changed = True
            elif self._target is None or self._lost:
                self._pending, self.feed = 0.0, 0.0
                self._tell(now, FREE, 0.0)
                return
        if s.axis != self._axis:
            self._axis, self._pending = s.axis, 0.0
        if s.axis is None:
            self._tell(now, FREE, 0.0)
            return
        click = s.click / (2.0 if s.axis == 0 else 1.0)
        way = s.clicks * click
        if way * self._pending < 0.0:
            self._pending = 0.0  # turned back
        self._pending += way
        if abs(self._pending) < UNIT / 2.0:
            self.feed = 0.0
            self._tell(now, FREE, 0.0)
            return
        self._go(dt, now, s, tool, click)

    def _go(self, dt: float, now: float, s, tool: Tool | None, click: float) -> None:
        c, axis, sign = self.cfg, s.axis, math.copysign(1.0, self._pending)
        left, move = min(self._left + dt, 0.05), Move(speed=c.fast)
        self._left = 0.0
        self.feed = 0.0
        units = round(CELL / 2.0 / UNIT)
        while abs(self._pending) >= UNIT / 2.0 and left > 0.0:
            units = max(1, min(units, round(abs(self._pending) / UNIT)))
            new = list(self._target)
            new[axis] = self._target[axis] + sign * units * UNIT
            if s.safe:
                move = self._check(s, tool, axis, sign, new)
            else:
                (a, b), move = self.limits[axis], Move(speed=c.fast)
                if not a <= new[axis] <= b and abs(new[axis]) > abs(self._target[axis]):
                    move = Move(LIMIT)
            if move.state in (LIMIT, CHUCK, TAILSTOCK, HOLDER, NEIGHBOUR) and units > 10:
                units //= 2  # right up to it
                continue
            if move.state != FREE:
                break
            # no more than fits into the rest of the cycle
            go = min(units, math.floor(move.speed * left / UNIT))
            if go < 1:
                self._left = left  # too slow for a whole count in one cycle
                break
            new[axis] = self._target[axis] + sign * go * UNIT
            self._behind, self._sent = self._behind + go * UNIT, now
            self._target, self.issued[axis] = new, self.issued[axis] + int(sign) * go
            self._pending -= sign * go * UNIT
            left -= go * UNIT / move.speed
            if move.feed:
                self.feed = move.feed
            if s.safe and tool is not None:
                self.changed |= sum(self.bar.touch(tool, new[0] - s.offset[0], new[1] - s.offset[1], cut=True)) > 0.0
        if move.state != FREE:
            self._pending = 0.0
            self._tell(now, move.state, move.limit, True)
            return
        # turned faster than the slide may go: the rest is dropped, all but a tenth of a second and one click
        most = max(0.1 * move.speed, click)
        if abs(self._pending) > most + 1e-9:
            self._pending = sign * most
            if move.feed:
                self._tell(now, FEED, move.feed, True)
                return
        self._tell(now, FREE, 0.0)

    def _check(self, s, tool: Tool, axis: int, sign: float, new: list[float]) -> Move:
        for (state, before), (_, after) in zip(self._gaps(s, tool, *self._target), self._gaps(s, tool, *new)):
            if after < 0.0 and after <= before + 1e-9:  # out of a place where it is too near it may go
                return Move(state)
        return self._cut(s, tool, axis, sign, self._target[0] - s.offset[0], self._target[1] - s.offset[1])

    def _tell(self, now: float, state: int, limit: float, held: bool = False) -> None:
        """A reason stays to be read for a moment after the wheel is let go."""
        if held:
            self._told = now
        elif self.state > TOOL and now - self._told < (1.5 if self.state != FEED else 0.5):
            return
        self.state, self.limit = state, limit


class BarFile:
    """The bar on disk, beside LinuxCNC's own file of parameters. It is written only while the slides stand and removed as soon as the
    bar changes: after a crash in the middle of a cut there is none, rather than one that is too thick."""

    def __init__(self, path: str):
        self.path, self.there = path, os.path.exists(path)

    def update(self, wheel: HandWheel, still: bool) -> None:
        bar = wheel.bar or wheel.kept
        try:
            if wheel.changed and self.there:
                os.unlink(self.path)
                self.there = False
            wheel.changed = False
            if still and bar is not None and not self.there:
                bar.save(self.path, wheel.material_no)
                self.there = True
        except OSError as e:
            if self.path:
                print(f"wheel: the bar is not kept for the next start: {e}", file=sys.stderr)
            self.path, self.there = "", True


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    find = linuxcnc.ini(os.environ["INI_FILE_NAME"]).find
    cfg = WheelConfig.from_ini(find)
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "intui_tools.json")
    # LinuxCNC drops a step that ends on its limit, so the way ends just before it
    limits = tuple((float(find(f"AXIS_{a}", "MIN_LIMIT")) + 0.01, float(find(f"AXIS_{a}", "MAX_LIMIT")) - 0.01) for a in "XZ")
    nm, base = float(find("WHEEL", "RATED_NM")), float(find("WHEEL", "BASE_RPM"))
    wheel = HandWheel(cfg, Tailstock.from_ini(find), limits, lambda rpm: nm * min(1.0, base / max(rpm, 1.0)), tools(path), beside(path))
    h = hal.component("wheel")
    bits = ("on", "safe", "on-x", "on-z", "bar-new", "bar-same", "centred", "lid-shut", "key-x", "key-z")
    for name in bits:
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    for name in ("counts", "bar-material"):
        h.newpin(name, hal.HAL_S32, hal.HAL_IN)
    for name in ("step", "bar-diameter", "bar-length", "tail", "quill", "x", "z", "rps", "load"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("x-counts", "z-counts", "state"):
        h.newpin(name, hal.HAL_S32, hal.HAL_OUT)
    for name in ("x-enable", "z-enable", "hold", "stop-keys", "bar-known", "bar-lost"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for name in ("limit", "feed", "x-scale"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    h["safe"], h["step"], h["tail"], h["quill"], h["bar-length"] = True, 0.01, wheel.tail.parked, wheel.tail.quill_back, 50.0
    h["x-scale"], h["state"] = UNIT, OFF
    h.ready()

    stat = command = None
    last, rest, counts, pressed, was_shut = time.monotonic(), 0.0, h["counts"], [False, False], False
    told_at, enabled = float("-inf"), False
    folder = os.path.dirname(os.path.abspath(os.environ["INI_FILE_NAME"]))
    disk = BarFile(os.path.join(folder, os.path.dirname(find("RS274NGC", "PARAMETER_FILE") or ""), "hand_wheel_bar.json"))
    if (found := Bar.load(disk.path, wheel.tail.jaw_z, cfg)) is not None:
        wheel.kept, wheel.material_no = found
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        while True:
            time.sleep(0.004)
            now = time.monotonic()
            dt, last = min(now - last, 0.05), now
            powered = manual = homed = quiet = offset_ok = False
            tool, offset, table, busy = 0, (0.0, 0.0), (0.0, 0.0), False
            try:
                stat = stat or linuxcnc.stat()
                stat.poll()
                manual = stat.task_mode == linuxcnc.MODE_MANUAL and stat.motion_mode == linuxcnc.TRAJ_MODE_TELEOP
                powered = bool(stat.enabled)
                homed = all(stat.homed[:2])
                quiet = stat.interp_state in (0, linuxcnc.INTERP_IDLE) and stat.queue == 0
                # a program, or a typed block that moves; the spindle, a tool change and an offset are no moves
                busy = stat.task_mode == linuxcnc.MODE_AUTO and not quiet or stat.queue > 0 and not stat.inpos
                tool, row = stat.tool_in_spindle, stat.tool_table[0]
                offset = (stat.tool_offset[0], stat.tool_offset[2])
                table = (row.xoffset, row.zoffset)
                offset_ok = abs(offset[0] - table[0]) < 1e-4 and abs(offset[1] - table[1]) < 1e-4
            except linuxcnc.error:  # LinuxCNC is still starting
                stat = None

            # the bar: entered, the same as before, or perhaps another one because the lid was open
            shut = h["lid-shut"]
            if was_shut and not shut:
                wheel.doubt_bar()
            was_shut = shut
            asked = [h["bar-new"], h["bar-same"]]
            if asked[0] and not pressed[0]:
                wheel.new_bar(h["bar-diameter"], h["bar-length"], h["bar-material"])
            elif asked[1] and not pressed[1]:
                wheel.same_bar()
            pressed = asked

            # the wheel, in whole clicks
            new = h["counts"]
            rest += ((new - counts + 2**31) % 2**32 - 2**31) / cfg.counts_per_click
            counts = new
            clicks = math.trunc(rest + math.copysign(1e-6, rest))
            rest -= clicks
            on, axis = h["on"], 0 if h["on-x"] and not h["on-z"] else 1 if h["on-z"] and not h["on-x"] else None
            ready = powered and h["lid-shut"] and manual and homed and quiet
            before = tuple(wheel.issued)
            wheel.step(dt, now, SimpleNamespace(
                on=on, safe=h["safe"], ready=ready, axis=axis if enabled else None, clicks=clicks, click=h["step"], at=(h["x"], h["z"]),
                rpm=60.0 * h["rps"], load=h["load"], tool=tool, offset=offset, offset_ok=offset_ok, table=table, homed=homed,
                tail=h["tail"], quill=h["quill"], centred=h["centred"]))
            h["bar-known"], h["bar-lost"] = wheel.bar is not None, wheel.kept is not None
            disk.update(wheel, wheel.still)
            # LinuxCNC takes counts only while enabled; it is enabled one cycle before the first and stays so after the last
            enabled = on and ready
            h["x-enable"] = h["z-enable"] = enabled
            if before != tuple(wheel.issued):
                for a, name in enumerate(("x-counts", "z-counts")):
                    h[name] = (wheel.issued[a] + 2**31) % 2**32 - 2**31
            h["state"], h["limit"], h["feed"] = wheel.state, wheel.limit, wheel.feed

            # nothing else moves the slides meanwhile
            h["hold"] = on
            h["stop-keys"] = on and h["safe"] and (h["key-x"] or h["key-z"])
            if on and (busy or h["stop-keys"]) and now - told_at > 1.0:
                told_at = now
                command = command or linuxcnc.command()
                if busy:
                    command.abort()
                command.error_msg("Manual machining is on: only the hand wheel moves the slides. Leave it first.")
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
