#!/usr/bin/env python3
"""The Intui lathe's tailstock (HAL component `tailstock`): where it stands, and what runs into it.

Original code (proprietary, see LICENSE). The tailstock is slid by hand and has no sensor, so its place
is an input: the front of its head on the scale of the rail, in mm from the spindle nose, and how far
the quill stands out of the head. The component works out the room left to the turret from the axis
positions and switches the machine off when the two meet, as a crash would.

Checked: the turret disc against the quill and the head, and the cross slide against the column below the
head. Not checked: the tools in the disc, the centre's cone and the work (IntuiCAM checks those).
`Tailstock` holds the geometry without LinuxCNC. Lengths in mm.
"""

from __future__ import annotations

import os
import re
import sys
import time
from dataclasses import dataclass, fields

FAR = 1000.0


@dataclass
class Tailstock:
    """[TAILSTOCK] of machine.inc."""

    jaw_face: float  # reading of the scale at the front of the jaws
    jaw_z: float  # machine Z of the front of the jaws
    near: float  # nearest and farthest reading of the head
    parked: float
    quill_back: float  # the quill out of the head: back, and at work
    quill_work: float
    quill_d: float
    head_d: float
    rear_d: float  # the last plate of the head is wider
    rear_from: float  # it starts this far behind the front
    head_l: float
    column: float  # the column stands this far behind the spindle axis, away from the turret
    index_x: float  # index axis of the turret with the tip on the spindle axis
    disc_d: float
    disc_front: float  # behind the tool plane
    disc_back: float
    lug_reach: float  # the disc's lugs, from the index axis
    lug_hollow: float  # the same in front of the quill, for which they are hollowed
    lug_back: float
    slide_front: float
    slide_back: float
    slide_reach: float  # the slide reaches this far past the index axis

    @classmethod
    def from_ini(cls, find) -> "Tailstock":
        values = {}
        for f in fields(cls):
            raw = find("TAILSTOCK", f.name.upper())
            if raw is None:
                raise SystemExit(f"tailstock: [TAILSTOCK]{f.name.upper()} is missing in the ini")
            values[f.name] = float(raw)
        return cls(**values)

    def room(self, x: float, z: float, position: float, quill: float) -> float:
        """Room between turret and tailstock at machine x (radius) and z; below 0 they overlap by that much."""
        index = x + self.index_x
        plane = z - self.jaw_z + self.jaw_face  # the tool plane on the scale

        def apart(across: float, moving: tuple[float, float], standing: tuple[float, float]) -> float:
            along = max(standing[0] - moving[1], moving[0] - standing[1])
            return max(across, along)

        disc = (plane + self.disc_front, plane + self.disc_back)
        slide = (plane + self.slide_front, plane + self.slide_back)
        back = position + self.head_l
        turret = ((disc, index - self.disc_d / 2.0), ((disc[0], plane + self.lug_back), index - self.lug_reach))
        quill = (position - quill, position)
        rear = (position + self.rear_from, back)
        bodies = (((position, back), self.head_d), (rear, self.rear_d))
        beside_quill = ((disc, turret[0][1]), (turret[1][0], index - self.lug_hollow))
        return min(
            *(apart(beside - self.quill_d / 2.0, part, quill) for part, beside in beside_quill),
            *(apart(beside - d / 2.0, part, body) for part, beside in turret for body, d in bodies),
            apart(index - self.slide_reach + self.column, slide, (position, back)),
        )


ORDER = re.compile(r"TAILSTOCK (?:BACK )?(?:TO|MUST STAND AT) (\d+(?:\.\d*)?) ON ITS SCALE")
STOP = re.compile(r"(?:^|[\sN\d])M(?:0*[02]|30)(?!\d)", re.IGNORECASE)


def orders(program: str) -> list[tuple[float, bool] | None]:
    """What the operator is told at each M0, M2 and M30 of a program, in order: (position, centre run in), or
    None where it does not name the tailstock. The words are those IntuiCAM posts: a program for a machine whose
    lid ends it asks at its end, and goes on when it is started again. Loops are not followed."""
    out: list[tuple[float, bool] | None] = []
    told = ""
    for line in program.splitlines():
        code = re.sub(r"\(.*?\)|;.*", " ", line)
        told += " ".join(re.findall(r"\((.*?)\)", line)) + " "
        if not code.strip():
            continue
        if STOP.search(code):
            at = ORDER.search(told)
            out.append((float(at.group(1)), "CENTRE INTO" in told) if at else None)
        if not re.fullmatch(r"\s*(?:N\d+\s*)?M0*5\s*", code):  # a spindle stop stands between words and M0
            told = ""
    return out


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
    t = Tailstock.from_ini(ini.find)
    h = hal.component("tailstock")
    for name in ("x", "z", "position", "quill"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    h.newpin("on", hal.HAL_BIT, hal.HAL_IN)
    for name in ("shift", "quill-shift", "room", "least-room"):  # the shifts are for the 3D model
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    h.newpin("fault", hal.HAL_BIT, hal.HAL_OUT)
    h["position"], h["quill"], h["least-room"] = t.parked, t.quill_back, FAR
    h.ready()

    command = off_since = None
    try:
        while True:
            time.sleep(0.004)
            at = min(max(h["position"], t.near), t.parked)
            h["shift"], h["quill-shift"] = at - t.parked, t.quill_back - h["quill"]
            room = t.room(h["x"], h["z"], at, h["quill"])
            h["room"], h["least-room"] = room, min(room, h["least-room"])
            now = time.monotonic()
            off_since = None if h["on"] else (off_since or now)
            if room < 0.0 and h["on"]:
                if not h["fault"]:
                    command = command or linuxcnc.command()
                    command.error_msg(f"The turret has run into the tailstock, which stands at {at:.0f} on its scale.")
                h["fault"] = True
            elif off_since and now - off_since > 1.0:
                h["fault"] = False  # the machine may be switched on again to drive clear
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
