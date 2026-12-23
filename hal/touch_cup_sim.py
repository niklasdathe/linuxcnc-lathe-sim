#!/usr/bin/env python3
"""Simulated touch switch in the chuck with a turned cup on it (HAL component `touch-cup-sim`).

Original code (proprietary, see LICENSE). The switch closes while any part of the tool stands inside
the cup, the stem or the switch's body, in the plane of the spindle axis. Tools are flat shapes made of
convex pieces, with their *true* offsets, which the controller's tool table need not agree with.

Settings (JSON, mm; X is a radius):

    zero          [x, z] machine position of the work zero
    cup           outside, bore, depth, free (rim to switch body), front (work z of the rim)
    beside        how far the middle of the cup stands off the axis, along X
    turn_line     program line after which the chuck stands half round, so `beside` changes sign (0: never)
    tools         {number: {"x": .., "z": .., "shape": [..]}}, see `pieces`
"""

from __future__ import annotations

import json
import math
import os
import sys
import time

FAR = 200.0
STEM_R = 6.0  # radius of the stem behind the cup (mm, as in IntuiLATHE turret/reach.py)
BODY_R = 20.0  # radius of the switch's body
BOTTOM = 2.0  # thickness of the cup's bottom


def box(x0: float, x1: float, z0: float, z1: float) -> list[tuple[float, float]]:
    return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]


def pieces(shape: list) -> list[list[tuple[float, float]]]:
    """Convex pieces (x, z) around the tip. Outside tools point towards -X, bars towards +X, drills to -Z."""
    kind, *v = shape
    if kind == "outside":  # square corner at the tip
        return [box(0, FAR, 0, FAR)]
    if kind == "blade":  # width; the tip is the corner on the chuck side
        return [box(0, FAR, 0, v[0])]
    if kind == "thread":  # 60 degree tooth
        t = FAR * math.tan(math.radians(30))
        return [[(0, 0), (FAR, -t), (FAR, t)]]
    if kind == "bar":  # smallest bore
        return [box(-v[0], 0, 0, FAR)]
    if kind == "thread_bar":  # smallest bore, height of the tooth, how far the front end stands past the tip
        bore, high, ahead = v
        t = high * math.tan(math.radians(30))
        return [[(0, 0), (-high, -t), (-high, t)], box(-bore, -high, -ahead, FAR)]
    if kind == "drill":  # diameter, point angle
        r = v[0] / 2
        h = r / math.tan(math.radians(v[1] / 2))
        return [[(0, 0), (r, h), (r, FAR), (-r, FAR), (-r, h)]]
    raise ValueError(f"unknown tool shape {kind}")


def overlap(a: list[tuple[float, float]], b: list[tuple[float, float]]) -> bool:
    """Do two convex polygons overlap? (separating axes)"""
    for p in (a, b):
        for i, (x0, z0) in enumerate(p):
            x1, z1 = p[(i + 1) % len(p)]
            nx, nz = z1 - z0, x0 - x1
            pa = [x * nx + z * nz for x, z in a]
            pb = [x * nx + z * nz for x, z in b]
            if max(pa) <= min(pb) or max(pb) <= min(pa):
                return False
    return True


class TouchCup:
    def __init__(self, cfg: dict):
        c = cfg["cup"]
        self.zero = cfg.get("zero", [0.0, 0.0])
        self.beside = cfg.get("beside", 0.0)
        self.turn_line = cfg.get("turn_line", 0)
        self.half = False
        self.tools = {int(n): (t["x"], t["z"], pieces(t["shape"])) for n, t in cfg["tools"].items()}
        ro, ri, f = c["outside"] / 2, c["bore"] / 2, c["front"]
        floor = f - c["depth"]
        self.cup = [box(ri, ro, floor, f), box(-ro, -ri, floor, f), box(-ro, ro, floor - BOTTOM, floor),
                    box(-STEM_R, STEM_R, f - c["free"], floor - BOTTOM), box(-BODY_R, BODY_R, f - c["free"] - FAR, f - c["free"])]

    def closed(self, x: float, z: float, tool: int, line: int = 0) -> bool:
        """Machine position, tool in place and program line -> switch."""
        if self.turn_line and line > self.turn_line:
            self.half = True
        if tool not in self.tools:
            return False
        ox, oz, shape = self.tools[tool]
        dx = x - self.zero[0] - ox - (-self.beside if self.half else self.beside)
        dz = z - self.zero[1] - oz
        moved = [[(px + dx, pz + dz) for px, pz in p] for p in shape]
        return any(overlap(p, q) for p in moved for q in self.cup)


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    with open(linuxcnc.ini(os.environ["INI_FILE_NAME"]).find("TOUCH_CUP", "FILE"), encoding="utf-8") as fh:
        cup = TouchCup(json.load(fh))
    h = hal.component("touch-cup-sim")
    h.newpin("x", hal.HAL_FLOAT, hal.HAL_IN)
    h.newpin("z", hal.HAL_FLOAT, hal.HAL_IN)
    h.newpin("tool", hal.HAL_S32, hal.HAL_IN)
    h.newpin("line", hal.HAL_S32, hal.HAL_IN)
    h.newpin("closed", hal.HAL_BIT, hal.HAL_OUT)
    h.ready()
    try:
        while True:
            h["closed"] = cup.closed(h["x"], h["z"], h["tool"], h["line"])
            time.sleep(0.0005)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
