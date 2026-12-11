"""Closed-form helpers shared by the tests (pure functions, no LinuxCNC)."""

from __future__ import annotations

import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)


def read_inc_values(path: str) -> dict[tuple[str, str], str]:
    """Minimal independent parser of a machine.inc: (section, key) -> value (last wins)."""
    out: dict[tuple[str, str], str] = {}
    sec = None
    with open(path, "r", encoding="utf-8") as fh:
        for raw in fh:
            line = raw.split("#", 1)[0].split(";", 1)[0].strip()
            if not line:
                continue
            m = re.match(r"\[(.+)\]$", line)
            if m:
                sec = m.group(1)
            elif "=" in line and sec:
                k, v = line.split("=", 1)
                out[(sec, k.strip())] = v.strip()
    return out


def arc_bbox(zc: float, xc: float, r: float, th0_deg: float, sweep_deg: float):
    """Bounding box (xmin, xmax, zmin, zmax) of a circular arc in the (Z, X) plane.

    Closed form: the extrema of x = xc + r sin(th), z = zc + r cos(th) over the sweep are
    at the two end points or at the cardinal angles 0/90/180/270 deg lying inside the
    sweep (sweep > 0: counter-clockwise, < 0: clockwise).
    """
    pts = []
    lo, hi = sorted((th0_deg, th0_deg + sweep_deg))
    angles = [th0_deg, th0_deg + sweep_deg]
    k = math.floor(lo / 90.0) - 1
    while k * 90.0 <= hi + 1e-9:
        a = k * 90.0
        if lo - 1e-9 <= a <= hi + 1e-9:
            angles.append(a)
        k += 1
    for a in angles:
        t = math.radians(a)
        pts.append((zc + r * math.cos(t), xc + r * math.sin(t)))
    zs = [p[0] for p in pts]
    xs = [p[1] for p in pts]
    return min(xs), max(xs), min(zs), max(zs)


def motion_segments(t, vel, thr=0.05, gap=0.12):
    """Split a time series into motion segments (vel > thr mm/s), merging gaps < `gap` s."""
    segs = []
    start = last = None
    for ti, v in zip(t, vel):
        if v > thr:
            if start is None:
                start = ti
            elif ti - last > gap:
                segs.append((start, last))
                start = ti
            last = ti
    if start is not None:
        segs.append((start, last))
    return segs


def rest_to_rest_time(d: float, v: float, a: float) -> float:
    """Closed-form time of a rest-to-rest move of length d (trapezoidal velocity profile)."""
    if d >= v * v / a:
        return d / v + v / a
    return 2.0 * math.sqrt(d / a)


def last_debug_numbers(messages, tag="PROBE_RESULT"):
    for msg in reversed(messages):
        if tag in msg:
            nums = [float(tok) for tok in msg.split(tag, 1)[1].split() if re.fullmatch(r"-?\d+(\.\d+)?", tok)]
            if len(nums) >= 3:
                return nums
    return None
