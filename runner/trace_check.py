#!/usr/bin/env python3
"""Compare a recorded run trace with LinuxCNC's canonical path (closed-loop phase C0).

Original code (proprietary, see LICENSE). Pure Python, no LinuxCNC import.

Reference: the canonical machining functions LinuxCNC's own standalone interpreter
(`rs274`) emits for the same program, ini and tool table (`STRAIGHT_TRAVERSE`,
`STRAIGHT_FEED`, `ARC_FEED`, `USE_TOOL_LENGTH_OFFSET`; the RS274/NGC canonical
machining functions of NIST IR 6556, Kramer, Proctor, Messina 2000, §4). The motion
the controller executes (the trace) must stay on that path: a sample's distance to it
is the path deviation, and the distance by which the trace misses a corner of the path
is the corner rounding the trajectory planner's blending (`G64`) introduces.

Usage:
    trace_check.py --canon prog.canon --trace prog.csv [--json out.json] [--svg out.svg]

The canon file is rs274's output (`rs274 -g -i ini -t tbl -n 0 prog.ngc prog.canon`).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_trace import read_trace  # noqa: E402

CALL = re.compile(r"^\s*(\d+)\s+N(\S*)\s+([A-Z_0-9]+)\((.*)\)\s*$")
NWORD = re.compile(r"^\s*[Nn]\d+\s*")
NUM = re.compile(r"[-+]?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?")


@dataclass
class Segment:
    kind: str                     # "traverse", "feed", "arc"
    p0: tuple[float, float]       # (z, x) start, machine coordinates (canon + tool offset)
    p1: tuple[float, float]       # (z, x) end
    synced: bool = False          # spindle-synchronised (G33/G76)
    canon_index: int = 0          # rs274 output line number
    line: int = 0                 # program line (N word written by number_lines), 0 = unknown
    center: tuple[float, float] | None = None   # arcs: (z, x)
    sweep: float = 0.0            # arcs: signed sweep in radians, CCW positive in the (z, x) plane
    radius: float = 0.0

    def length(self) -> float:
        if self.kind == "arc":
            return abs(self.sweep) * self.radius
        return math.dist(self.p0, self.p1)


@dataclass
class Corner:
    point: tuple[float, float]
    canon_index: int
    angle_deg: float              # change of direction at the corner
    kinds: tuple[str, str]
    miss_mm: float = math.inf     # distance from the corner to the recorded trace


@dataclass
class CanonPath:
    segments: list[Segment] = field(default_factory=list)
    corners: list[Corner] = field(default_factory=list)
    path_control: list[str] = field(default_factory=list)   # SET_MOTION_CONTROL_MODE calls seen


def parse_canon(text: str, start: tuple[float, float] = (0.0, 0.0)) -> CanonPath:
    """Build the canonical (z, x) path from rs274 output. X is a radius (machine units)."""
    path = CanonPath()
    tlo_x = tlo_z = 0.0
    cur_canon = start          # last canonical end point (without tool offset)
    synced = False
    for raw in text.splitlines():
        m = CALL.match(raw)
        if not m:
            continue
        idx = int(m.group(1))
        line = int(m.group(2)) if m.group(2).isdigit() else 0
        name, args = m.group(3), m.group(4)
        nums = [float(v) for v in NUM.findall(args)]
        if name == "USE_TOOL_LENGTH_OFFSET":
            # (x y z, a b c, u v w)
            tlo_x, tlo_z = nums[0], nums[2]
        elif name == "START_SPEED_FEED_SYNCH" or name == "START_SPEED_FEED_SYNC":
            synced = True
        elif name == "STOP_SPEED_FEED_SYNCH":
            synced = False
        elif name == "SET_MOTION_CONTROL_MODE":
            path.path_control.append(args.strip())
        elif name in ("STRAIGHT_TRAVERSE", "STRAIGHT_FEED"):
            x, z = nums[0], nums[2]
            p0 = (cur_canon[0] + tlo_z, cur_canon[1] + tlo_x)
            p1 = (z + tlo_z, x + tlo_x)
            kind = "traverse" if name == "STRAIGHT_TRAVERSE" else "feed"
            if math.dist(p0, p1) > 1e-9:
                path.segments.append(Segment(kind, p0, p1, synced and kind == "feed", idx, line))
            cur_canon = (z, x)
        elif name == "ARC_FEED":
            # XZ plane (G18): first axis Z, second axis X.
            # ARC_FEED(first_end, second_end, first_axis, second_axis, rotation, axis_end_point, a, b, c, ...)
            ze, xe, zc, xc, rot = nums[0], nums[1], nums[2], nums[3], int(nums[4])
            p0 = (cur_canon[0] + tlo_z, cur_canon[1] + tlo_x)
            p1 = (ze + tlo_z, xe + tlo_x)
            c = (zc + tlo_z, xc + tlo_x)
            a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
            a1 = math.atan2(p1[1] - c[1], p1[0] - c[0])
            if rot > 0:
                sweep = (a1 - a0) % (2 * math.pi)
                if sweep < 1e-12:
                    sweep = 2 * math.pi
                sweep += 2 * math.pi * (rot - 1)
            else:
                sweep = -((a0 - a1) % (2 * math.pi))
                if sweep > -1e-12:
                    sweep = -2 * math.pi
                sweep -= 2 * math.pi * (-rot - 1)
            r = math.dist(p0, c)
            path.segments.append(Segment("arc", p0, p1, synced, idx, line, c, sweep, r))
            cur_canon = (ze, xe)
    path.corners = find_corners(path.segments)
    return path


def _dir_at(seg: Segment, end: bool) -> tuple[float, float]:
    if seg.kind != "arc":
        d = (seg.p1[0] - seg.p0[0], seg.p1[1] - seg.p0[1])
    else:
        p = seg.p1 if end else seg.p0
        rz, rx = p[0] - seg.center[0], p[1] - seg.center[1]
        s = 1.0 if seg.sweep > 0 else -1.0
        d = (-rx * s, rz * s)   # tangent of a CCW (s > 0) or CW arc
    n = math.hypot(*d)
    return (d[0] / n, d[1] / n)


def find_corners(segs: list[Segment], min_angle_deg: float = 1.0) -> list[Corner]:
    """Tangent discontinuities between consecutive segments that join (shared end point)."""
    out = []
    for a, b in zip(segs, segs[1:]):
        if math.dist(a.p1, b.p0) > 1e-6:
            continue
        da, db = _dir_at(a, True), _dir_at(b, False)
        cosang = max(-1.0, min(1.0, da[0] * db[0] + da[1] * db[1]))
        ang = math.degrees(math.acos(cosang))
        if ang >= min_angle_deg:
            out.append(Corner(a.p1, a.canon_index, ang, (a.kind, b.kind)))
    return out


def dist_point_segment(p: tuple[float, float], seg: Segment) -> float:
    if seg.kind == "arc":
        cz, cx = seg.center
        ang = math.atan2(p[1] - cx, p[0] - cz)
        a0 = math.atan2(seg.p0[1] - cx, seg.p0[0] - cz)
        rel = (ang - a0) % (2 * math.pi) if seg.sweep > 0 else (a0 - ang) % (2 * math.pi)
        if rel <= abs(seg.sweep) + 1e-12:
            return abs(math.hypot(p[0] - cz, p[1] - cx) - seg.radius)
        return min(math.dist(p, seg.p0), math.dist(p, seg.p1))
    return dist_point_line(p, seg.p0, seg.p1)


def dist_point_line(p, a, b) -> float:
    vz, vx = b[0] - a[0], b[1] - a[1]
    ll = vz * vz + vx * vx
    if ll <= 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - a[0]) * vz + (p[1] - a[1]) * vx) / ll))
    return math.hypot(p[0] - a[0] - t * vz, p[1] - a[1] - t * vx)


def match_samples(path: CanonPath, pts, lines=None, window: int = 8, junction_mm: float = 0.5):
    """Distance of each sample to the canonical path, walking the path in order.

    The controller executes the path in order, so the matched segment only moves
    forward. When the trace's `motion.program-line` names a line the canonical path
    has segments for (rs274 echoes the N words `number_lines` writes), the walk jumps to
    that line's first segment; within a line (canned cycles such as G76) it may move
    from segment k to j > k only through junctions within `junction_mm` of the sample
    (blending never leaves a junction by more than its path tolerance). Programs
    retrace their own rapids, so without these rules a sample could be matched to a
    later segment that happens to pass through the same point.
    Returns (deviations, segment index per sample).
    """
    segs = path.segments
    if not segs:
        raise ValueError("canonical path has no motion")
    first_of_line: dict[int, list[int]] = {}
    for k, sg in enumerate(segs):
        if sg.line:
            first_of_line.setdefault(sg.line, []).append(k)
    cursor = 0
    devs: list[float] = []
    idx: list[int] = []
    for i, p in enumerate(pts):
        ln = lines[i] if lines is not None else 0
        target = cursor
        if ln and segs[cursor].line != ln and ln in first_of_line:
            nxt = [k for k in first_of_line[ln] if k >= cursor]
            if nxt:
                target = nxt[0]
        # Segments from the current one up to the first segment of the reported line:
        # motion.program-line can lead the position while a blend or a very short
        # segment is executed, so the tool may still be on an earlier segment.
        best_d, best_k = math.inf, cursor
        for k in range(max(0, cursor - 1), target + 1):
            d = dist_point_segment(p, segs[k])
            if k >= cursor and d <= best_d + 1e-7:   # ties go to the reported line
                best_d, best_k = min(d, best_d), k
            elif d < best_d:                          # blending out of the previous segment
                best_d = d
        for k in range(target + 1, min(len(segs), target + window)):
            if math.dist(p, segs[k - 1].p1) > junction_mm:
                break
            d = dist_point_segment(p, segs[k])
            if d < best_d:
                best_d, best_k = d, k
        cursor = best_k
        devs.append(best_d)
        idx.append(best_k)
    return devs, idx


def compare(path: CanonPath, trace) -> dict:
    """Deviation statistics of a trace against the canonical path."""
    segs = path.segments
    pts = [(r.z_mm, r.x_mm) for r in trace]
    devs, idx = match_samples(path, pts, [r.line for r in trace])
    max_dev = {"traverse": 0.0, "feed": 0.0, "arc": 0.0, "synced": 0.0}
    worst = None
    for i, (d, k) in enumerate(zip(devs, idx)):
        key = "synced" if segs[k].synced else segs[k].kind
        max_dev[key] = max(max_dev[key], d)
        if worst is None or d > worst[0]:
            worst = (d, i, k)
    cursor = idx[-1] if idx else 0
    ended_on_last = cursor >= len(segs) - 1

    # Corner miss: distance from each canonical corner to the trace polyline nearby.
    for c in path.corners:
        best = math.inf
        for a, b in zip(pts, pts[1:]):
            if abs(a[0] - c.point[0]) > 1.0 and abs(b[0] - c.point[0]) > 1.0:
                continue
            if abs(a[1] - c.point[1]) > 1.0 and abs(b[1] - c.point[1]) > 1.0:
                continue
            d = dist_point_line(c.point, a, b)
            if d < best:
                best = d
        c.miss_mm = best

    def corners_of(kinds):
        sel = [c for c in path.corners if c.kinds[0] in kinds and c.kinds[1] in kinds]
        return max((c.miss_mm for c in sel), default=0.0), len(sel)

    feed_corner_max, n_feed = corners_of({"feed", "arc"})
    any_corner_max, n_all = corners_of({"feed", "arc", "traverse"})
    wc = max(path.corners, key=lambda c: c.miss_mm, default=None)
    return {
        "samples": len(pts),
        "segments": len(segs),
        "corners": n_all,
        "feed_corners": n_feed,
        "path_control_calls": path.path_control,
        "ended_on_last_segment": ended_on_last,
        "max_deviation_mm": worst[0] if worst else 0.0,
        "max_deviation_by_kind_mm": max_dev,
        "worst_sample": None if worst is None else {
            "row": worst[1], "z_mm": pts[worst[1]][0], "x_mm": pts[worst[1]][1],
            "canon_index": segs[worst[2]].canon_index, "line": trace[worst[1]].line,
        },
        "max_feed_corner_miss_mm": feed_corner_max,
        "max_corner_miss_mm": any_corner_max,
        "worst_corner": None if wc is None else {
            "z_mm": wc.point[0], "x_mm": wc.point[1], "canon_index": wc.canon_index,
            "angle_deg": wc.angle_deg, "kinds": list(wc.kinds), "miss_mm": wc.miss_mm,
        },
        "corner_misses": [
            {"z_mm": c.point[0], "x_mm": c.point[1], "canon_index": c.canon_index,
             "angle_deg": round(c.angle_deg, 3), "kinds": list(c.kinds), "miss_mm": c.miss_mm}
            for c in path.corners
        ],
    }


def number_lines(text: str) -> str:
    """Prefix every block with `N<file line>` so rs274's canon output names its program line.

    N words do not change what a block does (RS274/NGC, NIST IR 6556 §3.3.2.1); `%`
    lines and blank lines are left alone. Line numbers are 1-based, as LinuxCNC's
    `motion.program-line`.
    """
    out = []
    for n, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        if not stripped or stripped.startswith("%"):
            out.append(line)
        else:
            out.append(f"N{n} " + NWORD.sub("", line))
    return "\n".join(out) + "\n"


def run_rs274(lcnc_dir: str, ini: str, tool_table: str, ngc: str, var_text: str = "") -> str:
    """Canonical calls of `ngc` from LinuxCNC's standalone interpreter (needs a LinuxCNC build).

    The ini is staged exactly as run_sim.py stages it (flattened `#INCLUDE`s), so the
    interpreter sees the same startup code, units and tool table as the live run.
    """
    import subprocess  # noqa: PLC0415
    import tempfile  # noqa: PLC0415

    from run_headless import stage_headless_ini  # noqa: PLC0415

    lcnc_dir = os.path.abspath(lcnc_dir)
    with tempfile.TemporaryDirectory(prefix="lcnc_canon_") as tmp:
        var = os.path.join(tmp, "sim.var")
        with open(var, "w", encoding="utf-8") as fh:
            fh.write(var_text)
        staged = os.path.join(tmp, "machine.ini")
        stage_headless_ini(os.path.abspath(ini), staged, display_cmd="dummy", param_file=var,
                           tool_table=os.path.abspath(tool_table))
        numbered = os.path.join(tmp, "program.ngc")
        with open(os.path.abspath(ngc), "r", encoding="utf-8") as fh:
            src = fh.read()
        with open(numbered, "w", encoding="utf-8") as fh:
            fh.write(number_lines(src))
        out = os.path.join(tmp, "out.canon")
        rip = os.path.join(lcnc_dir, "scripts", "rip-environment")
        rs274 = os.path.join(lcnc_dir, "bin", "rs274")
        cmd = (f'source "{rip}" >/dev/null 2>&1 && "{rs274}" -g -i "{staged}" -t "{os.path.abspath(tool_table)}" '
               f'-v "{var}" -n 0 "{numbered}" "{out}"')
        res = subprocess.run(["bash", "-c", cmd], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                             check=False)
        if res.returncode != 0 or not os.path.exists(out):
            raise RuntimeError(f"rs274 failed on {ngc}:\n{res.stdout}\n{res.stderr}")
        with open(out, "r", encoding="utf-8") as fh:
            return fh.read()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--canon", required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--json")
    args = ap.parse_args()
    with open(args.canon, "r", encoding="utf-8") as fh:
        path = parse_canon(fh.read())
    trace = read_trace(args.trace)
    res = compare(path, trace)
    out = json.dumps(res, indent=2)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            fh.write(out)
    summary = {k: res[k] for k in ("samples", "segments", "corners", "max_deviation_mm",
                                    "max_deviation_by_kind_mm", "max_feed_corner_miss_mm",
                                    "max_corner_miss_mm", "worst_corner", "ended_on_last_segment")}
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
