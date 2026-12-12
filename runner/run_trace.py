#!/usr/bin/env python3
"""Servo-rate run traces (closed-loop verification, phase C0): file format and I/O.

Original code (proprietary, see LICENSE). Pure Python, no LinuxCNC import, so IntuiCAM-side
tools and CI replay jobs can read a recorded trace without a LinuxCNC build.

`hal/trace.hal` records one row per servo period with LinuxCNC's `sampler` and
`halsampler`; `run_sim.py --trace out.csv` converts halsampler's raw output into the
CSV below. Columns (machine coordinates, ISO 841 axes, X is a radius):

    sample        sampler sample number (consecutive; a gap is a dropped sample)
    t_s           sample * servo period, relative to the first row (machine time)
    x_mm, z_mm    joint.0.pos-fb, joint.1.pos-fb
    spindle_revs  spindle.0.revs (encoder position, revolutions)
    spindle_deg   spindle angle in [0, 360), from spindle_revs
    spindle_rpm   spindle.0.speed-out (commanded, signed)
    vel_mm_s      motion.current-vel
    tool          iocontrol.0.tool-number
    line          motion.program-line
    motion_type   motion.motion-type (1 traverse, 2 feed, 3 arc, 4 tool change, 5 probe)
    in_position   motion.in-position
"""

from __future__ import annotations

import csv
import math
import os
import re
from dataclasses import dataclass

# FIFO rows between the realtime sampler and halsampler: 16 s of headroom at 1 kHz.
TRACE_DEPTH = 16384

RAW_COLUMNS = ("x_mm", "z_mm", "spindle_revs", "spindle_rpm", "vel_mm_s", "tool", "line", "motion_type", "in_position")
CSV_COLUMNS = ("sample", "t_s", "x_mm", "z_mm", "spindle_revs", "spindle_deg", "spindle_rpm", "vel_mm_s",
               "tool", "line", "motion_type", "in_position")


@dataclass
class TraceRow:
    sample: int
    t_s: float
    x_mm: float
    z_mm: float
    spindle_revs: float
    spindle_deg: float
    spindle_rpm: float
    vel_mm_s: float
    tool: int
    line: int
    motion_type: int
    in_position: int


def servo_period_s(ini_path: str) -> float:
    """[EMCMOT]SERVO_PERIOD (ns) of a flattened ini, in seconds."""
    sec = None
    with open(ini_path, "r", encoding="utf-8") as fh:
        for raw in fh:
            line = raw.split("#", 1)[0].strip()
            m = re.match(r"\[(.+)\]$", line)
            if m:
                sec = m.group(1)
            elif sec == "EMCMOT" and "=" in line:
                k, v = line.split("=", 1)
                if k.strip() == "SERVO_PERIOD":
                    return float(v) * 1e-9
    raise ValueError(f"no [EMCMOT]SERVO_PERIOD in {ini_path}")


def convert_raw_trace(raw_path: str, csv_path: str, unit_mm: float = 1.0, period_s: float = 1e-3) -> dict:
    """halsampler `-t` output -> CSV. Returns rows, dropped samples (gaps) and overrun lines."""
    rows = dropped = overrun_lines = 0
    first = prev = None
    os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
    with open(raw_path, "r", encoding="utf-8") as src, open(csv_path, "w", encoding="utf-8", newline="") as dst:
        w = csv.writer(dst)
        w.writerow(CSV_COLUMNS)
        for line in src:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "overrun":
                overrun_lines += 1
                continue
            if len(parts) != 1 + len(RAW_COLUMNS):
                continue  # a line cut off when halsampler was stopped
            n = int(parts[0])
            if first is None:
                first = n
            elif n != prev + 1:
                dropped += max(0, n - prev - 1)
            prev = n
            x, z, revs, rpm, vel = (float(v) for v in parts[1:6])
            tool, pline, mtype, inpos = (int(v) for v in parts[6:10])
            deg = (revs * 360.0) % 360.0
            w.writerow([n, f"{(n - first) * period_s:.3f}", f"{x * unit_mm:.6f}", f"{z * unit_mm:.6f}",
                        f"{revs:.6f}", f"{deg:.4f}", f"{rpm:.3f}", f"{vel * unit_mm:.6f}",
                        tool, pline, mtype, inpos])
            rows += 1
    return {"rows": rows, "dropped": dropped, "overrun_lines": overrun_lines}


def read_trace(path: str) -> list[TraceRow]:
    """Read a trace CSV (plain or `.gz`)."""
    if path.endswith(".gz"):
        import gzip  # noqa: PLC0415

        fh = gzip.open(path, "rt", encoding="utf-8", newline="")
    else:
        fh = open(path, "r", encoding="utf-8", newline="")
    out: list[TraceRow] = []
    with fh:
        r = csv.DictReader(fh)
        for d in r:
            out.append(TraceRow(
                sample=int(d["sample"]), t_s=float(d["t_s"]), x_mm=float(d["x_mm"]), z_mm=float(d["z_mm"]),
                spindle_revs=float(d["spindle_revs"]), spindle_deg=float(d["spindle_deg"]),
                spindle_rpm=float(d["spindle_rpm"]), vel_mm_s=float(d["vel_mm_s"]), tool=int(d["tool"]),
                line=int(d["line"]), motion_type=int(d["motion_type"]), in_position=int(d["in_position"]),
            ))
    return out


def spindle_deg(revs: float) -> float:
    return math.fmod(revs * 360.0, 360.0) % 360.0
