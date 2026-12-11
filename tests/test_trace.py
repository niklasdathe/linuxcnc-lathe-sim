"""Servo-rate run trace (closed-loop verification phase C0, IntuiCAM docs/plans/closed-loop-verification.md).

Static tests check the trace format and the canonical-path geometry against closed
forms; replay tests check the recorded traces in tests/reference/linuxcnc/ without a
LinuxCNC build; live tests record new runs and hold them against LinuxCNC's own
canonical path (`rs274`).
"""

from __future__ import annotations

import gzip
import json
import math
import os
import subprocess
import sys

import pytest

from conftest import MACHINES, REPO

sys.path.insert(0, os.path.join(REPO, "runner"))
from run_trace import CSV_COLUMNS, convert_raw_trace, read_trace  # noqa: E402
from trace_check import compare, dist_point_segment, parse_canon, run_rs274  # noqa: E402

REF = os.path.join(REPO, "tests", "reference", "linuxcnc")
NC = os.path.join(REPO, "nc_files")

# (name, program, machine id, tool table) -- the six C0 programs of the plan.
PROGRAMS = [
    ("01_facing_and_od_turn", "01_facing_and_od_turn.ngc", "modulathe-v2", "configs/modulathe_v2/tool.tbl"),
    ("02_g76_threading", "02_g76_threading.ngc", "modulathe-v2", "configs/modulathe_v2/tool.tbl"),
    ("03_multi_setup_g54_g55", "03_multi_setup_g54_g55.ngc", "modulathe-v2", "configs/modulathe_v2/tool.tbl"),
    ("collar_shaft_bench", "intuicam/collar_shaft_bench.ngc", "bench-linuxcnc",
     "nc_files/intuicam/collar_shaft_bench.tbl"),
    ("collar_shaft_modulathe_thread_arcs", "intuicam/collar_shaft_modulathe_thread_arcs.ngc", "modulathe-v2",
     "nc_files/intuicam/collar_shaft_modulathe_thread_arcs.tbl"),
    ("threaded_sleeve_modulathe_g76", "intuicam/threaded_sleeve_modulathe_g76.ngc", "modulathe-v2",
     "nc_files/intuicam/threaded_sleeve_modulathe_g76.tbl"),
]
IDS = [p[0] for p in PROGRAMS]

# Path tolerance the gate programs set (G64 P, mm) and the measurement allowance on top
# of it (plan §C0: every sample within P + 1 µm of the canonical path).
P_TOL = 0.001
ALLOW = 0.001


def with_path_tolerance(text: str, p: float = P_TOL) -> str:
    """Insert `G64 P<p>` (LinuxCNC G-code reference, "G64 Path Blending") before the first motion block."""
    out, done = [], False
    for line in text.splitlines():
        stripped = line.strip()
        if not done and stripped and stripped[0] not in "%(;" :
            out.append(f"G64 P{p:g}")
            done = True
        out.append(line)
    return "\n".join(out) + "\n"


def run_traced(lcnc, tmp_path, name, ngc_text, mid, tbl, override="100"):
    prog = tmp_path / f"{name}.ngc"
    prog.write_text(ngc_text)
    csv_path = tmp_path / f"{name}.csv"
    out = subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
         "--ini", os.path.join(REPO, MACHINES[mid]["ini"]), "--ngc", str(prog),
         "--tool-table", os.path.join(REPO, tbl), "--g54-x", "0", "--g54-z", "0",
         "--feed-override", override, "--timeout", "900", "--trace", str(csv_path)],
        capture_output=True, text=True, check=False,
    )
    res = json.loads(out.stdout)
    assert res["ok"], res["errors"]
    return res, read_trace(str(csv_path))


# --------------------------------------------------------------------------- static


def test_raw_trace_conversion_counts_gaps_and_overruns(tmp_path):
    # Reference: halsampler `-t` output format (LinuxCNC hal/components/sampler_usr.c:
    # "<sample> <v0> ... " per line, "overrun" lines on FIFO overflow), written by hand.
    raw = tmp_path / "t.raw"
    raw.write_text(
        "7 1.000000 -2.000000 0.250000 600.000000 0.000000 1 12 2 0 \n"
        "8 1.000000 -2.000000 0.500000 600.000000 0.000000 1 12 2 0 \n"
        "overrun\n"
        "11 1.000000 -2.000000 1.250000 600.000000 0.000000 1 13 2 1 \n"
        "12 1.0000\n"  # cut off when halsampler stopped
    )
    info = convert_raw_trace(str(raw), str(tmp_path / "t.csv"), 1.0, 0.001)
    assert info == {"rows": 3, "dropped": 2, "overrun_lines": 1}
    rows = read_trace(str(tmp_path / "t.csv"))
    assert [r.sample for r in rows] == [7, 8, 11]
    assert [r.t_s for r in rows] == [0.0, 0.001, 0.004]            # (n - first) * period
    assert [r.spindle_deg for r in rows] == [90.0, 180.0, 90.0]    # revs * 360 mod 360
    assert rows[2].line == 13 and rows[2].in_position == 1 and rows[0].tool == 1


def test_canonical_arc_direction_and_distance():
    # Reference: closed form. ARC_FEED in the XZ plane takes (Z end, X end, Z centre,
    # X centre, rotation): NIST IR 6556 §4.3.5.1 / LinuxCNC canon.hh (first axis Z, second
    # X for CANON_PLANE_XZ); rotation > 0 is counter-clockwise in the (first, second) plane.
    # Start (Z0, X10), centre (Z-10, X10), end (Z-10, X0): CCW sweeps 270°, CW sweeps 90°.
    text = ("  1 N..... STRAIGHT_FEED(10.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000)\n"
            "  2 N..... ARC_FEED(-10.0000, 0.0000, -10.0000, 10.0000, {r}, 0.0000, 0.0000, 0.0000, 0.0000)\n")
    cw = parse_canon(text.format(r=-1), start=(0.0, 10.0)).segments[-1]
    ccw = parse_canon(text.format(r=1), start=(0.0, 10.0)).segments[-1]
    assert cw.sweep == pytest.approx(-math.pi / 2) and ccw.sweep == pytest.approx(3 * math.pi / 2)
    assert cw.length() == pytest.approx(10 * math.pi / 2) and ccw.length() == pytest.approx(30 * math.pi / 2)
    a = math.radians(-45)
    on_cw = (-10 + 10 * math.cos(a), 10 + 10 * math.sin(a))
    assert dist_point_segment(on_cw, cw) == pytest.approx(0.0, abs=1e-12)
    # not on the 270° CCW arc: nearest is an end point, |(7.07-10, -7.07+10)| = 4.142 (closed form)
    assert dist_point_segment(on_cw, ccw) == pytest.approx(10 * math.sqrt(2 - math.sqrt(2)), abs=1e-9)
    # a point 0.5 mm outside the CCW arc at 90°: distance 0.5
    assert dist_point_segment((-10.0, 20.5), ccw) == pytest.approx(0.5)


def test_corners_and_tool_offsets_from_canon():
    # Reference: closed form on a hand-written canon (90° shoulder, collinear joint,
    # 45° chamfer). USE_TOOL_LENGTH_OFFSET(x y z, ...) shifts the machine path by (z, x).
    text = ("  1 N..... USE_TOOL_LENGTH_OFFSET(0.5000 0.0000 -2.0000, 0 0 0, 0 0 0)\n"
            "  2 N..... STRAIGHT_FEED(5.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000)\n"
            "  3 N..... STRAIGHT_FEED(5.0000, 0.0000, -5.0000, 0.0000, 0.0000, 0.0000)\n"
            "  4 N..... STRAIGHT_FEED(5.0000, 0.0000, -10.0000, 0.0000, 0.0000, 0.0000)\n"
            "  5 N..... STRAIGHT_FEED(8.0000, 0.0000, -10.0000, 0.0000, 0.0000, 0.0000)\n"
            "  6 N..... STRAIGHT_FEED(9.0000, 0.0000, -11.0000, 0.0000, 0.0000, 0.0000)\n")
    path = parse_canon(text)  # starts at canonical (0, 0) = machine (-2, 0.5)
    assert path.segments[0].p1 == (-2.0, 5.5)
    assert [round(c.angle_deg, 6) for c in path.corners] == [90.0, 90.0, 45.0]
    assert [c.point for c in path.corners] == [(-2.0, 5.5), (-12.0, 5.5), (-12.0, 8.5)]


# --------------------------------------------------------------------------- replay


def _ref_trace(name):
    return read_trace(os.path.join(REF, f"{name}.trace.csv.gz"))


def _ref_canon(name):
    with open(os.path.join(REF, f"{name}.canon"), "r", encoding="utf-8") as fh:
        return parse_canon(fh.read())


@pytest.mark.parametrize("name", ["01_facing_and_od_turn_g64p0.001", "02_g76_threading_g64p0.001"])
def test_recorded_trace_stays_on_canonical_path(name):
    # Reference: LinuxCNC's own canonical path (rs274 output recorded beside the trace,
    # tests/reference/linuxcnc/SOURCE.md) and the G64 P0.001 tolerance the program sets.
    res = compare(_ref_canon(name), _ref_trace(name))
    assert res["ended_on_last_segment"]
    assert res["max_deviation_mm"] <= P_TOL + ALLOW, res["worst_sample"]
    assert res["max_corner_miss_mm"] <= P_TOL + ALLOW, res["worst_corner"]


def test_recorded_default_g64_trace_rounds_corners_by_more_than_1um():
    # Reference: rs274 canonical path; recorded run of nc_files/01 at 100 % feed in plain
    # G64 (no P). Documents the size of the known problem (IntuiCAM#228):
    # the finishing corner at Z-18 / X(r)12 is missed by about 25 µm.
    res = compare(_ref_canon("01_facing_and_od_turn"), _ref_trace("01_facing_and_od_turn_default"))
    assert res["max_feed_corner_miss_mm"] > 0.020
    wc = res["worst_corner"]
    assert (wc["z_mm"], wc["x_mm"]) == (-18.0, 12.0)


# --------------------------------------------------------------------------- live


@pytest.mark.parametrize("name,ngc,mid,tbl", PROGRAMS, ids=IDS)
def test_rs274_canon_matches_recorded_reference(lcnc, name, ngc, mid, tbl):
    # Reference: the canon recorded at LinuxCNC f6d2c4e (SOURCE.md); a difference means
    # the interpreter changed and the recorded traces must be re-recorded.
    got = run_rs274(lcnc, os.path.join(REPO, MACHINES[mid]["ini"]), os.path.join(REPO, tbl), os.path.join(NC, ngc))
    with open(os.path.join(REF, f"{name}.canon"), "r", encoding="utf-8") as fh:
        assert got == fh.read()


@pytest.mark.parametrize("name,ngc,mid,tbl", PROGRAMS, ids=IDS)
def test_live_trace_stays_on_canonical_path_with_g64_p(lcnc, tmp_path, name, ngc, mid, tbl):
    # Reference: LinuxCNC's canonical path (rs274) for the same program, ini and tool
    # table, and the G64 P0.001 path tolerance inserted into the program (plan §C0 gate:
    # every sample within P + 1 µm; every corner passed within P + 1 µm). No dropped
    # samples: consecutive sample numbers, no FIFO overrun, rows = machine time / period.
    with open(os.path.join(NC, ngc), "r", encoding="utf-8") as fh:
        text = with_path_tolerance(fh.read())
    res, trace = run_traced(lcnc, tmp_path, name, text, mid, tbl)
    assert res["trace_dropped"] == 0 and res["trace_overruns"] == 0
    assert res["servo_period_s"] == pytest.approx(0.001)
    assert res["trace_rows"] == len(trace)
    assert res["trace_rows"] * res["servo_period_s"] == pytest.approx(res["program_elapsed_s"], rel=0.02, abs=0.1)
    staged = tmp_path / "canon.ngc"
    staged.write_text(text)
    path = parse_canon(run_rs274(lcnc, os.path.join(REPO, MACHINES[mid]["ini"]), os.path.join(REPO, tbl), str(staged)))
    assert any("CANON_CONTINUOUS" in c and "0.0010" in c for c in path.path_control), path.path_control
    out = compare(path, trace)
    assert out["ended_on_last_segment"]
    assert out["max_deviation_mm"] <= P_TOL + ALLOW, out["worst_sample"]
    assert out["max_corner_miss_mm"] <= P_TOL + ALLOW, out["worst_corner"]
    # tool column follows the program's tool changes, line column the program lines
    order: list[int] = []
    for r in trace:
        if r.tool and r.tool not in order:
            order.append(r.tool)
    assert order == res["tools_seen"]
    assert max(r.line for r in trace) <= len(text.splitlines())


def test_live_plain_g64_rounds_corners_beyond_1um(lcnc, tmp_path):
    # Reference: LinuxCNC G-code reference, "G64 Path Blending": without P the planner
    # keeps "the best speed possible, no matter how far away from the programmed point
    # you end up"; rs274 canonical path. nc_files/01 sets no path mode, so its finishing
    # corner is cut by about 25 µm at 100 % feed. This is why every program run for
    # verification must set G64 P (IntuiCAM posts G64 P0.001 since IntuiCAM#228).
    name, ngc, mid, tbl = PROGRAMS[0]
    with open(os.path.join(NC, ngc), "r", encoding="utf-8") as fh:
        text = fh.read()
    _res, trace = run_traced(lcnc, tmp_path, name, text, mid, tbl, override="1.0")
    out = compare(_ref_canon(name), trace)
    assert out["max_feed_corner_miss_mm"] > 0.020, out["worst_corner"]
    assert out["max_deviation_mm"] < 0.050  # bounded by velocity/acceleration, not runaway


def test_csv_header_is_the_documented_contract():
    # Reference: column list documented in hal/trace.hal and runner/run_trace.py (consumed
    # by IntuiCAM's closed-loop phase C1).
    assert CSV_COLUMNS == ("sample", "t_s", "x_mm", "z_mm", "spindle_revs", "spindle_deg", "spindle_rpm",
                           "vel_mm_s", "tool", "line", "motion_type", "in_position")
    assert gzip  # noqa: B018  (gz traces are read by read_trace)
