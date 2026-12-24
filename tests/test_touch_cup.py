"""The simulated touch switch with a cup in the chuck (hal/touch_cup_sim.py)."""

from __future__ import annotations

import json
import math
import os
import sys

import pytest

from conftest import REPO
from helpers import last_debug_numbers
from test_probe import run_sim_cli

sys.path.insert(0, os.path.join(REPO, "hal"))
from touch_cup_sim import TouchCup  # noqa: E402

CUP = {"outside": 26.0, "bore": 18.0, "depth": 10.0, "free": 23.0, "front": 0.0}
TAN30 = math.tan(math.radians(30))


def edge(cup, tool, start, step, line=0):
    """Goes from `start` (x, z) along `step` until the switch closes, then halves the last step."""
    x, z = start
    n = 0
    while not cup.closed(x, z, tool, line):
        x, z, n = x + step[0], z + step[1], n + 1
        assert n < 1000
    lo, hi = -1.0, 0.0
    for _ in range(40):
        m = (lo + hi) / 2
        lo, hi = (lo, m) if cup.closed(x + m * step[0], z + m * step[1], tool, line) else (m, hi)
    return x + hi * step[0], z + hi * step[1]


@pytest.mark.parametrize("shape, start, step, x, z", [
    # Reference: plane geometry. The tip meets the wall it moves to: outside radius 13, bore radius 9, rim z 0
    (["outside"], (16, -3), (-0.05, 0), 13, None), (["outside"], (11, 2), (0, -0.05), None, 0),
    (["blade", 2.0], (16, -3), (-0.05, 0), 13, None), (["blade", 2.0], (11, 2), (0, -0.05), None, 0),
    (["bar", 10.0], (8, -5), (0.05, 0), 9, None), (["bar", 10.0], (11, 2), (0, -0.05), None, 0),
    # the side of a drill of 10.2 mm: radii add up; its point stands on the rim
    (["drill", 10.2, 130.0], (20, -8), (-0.05, 0), 18.1, None), (["drill", 10.2, 130.0], (11, 2), (0, -0.05), None, 0),
    # the flank of a 60 degree tooth that stands 0.3 past the rim's edge meets the edge 0.3 tan 30 before the tip gets there
    (["thread"], (16, -3), (-0.05, 0), 13, None), (["thread"], (12.7, 2), (0, -0.05), None, 0.3 * TAN30),
    (["thread_bar", 8.0, 1.35, 1.6], (8, -5), (0.05, 0), 9, None), (["thread_bar", 8.0, 1.35, 1.6], (9.3, 3), (0, -0.05), None, 0.3 * TAN30),
])
def test_switch_closes_where_the_tool_touches(shape, start, step, x, z):
    off = (0.37, -1.2)
    zero = (0.5, -40.0)
    for line, beside in ((1, 0.08), (99, -0.08)):              # the chuck turned half round: the other side
        cup = TouchCup({"cup": CUP, "zero": zero, "beside": 0.08, "turn_line": 50, "tools": {"3": {"x": off[0], "z": off[1], "shape": shape}}})
        shift = (zero[0] + off[0], zero[1] + off[1])
        got = edge(cup, 3, (start[0] + shift[0], start[1] + shift[1]), step, line)
        if x is not None:
            assert got[0] - shift[0] == pytest.approx(x + beside, abs=1e-6)
        else:
            assert got[1] - shift[1] == pytest.approx(z + (0 if z == 0 else (beside if shape[0] == "thread" else -beside) * TAN30), abs=1e-6)
    assert not cup.closed(0, 0, 4)                             # a tool it does not know


def test_g38_2_stops_at_the_cup(lcnc, tmp_path):
    # Reference: LinuxCNC docs, G38.x: #5061 is the trip point in work coordinates. T1's table offset is 0; its true offset is
    # 0.25, so it touches radius 13 where the controller shows 13.25. 60 mm/min and a few ms of polling: 0.01 mm
    cfg = tmp_path / "cup.json"
    cfg.write_text(json.dumps({"cup": CUP, "zero": [0, -40], "tools": {"1": {"x": 0.25, "z": 0, "shape": ["outside"]}}}))
    ngc = "G21 G18 G90 G94 G8 G54\nG53 G0 X60\nT1 M6\nG49\nG0 X16 Z3\nG1 Z-3 F300\nG38.2 X12 F60\n(DEBUG, PROBE_RESULT #5061 #5063 #5070)\nG0 X16\nM2\n"
    res = run_sim_cli(lcnc, "intui-lathe", ngc, tmp_path, "--touch-cup", str(cfg), g54=(0.0, -40.0))
    assert res["ok"], res
    x, z, ok = last_debug_numbers(res["messages"])
    assert ok == 1.0
    assert z == pytest.approx(-3.0, abs=1e-3)
    assert x == pytest.approx(13.25, abs=0.01)
