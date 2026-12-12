"""Vismach pose read-back (closed-loop verification phase C1, IntuiCAM
docs/plans/closed-loop-verification.md).

`runner/vismach_poses.py` runs LinuxCNC's own `vismach.py` on the ModuLathe v2 scene and
writes where the tool tip and marked corners of each group end up. IntuiCAM holds its
machine twin against that output. These tests check the read-back itself against what
the scene declares (`vismach/modulathe_v2_gui.py`): machine zero is the tool tip, the
static and tailstock groups stand still, the carriage moves in Z, the cross slide in X and
Z, the spindle group turns about the spindle axis by 360° per revolution, and everything
on the headstock side sits `STOCK_STICKOUT` mm towards -Z of the STL frame.

They need an X display (Xvfb), PyOpenGL with GLFW or GLUT, and LinuxCNC's `vismach.py`
(`$LINUXCNC_DIR/lib/python/vismach.py`, or `VISMACH_PY`); without them they skip.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys

import pytest

from conftest import REPO

REF = os.path.join(REPO, "tests", "reference", "linuxcnc")
TOL = 1e-3  # mm; OpenGL's matrix stack is single precision


def vismach_py():
    explicit = os.environ.get("VISMACH_PY")
    if explicit:
        return explicit
    d = os.environ.get("LINUXCNC_DIR")
    return os.path.join(d, "lib", "python", "vismach.py") if d else None


@pytest.fixture(scope="module")
def poses(tmp_path_factory):
    path = vismach_py()
    if not path or not os.path.isfile(path):
        pytest.skip("no vismach.py: set LINUXCNC_DIR or VISMACH_PY")
    if not os.environ.get("DISPLAY"):
        pytest.skip("no X display: set DISPLAY (Xvfb)")
    try:
        import OpenGL.GL  # noqa: F401
    except ImportError:
        pytest.skip("PyOpenGL is not installed")
    out = tmp_path_factory.mktemp("vismach") / "poses.json"
    trace = os.path.join(REF, "01_facing_and_od_turn_g64p0.001.trace.csv.gz")
    subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "vismach_poses.py"), "--vismach", path,
         "--trace", trace, "--rows", "10", "--out", str(out)],
        check=True, timeout=600,
    )
    with open(out, encoding="utf-8") as f:
        return json.load(f)


def close(a, b, tol=TOL):
    return math.dist(a, b) <= tol


def test_tool_tip_is_the_machine_position(poses):
    assert len(poses["poses"]) == 30
    for p in poses["poses"]:
        assert close(p["tooltip"], [p["x_pos"], 0.0, p["z_pos"]]), p


def test_groups_move_as_the_scene_declares(poses):
    s = poses["stock_stickout_mm"]
    for m in poses["markers"]:
        x0, y0, z0 = m["stl_point"]
        for p in poses["poses"]:
            got = p["markers"][m["name"]]
            g = m["group"]
            if g in ("static", "tailstock"):
                want = [x0, y0, z0 - s]
            elif g == "carriage_z":
                want = [x0, y0, z0 + p["z_pos"]]
            elif g == "cross_slide_x":
                want = [x0 + p["x_pos"], y0, z0 + p["z_pos"]]
            else:  # spindle: counter-clockwise about +Z, 360 degrees per revolution
                a = 2.0 * math.pi * p["spindle_rev"]
                want = [x0 * math.cos(a) - y0 * math.sin(a), x0 * math.sin(a) + y0 * math.cos(a), z0 - s]
            # the spindle angle passes through a single-precision glRotatef: allow its
            # rounding (half an ulp of the angle in degrees) at the marker's radius
            tol = TOL
            if g == "spindle":
                deg = abs(360.0 * p["spindle_rev"])
                tol += math.radians(deg * 2.0**-24) * math.hypot(x0, y0)
            assert close(got, want, tol), (m["name"], p["x_pos"], p["z_pos"], p["spindle_rev"], got, want)
