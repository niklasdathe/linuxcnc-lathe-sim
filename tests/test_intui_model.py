"""The exported model of the Intui lathe (vismach/models/intui_lathe) against the machine it stands for.

Reference: IntuiLATHE's design data, from which the values below are read (mechanics/params/spindle.yaml:
the chuck Paulimot 4031, D100; mechanics/params/tools.yaml: seven tools; mechanics/params/turret.yaml: disc
D146, tips 90 mm from the index axis). The model itself is that repository's CAD.
"""

import json
import os
import sys

import pytest

from conftest import REPO

MODEL = os.path.join(REPO, "vismach", "models", "intui_lathe")

with open(os.path.join(MODEL, "manifest.json"), encoding="utf-8") as f:
    MANIFEST = json.load(f)


sys.path.insert(0, os.path.join(REPO, "vismach"))


def vertices(group, part):
    """Points on the exact surfaces of a part, its corners among them."""
    scene = pytest.importorskip("step_scene")
    try:
        scene.program()
    except RuntimeError as e:
        pytest.skip(str(e))
    return scene.points(os.path.join(MODEL, group, part + ".step"))


def test_every_file_is_listed_and_every_listed_file_is_there():
    listed = {f"{p['group']}/{p['part']}.step" for p in MANIFEST["parts"]}
    listed |= {f"bellows/{b['part']}.step" for b in MANIFEST["bellows"]}
    there = {os.path.relpath(os.path.join(d, f), MODEL).replace(os.sep, "/")
             for d, _, files in os.walk(MODEL) for f in files if f.endswith(".step")}
    assert listed == there
    names = {f"{p['group']}/{p['part']}" for p in MANIFEST["parts"]}
    for c in MANIFEST["contacts"]:
        assert c["a"] in names and c["b"] in names, c


def test_chuck_and_jaws_stand_on_the_spindle_axis():
    chuck = vertices("spindle", "chuck")
    assert max((x * x + y * y) ** 0.5 for x, y, _ in chuck) == pytest.approx(50.0, abs=0.1)  # D100
    jaws = [vertices("spindle", f"chuck_jaw_{k}") for k in (1, 2, 3)]
    assert max(z for j in jaws for _, _, z in j) == pytest.approx(0.0, abs=1e-3)  # the frame's z = 0
    assert max(z for _, _, z in chuck) == pytest.approx(-19.5, abs=1e-3)  # jaws stand 19.5 proud


def test_the_turning_tool_reaches_the_tip_and_the_disc_has_its_size():
    axis = MANIFEST["turret"]["index_axis_x"]
    assert axis == 90.0
    r = max(((x - axis) ** 2 + y * y) ** 0.5 for x, y, _ in vertices("turret_disc", "turret_disc"))
    # Reference: IntuiLATHE mechanics/params/turret.yaml, slot lug_r 80 and lug_v -24: the outer corner of a lug
    assert r == pytest.approx((80.0**2 + 24.0**2) ** 0.5, abs=0.12)
    assert sorted(t for t in MANIFEST["turret"]["stations"] if t) == [1, 3, 4, 5, 6, 7, 8]
    # Files stand with station 1 at the work. T1 sits in station k: its corner is on the circle of the tips,
    # (k - 1) * 45 degrees further round, in the plane z = 0
    import math

    k = MANIFEST["turret"]["stations"].index(1)
    a = math.radians(180.0 + 45.0 * k)
    corner = (axis + axis * math.cos(a), axis * math.sin(a), 0.0)
    d = min(math.dist(corner, v) for v in vertices("turret_tools", f"station_{k + 1}"))
    assert d < 0.5  # nose radius of the insert (0.4) and chord of the mesh (0.1)


def test_the_machine_is_as_wide_as_the_design_says():
    # the screen on its bracket stands out to the right; the machine without it is the 793 mm of the design
    z = [z for p in MANIFEST["parts"] if not p["part"].startswith(("display", "hand_wheel", "stop_button"))
         for _, _, z in vertices(p["group"], p["part"])]
    assert max(z) - min(z) == pytest.approx(793.0, abs=1.0)  # Reference: IntuiLATHE mechanics/design/README.md, length of the machine
