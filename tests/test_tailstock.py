"""The Intui lathe's tailstock: its place as an input, and the turret running into it (`hal/tailstock.py`).

References: IntuiLATHE's solids in vismach/models/intui_lathe, which are that repository's CAD, for every size
in [TAILSTOCK] of machine.inc; closed-form distances of circles and lengths; LinuxCNC's motion(9) for
`joint.N.amp-fault-in`, which switches the machine off. IntuiLATHE mechanics/params/tailstock.yaml: head from
190 to 440, quill 4 to 32 mm out.
"""

from __future__ import annotations

import math
import os
import sys

import pytest

from conftest import REPO
from helpers import read_inc_values
from run_headless import Operator
from test_intui_model import MANIFEST, vertices

sys.path.insert(0, os.path.join(REPO, "hal"))
import tailstock as ts  # noqa: E402

INC = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))
T = ts.Tailstock.from_ini(lambda s, k: INC.get((s, k)))
PARKED = (T.parked, T.quill_back)


def span(points, axis):
    values = [p[axis] for p in points]
    return min(values), max(values)


def test_sizes_are_those_of_the_solids():
    # Reference: the exported CAD, z from the jaws' front; the files have the tailstock parked, its quill back.
    on_scale = T.jaw_face
    head = vertices("tailstock", "tailstock")
    front, _ = span(head, 2)
    assert front + on_scale == pytest.approx(T.parked, abs=0.01)
    quill = vertices("tailstock", "tailstock_quill")
    assert front - span(quill, 2)[0] == pytest.approx(T.quill_back, abs=0.01)
    assert max(abs(v) for v in span(quill, 0)) == pytest.approx(T.quill_d / 2.0, abs=0.05)
    # towards the turret there is only the round head: its first plates, then the wider last one
    toward = lambda a, b: max(x for x, _, z in head if a <= z - front <= b)  # noqa: E731
    assert toward(0.0, 59.0) == pytest.approx(T.head_d / 2.0, abs=0.05)
    assert toward(T.rear_from, T.head_l) == pytest.approx(T.rear_d / 2.0, abs=0.05)
    # the slide's edge passes the column just below the head
    lip = vertices("cross_slide_x", "x_lip")
    low, high = span(lip, 1)
    assert max(x for x, y, _ in head if low - 2.0 < y < high + 3.0) == pytest.approx(-T.column, abs=0.01)

    assert MANIFEST["turret"]["index_axis_x"] == T.index_x
    disc = [p for p in vertices("turret_disc", "turret_disc") if (p[0] - T.index_x) ** 2 + p[1] ** 2 > 65.0**2]
    assert span(disc, 2) == pytest.approx((T.disc_front, T.disc_back), abs=0.05)
    # its lugs behind the shanks are flat towards the spindle axis, the furthest it reaches at a working station
    assert T.lug_reach == pytest.approx(max(reach(k) for k in range(8)), abs=0.05)
    # hollowed in front of the quill: no corner of the lugs meets it before the bottom of the hollow does
    quill = T.quill_d / 2.0
    meets = max(x + math.sqrt(quill**2 - y**2) for k in range(8) for x, y in towards(k) if abs(y) < quill)
    assert T.lug_hollow - 1.0 < meets - quill <= T.lug_hollow
    assert T.disc_d / 2.0 == pytest.approx(max(reach(k, T.lug_back + 0.05) for k in range(8)), abs=0.05)
    assert span(lip, 0)[0] == pytest.approx(T.index_x - T.slide_reach, abs=0.01)
    assert span(lip, 2) == pytest.approx((T.slide_front, T.slide_back), abs=0.01)


def towards(station: int, beyond: float = 0.0) -> list[tuple[float, float]]:
    """The disc's corners with a station at work: how far from the index axis towards the spindle axis, and how
    far beside it; only what lies behind `beyond`."""
    turn = math.radians(MANIFEST["turret"]["station_deg"] * station)
    out = []
    for px, py, pz in vertices("turret_disc", "turret_disc"):
        if pz > beyond:
            dx = px - T.index_x
            out.append((py * math.sin(turn) - dx * math.cos(turn), dx * math.sin(turn) + py * math.cos(turn)))
    return out


def reach(station: int, beyond: float = 0.0) -> float:
    """How far the disc reaches from the index axis towards a quill 35 wide."""
    return max((x for x, y in towards(station, beyond) if abs(y) <= T.quill_d / 2.0), default=0.0)


def test_two_stops_in_a_row_are_both_answered():
    # Reference: none outside, a regression test: on a slow computer the status never shows the run between them.
    op = Operator(os.devnull)
    assert op.new_stop(True, 3)
    assert not op.new_stop(True, 3)  # the answer is not in the status yet
    assert op.new_stop(True, 6)
    assert not op.new_stop(False, 7)
    assert op.new_stop(True, 6)


def test_room_is_the_distance_along_the_rail():
    # Closed form. Machine Z -20 puts the tool plane 80 mm in front of the jaws, 154.5 on the scale: the disc
    # ends at 192.5 and the slide behind it at 314.5.
    z = T.jaw_z + 80.0
    assert T.room(0.0, z, 200.0, 6.0) == pytest.approx(200.0 - 6.0 - 192.5)
    # run out it overlaps, least across: the hollow of the lugs is 16 mm from the axis, the quill's edge 17.5
    assert T.room(0.0, z, 200.0, 23.0) == pytest.approx(16.0 - 17.5)
    # and 2 mm further out it is free (IntuiLATHE turret.yaml: the quill passes from a radius of 2 mm on)
    assert T.room(2.0, z, 200.0, 23.0) == pytest.approx(0.5)
    # tip 40 mm out: the disc's edge is at 50, beside the head, 50 - 39 and 50 - 34 from it, 50 - 17.5 from the quill
    assert T.room(40.0, z, 180.0, 23.0) == pytest.approx(50.0 - 34.0)
    assert T.room(40.0, z, 130.0, 4.0) == pytest.approx(50.0 - 39.0)
    # a drill stands on the axis at X -32: the slide's edge, 90 - 65 mm from the axis at X 0, stays 29 mm beside the column
    assert T.room(-32.0, z, *PARKED) == pytest.approx(440.0 - 314.5)
    assert T.room(-32.0, z, 310.0, 4.0) == pytest.approx(90.0 - 32.0 - 65.0 + 36.0)
    assert T.room(0.0, z, 310.0, 4.0) == pytest.approx(90.0 - 65.0 + 36.0)


def test_parked_is_clear_of_the_turret_wherever_it_goes():
    # Reference: the solids (moved in 3D by IntuiCAM's `tailstock_place` test, a drill at work included): since the
    # sheet over the X slide ends 25 mm from the axis, nothing on the slide reaches the parked tailstock.
    zs = [T.jaw_z + 2.5 + k for k in range(259)]
    assert min(T.room(x, z, *PARKED) for x in (-32.0, 0.0, 20.0, 60.0) for z in zs) >= 2.0



PROGRAM = """(TAILSTOCK MUST STAND AT 440. ON ITS SCALE, QUILL BACK)
(CHECK, THEN CYCLE START)
M00
G97 S500 M03
M05
(STATION 6: TAKE OUT T16 DRILL)
M00
N10 M05
(SLIDE THE TAILSTOCK TO 244. ON ITS SCALE AND CLAMP IT)
(RUN THE TAILSTOCK CENTRE INTO THE CENTRE HOLE, THEN CYCLE START)
N20 M00
G01 X20. F0.1
M05
(BACK THE TAILSTOCK CENTRE OFF CLEAR OF THE PART)
(SLIDE THE TAILSTOCK BACK TO 440. ON ITS SCALE, THEN CYCLE START)
M0
M02
"""


def test_orders_at_the_stops():
    # Reference: none outside; the words are IntuiCAM's (`intuicam-post`), whose tests hold them.
    assert ts.orders(PROGRAM) == [(440.0, False), None, (244.0, True), (440.0, False), None]
    assert ts.orders("(M00)\nM05\nM03\nG0 X10 M0\nM20\nM30\n") == [None, None]
    # a program that ends for the lid asks in messages before its end
    asks = "M05\n(MSG, SLIDE THE TAILSTOCK TO 244. ON ITS SCALE AND CLAMP IT)\n(MSG, RUN THE TAILSTOCK CENTRE INTO THE CENTRE HOLE)\n"
    assert ts.orders(asks + "(MSG, SHUT THE LID)\nM02\nO1 endif\nM2\n") == [(244.0, True), None]


SIGNALS = ("tailstock.room", "tailstock.fault", "tailstock.position")


def test_live_the_machine_goes_off_when_the_turret_meets_the_tailstock(sim):
    # Closed form: at X 10 the disc's edge is 20 mm from the spindle axis, outside the quill (17.5) and inside the
    # head (34). The head at 300 is met with the tool plane at 262 on the scale, machine Z 87.5.
    ngc = "G21 G18 G90 G8 G94 G54\nG53 G0 X60\nG0 X10\nG1 Z120 F1500\nM2\n"
    pins = {"tailstock.position": "300"}
    r = sim("intui-lathe", ngc, signals=SIGNALS, pins=pins)
    assert not r["ok"]
    assert any("into the tailstock" in e for e in r["errors"]), r["errors"]
    assert max(r["series"]["z"]) == pytest.approx(87.5, abs=1.5)  # 25 mm/s, seen within some 50 ms
    # parked it is out of the way
    r = sim("intui-lathe", ngc, signals=SIGNALS)
    assert r["ok"], r["errors"]
    assert max(r["series"]["z"]) == pytest.approx(120.0, abs=0.01)


def test_live_the_stops_of_a_program_move_it(sim):
    # The same way back is free while the program has the tailstock parked, and not after it is slid to 300.
    go = "G53 G0 X60\nG0 X10\nG1 Z{} F3000\n"
    free = PROGRAM.replace("G97 S500 M03\n", "G21 G18 G90 G8 G94 G54\n" + go.format(120) + "G0 Z0\n")
    r = sim("intui-lathe", free.replace("G01 X20. F0.1\n", "G1 X20\n"), signals=SIGNALS)
    assert r["ok"], r["errors"]
    seen = [p for p in r["series"]["sig"]["tailstock.position"] if p]
    assert [p for k, p in enumerate(seen) if k == 0 or p != seen[k - 1]] == [440.0, 244.0, 440.0]
    r = sim("intui-lathe", free.replace("G01 X20. F0.1\n", "G1 Z120\n"), signals=SIGNALS)
    assert not r["ok"] and any("into the tailstock" in e for e in r["errors"]), r["errors"]
