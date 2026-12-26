"""Manual machining with the hand wheel of the Intui lathe and its safe mode (`hal/hand_wheel.py`).

References: closed-form lengths from [WHEEL] and [TAILSTOCK] of machine.inc and hal/intui_tools.json, whose sizes are IntuiLATHE's;
Kienzle's law (VDI-Z 94, 1952) and the beam formulas of the Euler-Bernoulli theory; LinuxCNC's motion(9) for wheel jogging,
`feed-inhibit` and `jog-stop-immediate`. The limits themselves (depth, feed, shares) are our own choice: for them these are regression tests.
"""

from __future__ import annotations

import json
import math
import os
import re
import sys
from types import SimpleNamespace

import pytest

from conftest import REPO
from helpers import read_inc_values
from wheel_session import run

sys.path.insert(0, os.path.join(REPO, "hal"))
import hand_wheel as hw  # noqa: E402

INC = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))
REAL = read_inc_values(os.path.join(REPO, "configs", "intui_lathe_7c81", "machine.inc"))
FILE = os.path.join(REPO, "hal", "intui_tools.json")
CFG = hw.WheelConfig.from_ini(lambda s, k: INC.get((s, k)))
TAIL = hw.Tailstock.from_ini(lambda s, k: INC.get((s, k)))
LIMITS = ((-35.0, 65.0), (-97.5, 160.5))
JAWS = TAIL.jaw_z
DT = 0.004


def rated(rpm: float) -> float:
    return 6.13 * min(1.0, 2000.0 / max(rpm, 1.0))


class Lathe:
    """The logic on slides that follow at once."""

    def __init__(self, tool: int = 1, diameter: float = 30.0, length: float = 80.0, at=(20.0, 0.0), rpm: float = 1000.0, material: int = 0, **kw):
        self.w = hw.HandWheel(CFG, TAIL, LIMITS, rated, hw.tools(FILE), hw.beside(FILE))
        assert self.w.new_bar(diameter, length, material)
        self.s = SimpleNamespace(on=True, safe=True, ready=True, axis=None, clicks=0, click=0.01, at=at, rpm=rpm, load=0.0, tool=tool,
                                 offset=(0.0, 0.0), offset_ok=True, table=(0.0, 0.0), homed=True,
                                 tail=TAIL.parked, quill=TAIL.quill_back, centred=False)
        vars(self.s).update(kw)
        self.now = 100.0

    def turn(self, axis: int, way: float, click: float = 0.01, seconds: float = 60.0) -> set[int]:
        """Turns by `way` mm (X: of the radius), as fast as the slide follows. Gives the states seen."""
        self.s.axis, self.s.click = axis, click
        size, seen = click / (2.0 if axis == 0 else 1.0), set()
        left, still = round(abs(way) / size), 0
        while left > 0 or still < 40:
            seconds -= DT
            assert seconds > 0.0, "it takes too long"
            self.now += DT
            before = self.s.at
            free = left > 0 and abs(self.w._pending) < size
            self.s.clicks = int(math.copysign(1, way)) if free else 0
            left -= free
            self.w.step(DT, self.now, self.s)
            if self.w._target:
                self.s.at = tuple(self.w._target)
            seen.add(self.w.state)
            still = still + 1 if self.s.at == before and not free else 0
            if self.w.state not in (hw.FREE, hw.FEED) and free and self.s.at == before:
                left = 0  # held
        return seen

    def program(self, *way: tuple[float, float], step: float = 0.05, **kw) -> None:
        """LinuxCNC runs a program: straight lines to these tips' places. The wheel only looks on."""
        s, ready = self.s, self.s.ready
        vars(s).update(ready=False, clicks=0, **kw)
        for to in way:
            a, n = s.at, max(1, math.ceil(math.dist(s.at, to) / step))
            for k in range(1, n + 1):
                s.at = tuple(p + (q - p) * k / n for p, q in zip(a, to))
                self.now += DT
                self.w.step(DT, self.now, s)
        s.ready = ready
        for _ in range(60):
            self.now += DT
            self.w.step(DT, self.now, s)

    @property
    def x(self) -> float:
        return self.s.at[0]

    @property
    def z(self) -> float:
        return self.s.at[1]


# ---- where the sizes come from
def test_both_configurations_have_the_same_values():
    # the real lathe and its simulator; only the wheel's counts differ (four edges per click of a two channel wheel)
    for section in ("WHEEL", "TAILSTOCK"):
        a, b = ({k: v for (s, k), v in inc.items() if s == section and k not in ("COUNTS_PER_CLICK", "OFFSET_NEAR")} for inc in (INC, REAL))
        assert a == b and a
    assert float(REAL["WHEEL", "COUNTS_PER_CLICK"]) == 4 * float(INC["WHEEL", "COUNTS_PER_CLICK"])
    for key in ("RATED_NM", "BASE_RPM"):
        assert float(INC["WHEEL", key]) == float(INC["SPINDLE_LOAD", key])


def test_every_tool_of_the_table_has_its_shape():
    # Reference: tool.tbl of both configurations, IntuiLATHE's names and stations
    with open(FILE, encoding="utf-8") as fh:
        shapes = json.load(fh)["tools"]
    for folder in ("intui_lathe", "intui_lathe_7c81"):
        with open(os.path.join(REPO, "configs", folder, "tool.tbl"), encoding="utf-8") as fh:
            rows = re.findall(r"T(\d+)\s+P(\d+).*?;(.*)", fh.read())
        assert len(rows) > 20
        for number, pocket, name in rows:
            assert (shapes[number]["name"], shapes[number]["station"]) == (name.strip(), int(pocket))


# ---- not before everything is known
def test_nothing_moves_until_everything_is_known():
    for change, state in (({"on": False}, hw.OFF), ({"ready": False}, hw.NOT_READY), ({"tool": 99}, hw.TOOL), ({"tool": 0}, hw.TOOL),
                          ({"offset_ok": False}, hw.TOOL)):
        lathe = Lathe(**change)
        assert lathe.turn(1, 5.0) == {state} and lathe.z == 0.0
    lathe = Lathe()
    lathe.w.forget_bar()
    assert lathe.turn(1, 5.0) == {hw.BAR} and lathe.z == 0.0
    for wrong in ((0.0, 50.0, 0), (101.0, 50.0, 0), (30.0, 0.0, 0), (30.0, 500.0, 0), (30.0, 50.0, 9), (math.nan, 50.0, 0)):
        assert not lathe.w.new_bar(*wrong) and lathe.w.bar is None


def test_a_click_is_what_the_display_changes_by():
    lathe = Lathe(at=(40.0, 0.0))
    lathe.turn(1, -1.0)
    lathe.turn(0, -0.5)  # 100 clicks of 0.01 on the diameter
    assert lathe.s.at == pytest.approx((39.5, -1.0), abs=1e-9)
    lathe.s.axis = None
    lathe.s.clicks = 50
    lathe.w.step(DT, lathe.now, lathe.s)
    assert lathe.s.at == pytest.approx((39.5, -1.0), abs=1e-9)


# ---- crashes: no tool in no place gets nearer than the clearance to anything
@pytest.mark.parametrize("tool", [1, 2, 3, 4, 7, 8])
def test_the_chuck_is_never_reached(tool):
    # Reference: IntuiLATHE design/spindle.py `jaw` (27.5 over the bar) and turret/reach.py OUTER_JAW_R (62)
    for diameter, reach in ((30.0, 50.0), (60.0, 57.5), (70.0, 62.0), (100.0, 62.0)):
        lathe = Lathe(tool=tool, diameter=diameter, length=20.0, at=(min(diameter / 2 + 6.0, 64.0), 60.0), offset=(0.0, 0.0))
        lathe.w.limits = ((-35.0, 65.0), (-1000.0, 160.5))  # as if the end of the travel did not help
        seen = lathe.turn(1, -300.0, click=0.1)
        assert seen & {hw.CHUCK, hw.NEIGHBOUR, hw.HOLDER, hw.SPINDLE, hw.CANNOT_CUT, hw.TOO_DEEP, hw.TOO_FAST}
        low = [p.z0 for p in lathe.w.library[tool].pieces if lathe.x + min(p.lo) < reach]
        assert low and lathe.z + min(low) >= JAWS + CFG.clear_z - 1e-9
        for station, bodies in lathe.w.neighbours.items():
            turn = math.radians(45.0 * (station - lathe.w.library[tool].station))
            if turn:
                away = math.hypot(lathe.x + 90.0 - 58.0 * math.cos(turn), 58.0 * math.sin(turn))
                assert all(lathe.z + a >= JAWS or away - r >= reach for a, _, r in bodies)


def test_the_long_drill_beside_the_parting_blade_keeps_off_the_bar():
    # Closed form: T3 stands in station 1, T8 and T7 beside it (45 degrees); T6 with its chuck beside T4 and the free place. With T4
    # working at machine X x, the axis of station 6 is hypot(x + 90 - 58 cos 45, 58 sin 45) from the spindle's.
    lathe = Lathe(tool=4, diameter=100.0, length=60.0, at=(64.0, 0.0), rpm=0.0)
    assert lathe.w.library[4].station == 7 and lathe.w.library[6].station == 6
    lathe.turn(0, -30.0, click=0.1)
    away = math.hypot(lathe.x + 90.0 - 58.0 * math.cos(math.pi / 4), 58.0 * math.sin(math.pi / 4))
    assert lathe.x > 50.0 or away - 14.0 >= 50.0 + CFG.clear_x - 1e-6


def test_the_turret_keeps_off_the_bar_beside_a_deep_cut():
    # Closed form (IntuiLATHE turret.yaml): the lugs reach 80 mm from the index axis, the tip 90, so they pass 10 mm above the tip;
    # at the blade's station there are none, and the disc (d 146) passes 17 mm above it. The lugs start 8 mm behind the tip.
    for tool, over in ((1, 10.0), (3, 17.0)):
        lathe = Lathe(tool=tool, diameter=60.0, length=60.0, at=(33.0, -80.0), rpm=0.0)
        lathe.w.bar.outer[:380] = [2.0] * 380  # turned thin by the jaws, where the tool stands
        seen = lathe.turn(0, -30.0, click=0.1)
        assert hw.HOLDER in seen and lathe.x == pytest.approx(30.0 + CFG.clear_x - over, abs=0.01)
        lathe.turn(0, 5.0, click=0.1)
        assert lathe.x == pytest.approx(35.5 - over, abs=0.01)


def test_the_bar_stop_touches_nothing_and_keeps_its_station():
    # Reference: closed form with the pin of IntuiLATHE #199 (head 13 mm in diameter, 46 mm in front of the tool plane)
    lathe = Lathe(tool=9, at=(40.0, -40.0))  # bar of 30 mm, front at z -20
    assert hw.HOLDER in lathe.turn(0, -60.0, 0.1)
    assert 15.0 + 6.5 <= lathe.x <= 15.0 + 6.5 + CFG.clear_x + 0.2
    assert lathe.w.place(hw.tools(FILE)[9], 0.0, 0.0) == (TAIL.index_x - 6.5, 46.0)
    assert (-46.0, 16.0, hw.SHANK_R) in hw.beside(FILE)[5]


def test_a_tool_that_nobody_measured_is_refused_on_the_real_lathe():
    # Closed form: T6 stands in a bore 58 mm from the index axis, 32 less than the tip of T1, and 87 - 8 mm in front of the disc
    for offset, ok in (((0.0, 0.0), False), ((-32.0, 79.0), True), ((-30.0, 82.0), True), ((-32.0, 60.0), False)):
        lathe = Lathe(tool=6, at=(20.0, 100.0), offset=offset)
        lathe.w.cfg = hw.WheelConfig.from_ini(lambda s, k: REAL.get((s, k)))
        assert (hw.TOOL not in lathe.turn(1, 1.0)) == ok


def test_the_tailstock_is_never_reached():
    # Closed form: the live centre's point stands quill + 20 in front of the head; machine Z = scale - 74.5 - 100
    for x, quill in ((1.0, 23.0), (6.0, 23.0), (12.0, 4.0), (30.0, 4.0)):
        lathe = Lathe(at=(x, -5.0), length=20.0, tail=300.0, quill=quill)
        assert hw.TAILSTOCK in lathe.turn(1, 200.0, click=0.1)
        assert TAIL.room(lathe.x, lathe.z, 300.0, quill) >= CFG.clear_z - 1e-6
        point = 300.0 - quill - CFG.centre_out - 174.5
        assert x > CFG.centre_d / 2.0 or lathe.z < point + 11.0
        before = lathe.z
        lathe.turn(1, -5.0)  # and away again
        assert lathe.z == pytest.approx(before - 5.0, abs=1e-6)


def test_the_ends_of_the_travel():
    lathe = Lathe(at=(60.0, 150.0), length=20.0)
    assert hw.LIMIT in lathe.turn(1, 50.0, click=0.1) and 160.49 < lathe.z <= 160.5
    assert hw.LIMIT in lathe.turn(0, 50.0, click=0.1) and 64.99 < lathe.x <= 65.0


# ---- cutting
def test_the_bar_is_not_touched_while_the_spindle_stands_or_turns_backwards():
    for rpm in (0.0, 30.0, -1000.0):
        lathe = Lathe(at=(20.0, -50.0), rpm=rpm)
        assert hw.SPINDLE in lathe.turn(0, -10.0)
        assert 15.0 < lathe.x <= 15.0 + hw.CELL + 0.01
        lathe = Lathe(at=(10.0, 0.0), rpm=rpm)  # against the face, which is at Z -20
        assert hw.SPINDLE in lathe.turn(1, -40.0)
        assert -20.0 < lathe.z <= -20.0 + hw.CELL + 0.01


def test_a_cut_that_is_allowed_leaves_its_shape():
    lathe = Lathe(at=(14.0, 0.0))
    assert lathe.turn(1, -30.0) <= {hw.FREE, hw.FEED}
    assert lathe.z == pytest.approx(-30.0, abs=1e-6)
    bar = lathe.w.bar
    assert [bar.outer[-1], bar.outer[-90]] == pytest.approx([14.0, 14.0], abs=0.05) and bar.outer[-120] == 15.0
    # the way back is free although the spindle stands
    lathe.s.rpm = 0.0
    assert lathe.turn(1, 30.0) == {hw.FREE}


def test_too_deep_is_refused_before_the_tool_gets_there():
    lathe = Lathe(at=(13.8, 0.0))
    assert hw.TOO_DEEP in lathe.turn(1, -40.0) and lathe.w.limit == CFG.depth
    assert lathe.z >= -20.0
    lathe = Lathe(at=(14.6, 0.0))  # 0.4 deep towards the chuck is allowed, 0.4 more back again is not
    lathe.turn(1, -40.0)
    assert lathe.z == pytest.approx(-40.0, abs=1e-6)
    lathe.w.bar.outer[-150:] = [15.2] * 150
    assert hw.TOO_DEEP in lathe.turn(1, 10.0)


def test_feed_and_force_stay_within_the_motor_and_the_bar():
    # Reference: Kienzle; torque F r against the share of what the motor holds; stress 32 F L / (pi D^3), bend F L^3 / (3 E I)
    m = hw.MATERIALS[0]
    for diameter, length, x, rpm in ((90.0, 100.0, 44.5, 800.0), (30.0, 80.0, 14.5, 1500.0), (12.0, 70.0, 5.8, 2500.0)):
        lathe = Lathe(diameter=diameter, length=length, at=(x, JAWS + length + 1.0), rpm=rpm)
        width, fastest = diameter / 2.0 - x, 0.0
        lathe.turn(1, -1.0)
        for _ in range(3000):
            before = lathe.z
            lathe.s.clicks, lathe.s.axis, lathe.now = -20, 1, lathe.now + DT
            lathe.w.step(DT, lathe.now, lathe.s)
            lathe.s.at = tuple(lathe.w._target)
            if lathe.z < JAWS + length - 1.0:  # the whole width of the chip is in
                fastest = max(fastest, lathe.w.feed)
            if lathe.w.state not in (hw.FREE, hw.FEED):
                break
            assert before - lathe.z <= CFG.fast * 0.05 + 1e-9
        assert 0.0 < fastest <= CFG.feed
        force = m.kc11 * width * fastest ** (1.0 - m.mc)
        assert force * (diameter / 2.0) / 1000.0 <= CFG.torque_share * rated(rpm) * 1.02
        arm = length - 1.0
        assert 32.0 * force * arm / (math.pi * (2.0 * x) ** 3) <= CFG.stress_share * m.strength * 1.02
        assert force * arm**3 / (3.0 * m.e * math.pi * (2.0 * x) ** 4 / 64.0) <= CFG.bend * 1.02


def test_long_thin_bars_need_the_centre():
    lathe = Lathe(diameter=10.0, length=90.0, at=(4.9, -5.0), rpm=2000.0)
    assert hw.SLENDER in lathe.turn(1, -20.0) and lathe.w.limit == pytest.approx(80.0)
    lathe = Lathe(diameter=10.0, length=90.0, at=(4.9, -5.0), rpm=2000.0, centred=True, tail=440.0)
    assert lathe.turn(1, -20.0) <= {hw.FREE, hw.FEED}


def test_a_spindle_too_fast_for_the_tool():
    # Reference: v = pi D n. Carbide in steel, 224 m/min on D 80: 891 rpm
    lathe = Lathe(diameter=80.0, at=(39.5, 0.0), rpm=1500.0)
    assert hw.TOO_FAST in lathe.turn(1, -30.0)
    assert math.pi * 80.0 * lathe.w.limit / 1000.0 <= 224.0


def test_a_measured_overload_ends_the_cut_but_not_the_way_out():
    lathe = Lathe(at=(14.0, 0.0))
    lathe.turn(1, -25.0)
    lathe.s.load = 150.0
    assert hw.LOAD in lathe.turn(1, -5.0)
    assert lathe.z > -25.5
    z = lathe.z
    assert hw.LOAD not in lathe.turn(0, 2.0) - {hw.LOAD} and lathe.x == pytest.approx(16.0, abs=1e-6)
    lathe.turn(1, 5.0)
    assert lathe.z == pytest.approx(z + 5.0, abs=1e-6)


def test_the_parting_blade_goes_straight_in_and_no_deeper_than_it_is_long():
    # 14 mm reach of MGEHR1212-2 (IntuiLATHE tools.yaml)
    lathe = Lathe(tool=3, diameter=24.0, length=40.0, at=(13.0, -80.0), rpm=800.0)
    assert lathe.turn(0, -5.0) <= {hw.FREE, hw.FEED}
    assert hw.CANNOT_CUT in lathe.turn(1, -1.0) and lathe.z == pytest.approx(-80.0, abs=hw.CELL)
    lathe = Lathe(tool=3, diameter=40.0, length=40.0, at=(21.0, -80.0), rpm=800.0)
    assert hw.HOLDER in lathe.turn(0, -19.0)
    assert 6.0 <= lathe.x <= 6.0 + 2 * hw.CELL


def test_drills_cut_on_the_axis_only_and_as_deep_as_their_flutes():
    lathe = Lathe(tool=6, at=(2.0, -15.0), rpm=500.0)
    assert hw.CENTRE in lathe.turn(1, -10.0) and lathe.z > -20.0
    lathe = Lathe(tool=6, at=(0.0, -15.0), rpm=500.0)
    assert hw.TOO_DEEP in lathe.turn(1, -60.0)
    depth = -20.0 - lathe.z
    assert depth == pytest.approx(43.0 - 5.1, abs=2 * hw.CELL)
    assert hw.CANNOT_CUT in lathe.turn(0, 1.0) | lathe.turn(0, 1.0)
    # then the boring bar fits, and widens the hole by no more than its depth of cut
    for bore, ok in ((5.2, True), (5.9, False)):
        b = Lathe(tool=7, at=(bore, -15.0), rpm=1500.0)
        b.w.bar.inner = list(lathe.w.bar.inner)
        assert (b.turn(1, -20.0) <= {hw.FREE, hw.FEED}) == ok
    narrow = Lathe(tool=7, at=(4.5, -15.0), rpm=1500.0)  # no hole: the bar itself would hit the face
    assert not narrow.turn(1, -20.0) <= {hw.FREE, hw.FEED} and narrow.z > -20.0


def test_thread_tools_do_not_cut_by_hand():
    lathe = Lathe(tool=4, at=(20.0, -50.0))
    assert hw.CANNOT_CUT in lathe.turn(0, -10.0) | lathe.turn(0, -1.0)
    assert lathe.x > 15.0


@pytest.mark.parametrize("tool", [1, 2, 3, 7])
def test_whatever_the_wheel_does_the_tool_stays_out_of_everything(tool):
    # No outside reference but geometry: a thousand turns at random, checked against the obstacles by a formula of its own
    import random  # noqa: PLC0415

    dice = random.Random(tool)
    lathe = Lathe(tool=tool, diameter=60.0, length=60.0, at=(40.0, 0.0), tail=330.0, quill=4.0)
    uncut = sum(lathe.w.bar.outer)
    for _ in range(60):
        lathe.s.rpm = dice.choice((0.0, 0.0, 600.0, 1000.0))
        standing, shape = lathe.s.rpm == 0.0, sum(lathe.w.bar.outer) - sum(lathe.w.bar.inner)
        lathe.turn(dice.choice((0, 1, 1)), dice.choice((-1, 1)) * dice.uniform(0.0, 40.0), click=0.1)
        assert -35.0 <= lathe.x <= 65.0 and -97.5 <= lathe.z <= 160.5
        assert TAIL.room(lathe.x, lathe.z, 330.0, 4.0) > 0.0
        if standing:
            assert sum(lathe.w.bar.outer) - sum(lathe.w.bar.inner) == pytest.approx(shape, abs=1e-6)
    assert sum(lathe.w.bar.outer) <= uncut


# ---- programs in between, and the next start
FRONT = JAWS + 80.0


def test_what_a_program_turns_is_known_afterwards():
    # Reference: closed form, a cylinder turned to D20 over 40 mm and drilled D8.5 is a tube there
    lathe = Lathe(at=(20.0, FRONT + 2.0))
    lathe.program((10.0, FRONT + 2.0), (10.0, FRONT - 40.0), (20.0, FRONT - 40.0), (20.0, FRONT + 2.0))
    bar, n = lathe.w.bar, round(40.0 / hw.CELL)
    assert bar.outer[-n:] == pytest.approx([10.0] * n) and bar.outer[: -n - 1] == [15.0] * (len(bar.outer) - n - 1)
    # so a cut 1 mm deep into the new diameter is allowed, and one at the old diameter is in the air
    assert hw.TOO_DEEP not in lathe.turn(0, -11.0) and lathe.x == pytest.approx(9.0)
    seen = lathe.turn(1, -10.0)
    assert hw.TOO_DEEP not in seen and lathe.z < FRONT


def test_the_bend_is_reckoned_with_the_neck_that_a_program_turned():
    # Reference: closed form, a cantilever bends with 1 / d^4: a neck of D4 at the jaws holds no cut 70 mm in front of them
    whole, necked = Lathe(at=(20.0, FRONT + 2.0)), Lathe(tool=3, at=(20.0, JAWS + 15.0))
    necked.program((2.0, JAWS + 15.0), (2.0, JAWS + 12.0), (20.0, JAWS + 12.0), (20.0, FRONT + 2.0))
    necked.s.tool = 1
    for lathe in (whole, necked):
        lathe.turn(0, -5.5)
        seen = lathe.turn(1, -5.0)
        assert (hw.TOO_HEAVY in seen) == (lathe is necked)


def test_between_two_looks_too_much_bar_is_believed_never_too_little():
    # Reference: closed form. The slides go round a corner between two looks: the straight line between them was never cut
    lathe = Lathe(at=(20.0, FRONT + 2.0))
    lathe.program((10.0, FRONT + 2.0), (20.0, FRONT - 5.0), step=100.0)
    assert min(lathe.w.bar.outer) == 15.0


@pytest.mark.parametrize("how", ["parted", "standing", "unknown tool"])
def test_a_bar_that_cannot_be_known_has_to_be_entered_again(how):
    lathe = Lathe(at=(20.0, JAWS + 30.0), tool={"parted": 3, "standing": 1, "unknown tool": 99}[how])
    if how == "parted":
        assert lathe.w.library[3].kind == "parting"
        lathe.program((5.0, JAWS + 30.0))
        assert lathe.w.bar is not None
        lathe.program((-0.2, JAWS + 30.0), (20.0, JAWS + 30.0))
    else:
        lathe.program((20.5, JAWS + 30.0))
        assert lathe.w.bar is not None
        lathe.program((14.0, JAWS + 30.0), rpm=0.0 if how == "standing" else 1000.0)
    assert lathe.w.bar is None and lathe.w.kept is None
    assert lathe.turn(1, 5.0) == {hw.BAR}


def test_after_a_start_the_slide_may_leave_the_axis_before_a_tool_is_known():
    # the simulator starts at X 0, 20 mm in front of the bar
    lathe = Lathe(tool=0, at=(0.0, FRONT + 20.0), rpm=0.0)
    lathe.program((30.0, FRONT + 20.0), (30.0, FRONT - 20.0))
    assert lathe.w.bar is not None
    lathe.program((10.0, FRONT - 20.0))
    assert lathe.w.bar is None


def test_the_bar_before_the_lid_was_open_is_followed_too():
    lathe = Lathe(at=(20.0, FRONT + 2.0))
    lathe.w.doubt_bar()
    lathe.program((10.0, FRONT + 2.0), (10.0, FRONT - 40.0), (20.0, FRONT - 40.0))
    assert lathe.w.bar is None
    lathe.w.same_bar()
    assert min(lathe.w.bar.outer) == pytest.approx(10.0)


def test_the_wheel_without_safe_mode_is_followed():
    lathe = Lathe(at=(20.0, FRONT + 2.0), safe=False)
    lathe.turn(0, -8.0, click=0.1)
    lathe.turn(1, -10.0, click=0.1)
    assert lathe.w.bar.outer[-50] == pytest.approx(12.0)


def test_the_bar_is_kept_for_the_next_start(tmp_path):
    lathe, path = Lathe(at=(20.0, FRONT + 2.0), material=2), str(tmp_path / "bar.json")
    disk = hw.BarFile(path)
    disk.update(lathe.w, still=True)
    assert os.path.exists(path)
    lathe.program((10.0, FRONT + 2.0), (10.0, FRONT - 40.0))
    disk.update(lathe.w, still=False)
    assert not os.path.exists(path)  # a crash here must not leave the bar of before the cut
    disk.update(lathe.w, still=True)
    bar, material = hw.Bar.load(path, JAWS, CFG)
    assert (bar.outer, bar.inner, bar.front, material) == (lathe.w.bar.outer, lathe.w.bar.inner, lathe.w.bar.front, 2)
    lathe.w.forget_bar()
    disk.update(lathe.w, still=True)
    assert not os.path.exists(path) and hw.Bar.load(path, JAWS, CFG) is None


def test_a_file_that_is_no_bar_is_not_taken(tmp_path):
    path = str(tmp_path / "bar.json")
    hw.Bar(30.0, 80.0, JAWS).save(path, 0)
    with open(path, encoding="utf-8") as fh:
        good = json.load(fh)
    assert hw.Bar.load(path, JAWS, CFG) and hw.Bar.load(path, JAWS + 1.0, CFG) is None  # another chuck
    n = len(good["outer"])
    for wrong in ({"r": 60.0}, {"outer": [16.0] * n}, {"inner": [15.5] * n}, {"inner": []}, {"outer": [math.nan] * n}, {"material": 9}, {"r": None}):
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(good | wrong, fh)
        assert hw.Bar.load(path, JAWS, CFG) is None, wrong
    for text in ("", "[]", json.dumps(good)[:-9]):
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text)
        assert hw.Bar.load(path, JAWS, CFG) is None


# ---- in LinuxCNC
def at(r, key):
    return r[key][0]


def states(r, key):
    return {s for s, _ in r[key][1]}


def test_live_the_wheel_moves_what_the_switch_picks(lcnc):
    # Reference: motion(9), jog-counts and jog-scale: way = clicks x step; on X the step is of the diameter
    r = run(lcnc, "off_and_plain")
    assert r["ready"] and states(r, "off") == {hw.OFF} and at(r, "off") == pytest.approx([50.0, 0.0], abs=1e-3)
    assert at(r, "x") == at(r, "middle") == pytest.approx([49.5, 0.0], abs=1e-3)
    assert at(r, "z") == pytest.approx([49.5, 5.0], abs=1e-3)
    assert at(r, "past_the_end")[0] == pytest.approx(65.0, abs=0.02) and not r["messages"]


def test_live_it_stops_before_bar_jaws_and_tailstock(lcnc):
    r = run(lcnc, "obstacles")
    assert hw.SPINDLE in states(r, "bar_at_rest") and 15.0 < at(r, "bar_at_rest")[0] < 15.2
    assert at(r, "back")[0] == pytest.approx(at(r, "bar_at_rest")[0] + 5.0, abs=1e-3)
    assert hw.LIMIT in states(r, "end_by_the_jaws") and at(r, "end_by_the_jaws")[1] == pytest.approx(-97.5, abs=0.02)
    assert hw.TAILSTOCK in states(r, "tailstock")
    x, z = at(r, "tailstock")
    assert TAIL.room(x, z, 300.0, TAIL.quill_back) == pytest.approx(CFG.clear_z, abs=0.02)
    assert r["on_after"] and not r["messages"]


def test_live_cuts(lcnc):
    r = run(lcnc, "cuts")
    # Reference: feed = way / turns; the load is the simulator's own estimate from the slides' motion
    assert hw.FEED in states(r, "along") and at(r, "along")[1] < -22.0
    assert r["feed_said"][0] * 0.9 < -r["feed"] < r["feed_said"][1] * 1.1
    assert 20.0 < r["load"] < 100.0
    assert dict(r["too_deep"][1])[hw.TOO_DEEP] == CFG.depth and at(r, "too_deep")[1] > -20.0
    assert hw.TOO_FAST in states(r, "too_fast") and at(r, "too_fast")[0] > 14.9
    assert hw.SPINDLE in states(r, "backwards") and at(r, "backwards")[0] > 14.9
    assert r["on_after"] and not r["messages"]


def test_live_nothing_else_moves_the_slides_meanwhile(lcnc):
    r = run(lcnc, "other_commands")
    assert r["spindle"] and r["said_nothing"]
    # the jog from the keyboard is stopped within a few cycles, at 5 mm/s
    assert r["moved"] < 0.1 and r["moved_after"] < 0.1
    assert sum("only the hand wheel moves" in m for m in r["messages"]) >= 2
    assert r["wheel_after"] == pytest.approx(-0.5, abs=1e-3)
    assert not r["known_while_open"] and states(r, "open") == {hw.NOT_READY} and states(r, "shut") == {hw.BAR}
    assert at(r, "open") == at(r, "shut") and at(r, "same_bar")[0] == pytest.approx(at(r, "shut")[0] - 0.5, abs=1e-3)


def test_live_a_program_and_a_restart_in_between(lcnc, tmp_path):
    # Reference: closed form. A program turns the bar (D30, front at Z -20) to D20 over 20 mm; X is the radius
    r = run(lcnc, "program_between", keep=str(tmp_path))
    assert r["ready"] and r["known_after"] and not r["messages"]
    n = round(20.0 / hw.CELL)
    bar, material = hw.Bar.load(str(tmp_path / "hand_wheel_bar.json"), JAWS, CFG)
    assert material == 0 and bar.outer[-n + 1:] == pytest.approx([10.0] * (n - 1), abs=0.002) and bar.outer[: -n - 1] == [15.0] * (len(bar.outer) - n - 1)
    # standing, the wheel stops at the new diameter and not at the old one
    assert hw.SPINDLE in states(r, "bar_at_rest") and 10.0 < at(r, "bar_at_rest")[0] < 10.2
    r = run(lcnc, "after_the_restart", keep=str(tmp_path))
    assert r["ready"] and r["asks"] == [0, 1] and states(r, "before") == {hw.BAR}
    assert r["same"] == [1, 0] and hw.SPINDLE in states(r, "bar_at_rest") and 10.0 < at(r, "bar_at_rest")[0] < 10.2
