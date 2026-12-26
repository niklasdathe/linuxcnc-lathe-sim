"""Tool-change sequence of the Intui lathe's turret (`hal/intui_turret.py`).

Reference for the mechanism and its times: IntuiLATHE `mechanics/turret` (README, "How a tool
change works", and `calc.times()`): unclamp and lift, turn in one direction, reverse to clamp;
7.0 s to the next station, 9.9 s for seven, ramps not counted. There is no built turret to
measure, so what happens after a fault has no outside reference and is a regression test.
"""

from __future__ import annotations

import os
import sys
from types import SimpleNamespace

import pytest

from conftest import MACHINES, REPO
from helpers import read_inc_values

sys.path.insert(0, os.path.join(REPO, "hal"))
import intui_turret as it  # noqa: E402
from intui_turret_sim import TurretMechanism  # noqa: E402

INC = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))
CFG = it.TurretConfig.from_ini(lambda s, k: INC.get((s, k)))
DT = 0.002


def closed_form_s(steps: int) -> float:
    """IntuiLATHE `turret/calc.py` times(): loosen, turn, reverse fast, clamp slowly."""
    lift, spring, lead, ratio = 2.8, 0.530, 5.0, 128.0
    fast, slow = 2000.0 / ratio / 60.0, 300.0 / ratio / 60.0  # turns of the worm wheel per second
    return ((lift + spring) / lead + steps / 8.0 + (lift + 0.4 * spring) / lead) / fast + 0.6 * spring / lead / slow


class Rig:
    """Sequence and mechanism on a motor that follows at constant speed (no LinuxCNC)."""

    def __init__(self, wait=True, **start):
        self.seq = it.TurretSequence(CFG)
        self.mech = TurretMechanism(CFG, **start)
        self.i = SimpleNamespace(on=False, prepare=False, change=False, home=False, pocket=0, x=60.0, station=0, seated=False, motor_pos=0.0)
        self.t = 0.0
        self.states: list[int] = []
        self.angles: list[float] = []
        self.step()
        self.i.on = True
        if wait:
            self.power_up()

    def power_up(self) -> float:
        """Steps until the turret is at rest after the machine was switched on; returns the seconds."""
        t0 = self.t
        self.step()
        while self.seq.out.state in it.MOVING:
            self.step()
        return self.t - t0

    def step(self) -> None:
        o = self.seq.out
        if o.motor_enable:
            d = o.motor_target - self.i.motor_pos
            most = o.motor_rpm / 60.0 * DT
            self.i.motor_pos += max(-most, min(most, d))
        self.mech.move(self.i.motor_pos)
        self.i.station, self.i.seated = self.mech.station, self.mech.seated
        self.seq.step(self.t, self.i)
        self.t += DT
        if not self.states or self.states[-1] != o.state:
            self.states.append(o.state)
        self.angles.append(self.mech.angle)

    def request(self, pocket: int | None, until=lambda rig: False) -> float:
        """M6 to a pocket (None: home button); returns the seconds until done or stopped."""
        self.states, self.angles, t0 = [], [], self.t
        self.i.pocket, self.i.change, self.i.home = pocket or 0, pocket is not None, pocket is None
        for _ in range(int(40.0 / DT)):
            self.step()
            if until(self) or self.seq.out.state not in it.MOVING:
                break
        else:
            raise AssertionError("the sequence never ends")
        done, self.i.home = self.t - t0, False
        self.done = self.seq.out.changed
        if not until(self):
            self.i.change = False
            self.step()
        return done


@pytest.mark.parametrize("steps", range(1, 8))
def test_change_times_and_sequence(steps):
    # Reference: IntuiLATHE turret/calc.py times(); its README states 7.0 s and 9.9 s.
    rig = Rig(station=3)
    took = rig.request((3 - 1 + steps) % 8 + 1)
    assert rig.done and rig.seq.out.fault == it.OK
    assert rig.mech.station == (2 + steps) % 8 + 1 and rig.mech.seated
    # up to four reads of the sensors at rest, which the calculation does not count
    assert closed_form_s(steps) <= took <= closed_form_s(steps) + 4 * it.SETTLE_S + 0.05
    assert rig.states[:5] == [it.LIFT, it.TURN, it.REVERSE, it.CLAMP, it.LOCKED]
    assert all(b >= a - 1e-9 for a, b in zip(rig.angles, rig.angles[1:])), "the disc turned backwards"


def test_closed_form_gives_the_published_times():
    # Reference: IntuiLATHE mechanics/turret/README.md, "Tool change".
    assert closed_form_s(1) == pytest.approx(7.0, abs=0.05)
    assert closed_form_s(7) == pytest.approx(9.9, abs=0.05)


def test_station_already_in_place_does_not_move():
    rig = Rig(station=5)
    assert rig.request(5) < 0.1 and rig.done and rig.states == [it.LOCKED]


@pytest.mark.parametrize("degrees", [0.0, 7.0, 20.0, 40.0])
@pytest.mark.parametrize("goal", [None, 6])
def test_homing_after_power_loss_with_the_disc_lifted(degrees, goal):
    # The screw's position is unknown then; a sensor edge says that the dog has engaged.
    rig = Rig(station=2, lifted=True, degrees=degrees)
    assert rig.seq.out.state == it.UNLOCKED and rig.seq.hold_motion
    rig.request(goal)
    assert rig.seq.locked and not rig.seq.hold_motion and rig.mech.seated
    assert rig.mech.station == (goal or 3)
    assert rig.states[0] == it.SEARCH


@pytest.mark.parametrize("inject, fault", [
    ({"jam": True}, it.NOT_LIFTED),
    ({"slip": 1}, it.WRONG_STATION),
    ({"chip": 0.5}, it.NOT_SEATED),
])
def test_mechanical_faults_stop_and_are_recovered_by_homing(inject, fault):
    # Regression test: no outside reference for the behaviour after a fault.
    rig = Rig()
    for k, v in inject.items():
        setattr(rig.mech, k, v)
    rig.request(4)
    assert rig.seq.out.fault == fault and not rig.done
    assert rig.seq.hold_motion and not rig.seq.out.motor_enable
    assert [k for k, _ in rig.seq.messages] == ["error"]
    rig.mech.jam, rig.mech.slip, rig.mech.chip = False, 0, 0.0
    rig.request(4)
    assert rig.done and rig.mech.station == 4 and rig.mech.seated and rig.seq.out.fault == it.OK


def test_power_up_tightens_once():
    # Reference: IntuiLATHE turret/calc.py tighten_once(): spring travel over the lead times the ratio = 13.6 motor turns, 2.7 s at 300 rpm.
    rig = Rig(wait=False)
    took = rig.power_up()
    assert rig.i.motor_pos == pytest.approx(-0.530 / 5.0 * 128.0) and rig.states[-2:] == [it.TIGHTEN, it.LOCKED]
    assert took == pytest.approx(0.530 / 5.0 * 128.0 / 300.0 * 60.0, abs=it.SETTLE_S + 0.02)
    at = rig.i.motor_pos
    rig.i.on = False
    rig.step()
    rig.i.on = True
    assert rig.power_up() < 0.1 and rig.i.motor_pos == at, "tightened again without a power-up"


@pytest.mark.parametrize("left", [0.05, 0.2, 0.31])
def test_power_cut_while_clamping(left):
    # Reference: IntuiLATHE issue 72 and PR 94: a half relaxed spring looks seated; after power-up it is tightened before a cut.
    rig = Rig()
    rig.request(3, until=lambda r: r.seq.out.state == it.CLAMP and r.mech.nut <= left)
    assert 0.0 < rig.mech.nut <= left and rig.mech.seated and rig.mech.clamp < 1.0
    again = Rig(wait=False, station=rig.mech.station, relaxed=rig.mech.nut)  # everything the machine knew is gone
    again.step()
    assert again.seq.hold_motion and again.mech.clamp < 1.0
    while again.seq.out.state in it.MOVING:
        assert again.seq.hold_motion
        again.step()
    assert again.seq.locked and again.mech.clamp == pytest.approx(1.0) and again.mech.station == 3


def test_requests_during_the_power_up_move_are_answered_after_it():
    # Reference: LinuxCNC iocontrol: tool-change stays on until tool-changed.
    rig = Rig(wait=False)
    rig.step()
    assert rig.seq.out.state == it.TIGHTEN
    rig.i.change, rig.i.pocket = True, 4
    for _ in range(int(20.0 / DT)):
        rig.step()
        if rig.seq.out.changed:
            break
    assert rig.seq.out.changed and rig.mech.station == 4 and rig.mech.clamp == pytest.approx(1.0)


def test_machine_off_during_the_power_up_move():
    # Regression test: no outside reference. The disc never left its seat, so it is tightened again without homing.
    rig = Rig(wait=False)
    rig.step()
    rig.i.on = False
    rig.step()
    assert rig.seq.out.state == it.UNKNOWN and not rig.seq.out.motor_enable and not rig.seq.messages
    rig.i.on = True
    assert rig.power_up() > 2.0 and rig.seq.locked


def test_disc_that_does_not_turn_while_homing():
    rig = Rig(lifted=True)
    rig.mech.jam = True
    rig.request(None)
    assert rig.seq.out.fault == it.NOT_TURNING and rig.seq.hold_motion


def test_next_tool_waits_for_the_end_of_the_last_change():
    # Reference: LinuxCNC iocontrol: tool-prepared answers a T word, tool-changed an M6. A
    # `changed` left over from the last M6 must not answer the next one.
    rig = Rig()
    rig.request(2)
    rig.i.change = rig.i.prepare = True
    rig.seq.out.changed = True
    rig.step()
    assert not rig.seq.out.prepared
    rig.i.change = False
    rig.step()
    assert rig.seq.out.prepared and not rig.seq.out.changed


def test_refused_before_moving():
    # Reference: IntuiLATHE requirement R10 (parts up to D100, radius 50) and eight stations.
    rig = Rig()
    assert CFG.safe_x > 50.0
    at = rig.i.motor_pos
    rig.i.x = 50.0
    rig.request(2)
    assert rig.seq.out.fault == it.X_NOT_SAFE and rig.seq.locked and not rig.done
    rig.i.x = 60.0
    rig.request(9)
    assert rig.seq.out.fault == it.NO_STATION and rig.seq.locked and not rig.done
    assert rig.i.motor_pos == at and rig.mech.station == 1


@pytest.mark.parametrize("what, fault", [("on", it.INTERRUPTED), ("change", it.INTERRUPTED), ("x", it.X_NOT_SAFE)])
def test_interrupted_change_leaves_the_disc_loose_and_holds_motion(what, fault):
    rig = Rig()
    rig.request(3, until=lambda r: r.seq.out.state == it.TURN)
    setattr(rig.i, what, 0 if what != "x" else 20.0)
    rig.step()
    at = rig.i.motor_pos
    rig.step()
    assert rig.seq.out.fault == fault and rig.i.motor_pos == at and not rig.seq.out.changed
    rig.i.on, rig.i.change, rig.i.x = True, False, 60.0
    rig.step()
    assert rig.seq.hold_motion
    rig.request(None)
    assert rig.seq.locked


# ---- the same in LinuxCNC -----------------------------------------------------------------------
SIGNALS = ("turret.state", "turret.fault", "turret.hold-motion", "turret-sim.station", "turret-sim.seated", "turret-sim.lift")
HEAD = "G21 G18 G90 G54 G8\nG0 X60\n"


def spans(r, signal):
    """[(value, seconds)] of consecutive equal samples."""
    out, t = [], r["series"]["t"]
    for ti, v in zip(t, r["series"]["sig"][signal]):
        if out and out[-1][0] == v:
            out[-1][2] = ti
        else:
            out.append([v, ti, ti])
    return [(int(v), b - a) for v, a, b in out if v is not None]


def test_live_change_times(sim):
    # Reference: IntuiLATHE turret/calc.py times(); LinuxCNC iocontrol: tool-change stays on until tool-changed.
    r = sim("intui-lathe", HEAD + "T7 M6\nT3 M6\nM2\n", signals=(*SIGNALS, "iocontrol.0.tool-number"))
    assert r["ok"], r["errors"]
    assert r["tools_seen"] == [7, 3]
    # each tool counts as changed only once its station is at the work
    tools, at = (r["series"]["sig"][n] for n in ("iocontrol.0.tool-number", "turret-sim.station"))
    assert [at[tools.index(t)] for t in (7, 3)] == [2, 1]
    moving = [(s, d) for s, d in spans(r, "turret.state") if s in it.MOVING]
    assert [s for s, _ in moving] == [it.LIFT, it.TURN, it.REVERSE, it.CLAMP] * 2
    for steps, part in ((1, moving[:4]), (7, moving[4:])):
        took = sum(d for _, d in part)
        # motor ramps (2000 rpm at 500 turns/s^2: 0.07 s each) and sensor reads are not in the calculation
        assert closed_form_s(steps) - 0.05 <= took <= closed_form_s(steps) + 0.6
    assert r["series"]["sig"]["turret-sim.station"][-1] == 1


def test_live_tool_table_pocket_is_the_station(sim, tmp_path):
    # Reference: LinuxCNC tool table docs: P is the pocket the tool sits in.
    tbl = tmp_path / "tool.tbl"
    tbl.write_text("T5 P2 D0.4 Q2\n", encoding="utf-8")
    r = sim("intui-lathe", HEAD + "T5 M6\nM2\n", signals=SIGNALS, tool_table=str(tbl))
    assert r["ok"], r["errors"]
    assert r["tools_seen"] == [5] and r["series"]["sig"]["turret-sim.station"][-1] == 2


@pytest.mark.parametrize("prog, pins, fault, text", [
    ("G0 X30\nT7 M6\nG0 X10\nM2\n", {}, it.X_NOT_SAFE, "turns only from 52 mm"),
    ("T19 M6\nG0 X10\nM2\n", {}, it.NO_STATION, "pocket 9"),
    ("T7 M6\nG0 X10\nM2\n", {"turret-sim.jam": "1"}, it.NOT_LIFTED, "did not lift"),
    ("T7 M6\nG0 X10\nM2\n", {"turret-sim.slip": "2"}, it.WRONG_STATION, "station 4 instead of 2"),
    ("T7 M6\nG0 X10\nM2\n", {"turret-sim.chip": "0.4"}, it.NOT_SEATED, "not seated"),
], ids=["x-not-safe", "no-station", "jam", "slip", "chip"])
def test_live_fault_ends_the_program(sim, prog, pins, fault, text, tmp_path):
    # Reference: LinuxCNC iocontrol: without tool-changed M6 does not finish; abort ends the program.
    tbl = tmp_path / "tool.tbl"  # the lathe's own table and a tool in a station that does not exist
    with open(os.path.join(REPO, MACHINES["intui-lathe"]["tool_table"]), encoding="utf-8") as fh:
        tbl.write_text(fh.read() + "T19 P9 D0.4 Q2\n", encoding="utf-8")
    r = sim("intui-lathe", HEAD + prog, signals=SIGNALS, pins=pins, timeout=20.0, tool_table=str(tbl))
    assert not r["ok"] and len(r["errors"]) == 1 and text in r["errors"][0], r["errors"]
    assert r["series"]["sig"]["turret.fault"][-1] == fault
    assert r["tools_seen"] == []
    assert min(r["series"]["x"][len(r["series"]["x"]) // 2:]) > 29.9, "the program went on after the fault"


def test_live_homing_after_power_loss(sim):
    # Reference: LinuxCNC motion docs: feed-inhibit holds G-code motion; the machine starts at
    # X 0 here, so X 60 comes from a joint homed there.
    r = sim("intui-lathe", "G21 G18 G90 G54 G8\nT1 M6\nG0 X55\nM2\n", signals=SIGNALS,
            ini_set={("TURRET_SIM", "START_LIFTED"): "1", ("TURRET_SIM", "START_DEGREES"): "20",
                     ("JOINT_0", "HOME"): "60", ("JOINT_0", "HOME_OFFSET"): "60"})
    assert r["ok"], r["errors"]
    assert any("not seated" in m for m in r["messages"]), r["messages"]
    states = [s for s, _ in spans(r, "turret.state")]
    assert states[:3] == [it.UNLOCKED, it.SEARCH, it.REVERSE]
    assert r["series"]["sig"]["turret-sim.station"][-1] == 3 and r["final"][0] == pytest.approx(55.0, abs=0.01)


def test_live_swap_part_keeps_its_station(sim):
    # Reference: IntuiLATHE params/tools.yaml: drill T11 takes the place of T6 (station 6), so the disc stays where it is.
    r = sim("intui-lathe", HEAD + "T6 M6\nT11 M6\nM2\n", signals=SIGNALS)
    assert r["ok"], r["errors"]
    assert r["tools_seen"] == [6, 11] and r["series"]["sig"]["turret-sim.station"][-1] == 6
    assert [s for s, _ in spans(r, "turret.state") if s == it.LIFT] == [it.LIFT]


def test_live_power_up_tightens_before_motion(sim):
    # Reference: IntuiLATHE mechanics/turret/README.md: tightened once after power-up, 14 motor turns, 2.7 s, before a cut.
    r = sim("intui-lathe", "G21 G18 G90 G54 G8\nG0 X5\nM2\n", signals=(*SIGNALS, "turret-sim.clamp"), wait_turret=False,
            ini_set={("TURRET_SIM", "START_RELAXED"): "0.265"})
    assert r["ok"], r["errors"]
    clamp, x = r["series"]["sig"]["turret-sim.clamp"], r["series"]["x"]
    assert clamp[-1] == pytest.approx(1.0) and x[-1] == pytest.approx(5.0, abs=0.01)
    first = next(n for n, v in enumerate(x) if v > 0.01)
    assert clamp[first] == pytest.approx(1.0), "X moved before the disc was clamped"


def test_registry_and_config_name_eight_stations():
    # Reference: IntuiLATHE requirement R11: eight indexed tools.
    assert MACHINES["intui-lathe"]["toolchange"] == "turret-8station" and CFG.stations == 8
