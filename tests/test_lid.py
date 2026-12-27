"""The Intui lathe's lid with its latch and two sensors: what the control does with it (`hal/lid_lock.py`, `hal/lid_sim.py`).

References: ISO 14119 (interlocking devices with guard locking: the guard stays locked until the danger is over, and
shutting it must not start anything by itself, with ISO 12100 6.3.3.2.5 on that point; clauses from memory, **unverified**),
IntuiLATHE `mechanics/docs/safety.md` for the list of tricks, LinuxCNC's motion(9) for `feed-inhibit`, `jog-inhibit` and
`spindle.N.inhibit`, iocontrol(1) for `emc-enable-in`. The times in [LID] are our own choice: regression only.
"""

from __future__ import annotations

import os
import sys
from types import SimpleNamespace

import pytest

from conftest import REPO
from helpers import read_inc_values
from lid_session import run

sys.path.insert(0, os.path.join(REPO, "hal"))
import lid_lock as ll  # noqa: E402
import lid_sim as sim_lid  # noqa: E402

INC = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))
DT = 0.005


class Bench:
    """Logic and simulated lock wired as in lid_lock.hal, without LinuxCNC."""

    def __init__(self, test: float = 0.0):
        cfg = ll.LidConfig.from_ini(lambda s, k: INC.get((s, k)))
        cfg.test_at_start = test
        self.logic, self.lid, self.now = ll.LidLock(cfg), sim_lid.Lid(), 100.0
        self.s = SimpleNamespace(on=False, reset=False, stop=False, ask=False, rpm=0.0, drive_still=True, moving=False,
                                 running=False, spindle_on=False)
        self.lift = self.force = False
        self.said: list[str] = []

    def go(self, seconds: float, until=lambda: False) -> bool:
        for _ in range(round(seconds / DT)):
            self.now += DT
            self.lid.move(DT, self.logic.unlock, self.lift, self.force)
            self.s.magnet, self.s.latch = self.lid.magnet, self.lid.latch
            self.logic.step(self.now, self.s)
            self.said += [m for _, m in self.logic.messages]
            self.logic.messages.clear()
            if until():
                return True
        return False

    def ask(self) -> None:
        self.s.ask = True
        self.go(0.02)
        self.s.ask = False


def test_the_lid_stays_locked_until_encoder_and_drive_both_say_it_stands():
    # Reference: ISO 14119, guard locking: unlocked only once the dangerous movement has ended.
    for turning in ({"rpm": 3500.0, "drive_still": False}, {"rpm": 0.0, "drive_still": False}, {"rpm": 200.0, "drive_still": True},
                    {"moving": True}, {"spindle_on": True}):
        b = Bench()
        b.go(0.5)
        vars(b.s).update(on=True, **turning)
        b.lift = True
        b.ask()
        assert not b.go(5.0, lambda: b.logic.unlock or b.lid.angle > 0.0), turning
        vars(b.s).update(rpm=0.0, drive_still=True, moving=False, spindle_on=False)
        assert b.go(1.0, lambda: b.logic.unlock)
        assert b.go(2.0, lambda: b.lid.angle == sim_lid.OPEN_DEG)


def test_nobody_opens_it_during_a_program():
    b = Bench()
    b.go(0.5)
    b.s.on = b.s.running = True
    b.ask()
    b.s.running = False
    assert not b.go(1.0, lambda: b.logic.unlock) and "program is running" in b.said[0]


def test_shutting_the_lid_starts_nothing():
    # Reference: ISO 12100, an interlocking guard must not start the machine by being shut.
    b = Bench()
    b.go(0.5)
    b.s.on, b.lift = True, True
    b.ask()
    b.go(2.0)
    assert b.logic.state == ll.OPEN and b.logic.hold and b.logic.enable
    b.s.spindle_on = True  # commanded with the lid open
    assert b.go(0.1, lambda: b.logic.abort)
    b.lift = False
    b.go(3.0)
    assert b.lid.hooked and b.logic.hold  # still commanded: shut, but not free
    b.s.spindle_on = False
    b.go(0.1)
    assert not b.logic.hold and b.logic.state == ll.LOCKED


def test_a_request_lapses():
    b = Bench()
    b.go(0.5)
    b.s.rpm = 500.0
    b.ask()
    b.go(float(INC[("LID", "WAIT_S")]) + 1.0)
    b.s.rpm = 0.0
    assert not b.go(2.0, lambda: b.logic.unlock)


def test_the_latch_gets_a_short_pulse():
    # Reference: maker of the latch (IntuiLATHE params/safety.yaml): current for less than 5 s, or the coil burns.
    b = Bench()
    b.go(0.5)
    b.ask()
    b.go(10.0)
    assert not b.logic.unlock and b.lid.angle == sim_lid.AJAR_DEG and b.logic.state == ll.OPEN and b.logic.hold


@pytest.mark.parametrize("trick", ["taped", "bridge"])
def test_a_tricked_sensor_is_found_when_the_lid_opens(trick):
    # Reference: ISO 14119 and ISO 13849-1, two unlike sensors compared with each other (clauses unverified);
    # IntuiLATHE docs/safety.md for the tricks.
    b = Bench()
    b.go(0.5)
    b.s.on = True
    setattr(b.lid, trick, True)
    b.lift = True
    b.ask()
    assert b.go(2.0, lambda: b.logic.state == ll.FAULT) and not b.logic.enable
    b.s.on = b.lift = False
    b.go(2.0)
    assert not b.logic.enable  # shutting the lid does not help
    setattr(b.lid, trick, False)
    assert not b.go(2.0, lambda: b.logic.enable)
    b.lift = True
    b.ask()
    b.go(1.0)
    b.lift = False
    assert b.go(2.0, lambda: b.logic.enable) and b.logic.state == ll.LOCKED


def test_one_tricked_sensor_does_not_shut_an_open_lid():
    for trick in ("taped", "bridge"):
        b = Bench()
        b.go(0.5)
        b.lift = True
        b.ask()
        b.go(2.0)
        setattr(b.lid, trick, True)
        assert not b.go(3.0, lambda: not b.logic.hold)


def test_both_tricked_is_not_seen_before_the_next_opening():
    # The limit of two cheap sensors, kept here so that nobody claims more. No outside reference.
    b = Bench()
    b.go(0.5)
    b.lift = True
    b.ask()
    b.go(2.0)
    b.lid.taped = b.lid.bridge = True
    assert b.go(1.0, lambda: b.logic.state == ll.LOCKED) and b.lid.angle > 0.0
    b.ask()
    assert b.go(2.0, lambda: b.logic.state == ll.FAULT)


def test_both_sensors_are_tried_after_power_up():
    b = Bench(test=1.0)
    b.lid.angle, b.lid.hooked, b.lid._lifted = 40.0, False, True  # found open and shut then: nothing has been tried yet
    assert not b.go(5.0, lambda: b.logic.enable) and b.logic.state == ll.TEST
    b.lift = True
    b.ask()
    b.go(2.0)
    b.lift = False
    assert b.go(3.0, lambda: b.logic.enable) and b.logic.state == ll.LOCKED


def test_off_when_the_lid_is_torn_open_or_the_stop_button_pressed():
    b = Bench()
    b.go(0.5)
    b.s.on = True
    b.force = True
    assert b.go(0.02, lambda: not b.logic.enable) and b.logic.state == ll.LOST
    b.s.on = b.force = False
    b.go(2.0)
    assert b.logic.enable
    b.s.on = b.s.stop = True
    assert b.go(0.01, lambda: not b.logic.enable) and b.logic.state == ll.STOP


def test_live_working_day(lcnc):
    # Reference: motion(9): nothing moves under the inhibit pins; IntuiLATHE docs/safety.md for the rest.
    r = run(lcnc, "working_day")
    assert r["ready"] and r["fast"]
    assert r["angle_while_turning"] == 0.0 and r["state_while_turning"] == ll.WAITING
    assert r["rpm_when_it_opened"] < 3.0
    assert r["state_open"] == ll.OPEN and r["on_while_open"]  # stays switched on and homed
    assert r["moved_while_open"] < 1e-3 and r["rpm_while_open"] < 1.0
    assert r["messages"].count(ll.REASON[ll.OPEN]) == 3  # spindle, move, program
    assert r["locked_again"] and r["moved_after_shutting"] < 1e-3 and r["rpm_after_shutting"] == 0.0
    assert r["x_after_new_start"] == pytest.approx(40.0, abs=1e-3)


def test_live_stop_of_a_program(lcnc):
    # Reference: LinuxCNC G-code docs, M0 waits for cycle start.
    r = run(lcnc, "stop_at_m0")
    assert r["opened"] and r["still_paused"] and r["went_on"]
    assert r["x"] == pytest.approx(30.0, abs=1e-3)


def test_live_bar_pulled_out_against_the_stop(lcnc):
    # Reference: the program (bar_stop_demo.ngc): the stop stands on the spindle axis, 49 mm in front of the jaws, which
    # are at Z -100 (IntuiLATHE). LinuxCNC docs, O codes (if), parameters #5400 and #5420, M2.
    r = run(lcnc, "bar_stop", timeout=100.0)
    assert r["ready"] and r["asks_first"] and r["tool_at_the_check"] != 9  # the first stop is before anything moves
    assert r["first_run_ended"] and r["rpm"] == 0.0
    (q,) = r["tries"]
    for at in (r["stands"], q["stands_shut"]):
        assert at == pytest.approx([0.0, -100.0 + 49.0], abs=1e-3)
    assert q["opened"] and q["on_open"] and q["on_again"] and not q["asks_again"]
    assert q["x_backing_off"] == pytest.approx(0.0, abs=1e-3)
    assert q["faced"] and q["ended"]
    assert len(r["messages"]) == 1 and "start this program again" in r["messages"][0], r["messages"]


def test_live_torn_open_and_stop_button(lcnc):
    # Reference: iocontrol(1): without emc-enable-in LinuxCNC is in emergency stop.
    r = run(lcnc, "forced")
    assert r["off_after_force"] and r["state"] == ll.LOST and not r["on_with_the_lid_open"]
    assert r["on_again"] and r["rpm_after"] == 0.0
    assert r["off_after_stop"] and not r["on_while_pressed"] and r["on_after_release"]


@pytest.mark.parametrize("scenario", ["bridged", "tested"])
def test_live_test_at_start(lcnc, scenario):
    r = run(lcnc, scenario, {("LID", "TEST_AT_START"): "1"})
    assert r["state"] == ll.TEST and not r["on_before_the_test"]
    if scenario == "bridged":
        assert r["state_after_asking"] == ll.FAULT and not r["on_after_the_fault"]
        assert not r["on_without_a_new_try"] and r["on_after_a_good_try"]
    else:
        assert not r["shut_with_a_magnet"] and not r["on_with_a_magnet"] and r["on_after_the_test"]


def test_live_one_dead_sensor_is_not_enough(lcnc):
    r = run(lcnc, "dead_encoder")
    assert r["lid-sim.encoder-dead"] < sim_lid.DRIVE_STILL_RPM  # the drive decides
    assert r["lid-sim.drive-lies"] < 3.0  # the encoder decides
