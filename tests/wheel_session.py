#!/usr/bin/env python3
"""A LinuxCNC session of the Intui lathe that plays a hand at the wheel, for test_hand_wheel.py.

Original test tooling (proprietary, see LICENSE). As lid_session.py: `run(lcnc, "name")` starts the headless configuration with
the function `name` below as its display program and returns what it wrote down. Expected values are in the tests.
"""

from __future__ import annotations

import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, "runner"), os.path.join(REPO, "hal")]

import lid_session  # noqa: E402


def run(lcnc_dir: str, scenario: str, **kw) -> dict:
    return lid_session.run(lcnc_dir, scenario, script=os.path.abspath(__file__), timeout=150.0, **kw)


class Hand(lid_session.Desk):
    clicks = 0

    def look(self) -> None:
        try:
            self.s.poll()
        except self.l.error:
            return
        x, z = self.s.actual_position[0], self.s.actual_position[2]
        self.series.append([time.monotonic() - self.t0, x, z, self.pin("wheel.state"), self.pin("wheel.feed"), self.pin("spindle-load.percent")])
        while (m := self.e.poll()) is not None:
            self.log.append(m[1].strip())

    def at(self) -> list[float]:
        self.s.poll()
        return [self.s.position[0], self.s.position[2]]

    def manual(self) -> None:
        self.c.mode(self.l.MODE_MANUAL)
        self.c.wait_complete(1.0)
        self.c.teleop_enable(1)
        self.c.wait_complete(1.0)

    def start(self, diameter: float, length: float, material: int = 0, tool: int = 1, at: tuple[float, float] = (60.0, 0.0)) -> bool:
        ok = self.ready()
        self.mdi("G21 G18 G90 G8 G94 G54")
        self.pause(0.2)
        self.mdi("G53 G0 X60")
        self.wait(lambda: abs(self.at()[0] - 60.0) < 1e-3)
        self.mdi(f"T{tool} M6 G43")
        self.wait(lambda: self.s.tool_in_spindle == tool and self.s.interp_state == self.l.INTERP_IDLE, 30.0)
        self.mdi(f"G53 G0 Z{at[1]}")
        self.wait(lambda: abs(self.at()[1] - at[1]) < 1e-3)
        self.mdi(f"G53 G0 X{at[0]}")
        self.wait(lambda: abs(self.at()[0] - at[0]) < 1e-3)
        self.manual()
        for pin, value in (("spindle-load.stock-diameter", diameter), ("spindle-load.stock-length", length),
                           ("spindle-load.stock-front", -100.0 + length)):
            self.set(pin, value)
        self.set("wheel.on", 1)
        self.bar(diameter, length, material)
        return ok

    def bar(self, diameter: float, length: float, material: int = 0) -> None:
        for pin, value in (("diameter", diameter), ("length", length), ("material", material), ("new", 1)):
            self.set(f"wheel.bar-{pin}", value)
        self.pause(0.05)
        self.set("wheel.bar-new", 0)

    def switch(self, axis: str | None) -> None:
        for a in "xz":
            self.set(f"wheel.on-{a}", int(a == axis))
        self.pause(0.05)

    def turn(self, axis: str, clicks: int, per_s: float = 500.0, step: float = 0.01) -> list:
        """Turns the wheel and waits until the slide stands. Gives the place, the states seen on the way and their value."""
        self.switch(axis)
        self.set("wheel.step", step)
        states: dict[int, float] = {}
        end, done, t = abs(clicks), 0, time.monotonic()
        while done < end:
            due = min(end, int((time.monotonic() - t) * per_s))
            Hand.clicks += (due - done) * (1 if clicks > 0 else -1)
            done = due
            self.set("wheel.counts", Hand.clicks)
            self.look()
            states[int(self.pin("wheel.state"))] = self.pin("wheel.limit")
            time.sleep(0.004)
        last, since = self.at(), time.monotonic()
        while time.monotonic() - since < 0.15:
            time.sleep(0.01)
            self.look()
            states[int(self.pin("wheel.state"))] = self.pin("wheel.limit")
            if (now := self.at()) != last:
                last, since = now, time.monotonic()
        return [last, sorted(states.items())]

    def spindle(self, rpm: float, word: str = "M3") -> None:
        self.mdi(f"{word} S{rpm:g}" if rpm else "M5")
        self.wait(lambda: abs(abs(self.rpm()) - rpm) < 5.0, 10.0)
        self.manual()
        self.pause(0.1)


def off_and_plain(d: Hand) -> dict:
    """The wheel without manual machining, with the switch in each place, and without safe mode."""
    r = {"ready": d.start(30.0, 60.0, at=(50.0, 0.0))}
    d.set("wheel.on", 0)
    d.pause(0.1)
    r["off"] = d.turn("x", -100)
    d.set("wheel.on", 1)
    d.pause(0.1)
    r["x"] = d.turn("x", -100)
    r["middle"] = d.turn(None, 100)
    r["z"] = d.turn("z", 50, step=0.1)
    d.set("wheel.safe", 0)
    r["past_the_end"] = d.turn("x", 4000, step=0.1, per_s=2000)
    return r


def obstacles(d: Hand) -> dict:
    """Against the bar at rest, the jaws, the tailstock, the end of the travel. The bar's front is at Z -20."""
    r = {"ready": d.start(30.0, 80.0, at=(20.0, -50.0))}
    r["bar_at_rest"] = d.turn("x", -2000)
    r["back"] = d.turn("x", 1000)
    r["end_by_the_jaws"] = d.turn("z", -600, step=0.1, per_s=350)
    d.set("wheel.tail", 300)
    d.set("tailstock.position", 300)
    r["tailstock"] = d.turn("z", 2200, step=0.1, per_s=350)
    r["on_after"] = bool(d.s.enabled)
    return r


def cuts(d: Hand) -> dict:
    """A cut that is allowed, one too deep, one with the spindle too fast, and the spindle backwards. The bar's front is at Z -20."""
    r = {"ready": d.start(30.0, 80.0, at=(20.0, -10.0))}
    d.spindle(1000)
    d.turn("x", -1200)  # diameter 28: 1 mm deep
    n = len(d.series)
    d.turn("z", -900)  # up to 1 mm in front of the bar
    r["along"] = d.turn("z", -1500, per_s=300)
    inside = [p for p in d.series[n:] if p[2] < -21.0 and p[4] > 0.0]
    r["load"] = max(p[5] for p in inside)
    r["feed"] = (inside[-1][2] - inside[0][2]) / (inside[-1][0] - inside[0][0]) * 60.0 / 1000.0  # mm per turn
    r["feed_said"] = [min(p[4] for p in inside), max(p[4] for p in inside)]
    d.turn("x", 100)
    d.turn("z", 250, step=0.1)
    d.turn("x", -350)  # diameter 25.5: 1.25 deep into the piece that is 28 thick
    r["too_deep"] = d.turn("z", -2000)
    d.turn("x", 1500)
    d.turn("z", -350, step=0.1)
    d.spindle(3500)
    r["too_fast"] = d.turn("x", -1500)
    d.turn("x", 300)
    d.spindle(800, "M4")
    r["backwards"] = d.turn("x", -1500)
    r["on_after"] = bool(d.s.enabled)
    return r


def other_commands(d: Hand) -> dict:
    """Programs, typed moves and jogs from the keyboard while manual machining is on; the lid."""
    r = {"ready": d.start(30.0, 60.0, at=(40.0, 0.0))}
    x = d.at()[0]
    d.mdi("M3 S500")  # the spindle may be switched like this
    r["spindle"] = d.wait(lambda: d.rpm() > 490)
    r["said_nothing"] = not d.log
    d.mdi("M5")
    d.pause(0.5)
    d.mdi("G0 X10")
    d.pause(0.7)
    d.program("G21 G8 G54\nG0 X10\nM2\n")
    d.pause(0.7)
    d.manual()
    d.c.jog(d.l.JOG_CONTINUOUS, False, 0, -5.0)
    d.pause(1.0)
    d.c.jog(d.l.JOG_STOP, False, 0)
    r["moved"] = abs(d.at()[0] - x)
    d.set("wheel.on", 0)
    d.pause(0.5)
    r["moved_after"] = abs(d.at()[0] - x)
    d.set("wheel.on", 1)
    d.pause(0.1)
    # the wheel still knows where it is
    x = d.at()[0]
    r["wheel_after"] = d.turn("x", -100)[0][0] - x
    # lid open: another bar may be in the chuck
    d.ask()
    d.set("lid-sim.open", 1)
    d.wait(lambda: d.pin("lid-sim.angle") >= 70.0)
    r["known_while_open"] = d.pin("wheel.bar-known")
    r["open"] = d.turn("x", -100)
    d.set("lid-sim.open", 0)
    d.wait(lambda: d.pin("lid.shut") and not d.pin("lid.hold"))
    r["shut"] = d.turn("x", -100)
    d.set("wheel.bar-same", 1)
    d.pause(0.1)
    d.set("wheel.bar-same", 0)
    r["same_bar"] = d.turn("x", -100)
    return r


def program_between(d: Hand) -> dict:
    """A program turns the bar thinner between two times at the wheel. The bar's front is at Z -20."""
    r = {"ready": d.start(30.0, 80.0, at=(20.0, -10.0))}
    d.set("wheel.on", 0)
    passes = "".join(f"G0 X{x} Z-18\nG1 Z-40 F0.2\nG0 X20\n" for x in (14, 13, 12, 11, 10))
    d.program(f"G21 G18 G90 G8 G95 G54\nM3 S1800\n{passes}M5\nG94\nM2\n")
    d.wait(lambda: d.s.interp_state != d.l.INTERP_IDLE, 2.0)
    d.wait(lambda: d.s.interp_state == d.l.INTERP_IDLE, 40.0)
    d.wait(lambda: abs(d.rpm()) < 1.0)
    d.manual()
    d.pause(0.5)
    r["known_after"] = d.pin("wheel.bar-known")
    d.set("wheel.on", 1)
    d.turn("z", 100, step=0.1)
    r["bar_at_rest"] = d.turn("x", -2500)
    d.pause(0.5)
    return r


def after_the_restart(d: Hand) -> dict:
    """LinuxCNC is started again with the same bar in the chuck."""
    r = {"ready": d.ready()}
    look = lambda: [int(d.pin("wheel.bar-known")), int(d.pin("wheel.bar-lost"))]  # noqa: E731
    r["asks"] = look()
    d.mdi("G21 G18 G90 G8 G94 G54")
    d.pause(0.2)
    d.mdi("G53 G0 X60")
    d.wait(lambda: abs(d.at()[0] - 60.0) < 1e-3)
    d.mdi("T1 M6 G43")
    d.wait(lambda: d.s.tool_in_spindle == 1 and d.s.interp_state == d.l.INTERP_IDLE, 30.0)
    for place in ("Z-30", "X20"):
        d.mdi(f"G53 G0 {place}")
        d.pause(0.3)
        d.wait(lambda: d.s.inpos and d.s.interp_state == d.l.INTERP_IDLE)
    d.manual()
    d.set("wheel.on", 1)
    r["before"] = d.turn("x", -100)
    d.set("wheel.bar-same", 1)
    d.pause(0.1)
    d.set("wheel.bar-same", 0)
    r["same"] = look()
    r["bar_at_rest"] = d.turn("x", -2500)
    return r


if __name__ == "__main__":
    lid_session.play(globals(), Hand)
