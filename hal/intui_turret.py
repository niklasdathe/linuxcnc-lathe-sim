#!/usr/bin/env python3
"""Tool-change sequence of the Intui lathe's turret (HAL component `turret`).

Original code (proprietary, see LICENSE). The mechanism is the design in IntuiLATHE
`mechanics/turret`: one stepper motor drives the nut of a screw on the disc's shaft.

    forward   the disc spring relaxes, the disc lifts out of its seat, a dog then turns the disc
    reverse   ball plungers hold the disc, the screw pulls it back into the seat and clamps

After every power-up the disc is tightened once at clamping speed over the whole spring travel, before motion is
allowed: the sensors see that the disc is seated, not that it is clamped (IntuiLATHE issue 72, decided in its PR 94).
A disc that is clamped already only stalls the motor.

So a change is: lift, turn (one direction only), reverse, clamp. The component sees what the
real machine will show it: the station and "seated" from the sensor board and the position of
the motor. It moves the motor through a position planner (`simple_tp`). `intui_turret_sim.py`
stands in for the mechanism; the real one takes its place on the same pins.

`TurretSequence` holds the logic without LinuxCNC, so it is tested without it as well.
"""

from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, fields
from types import SimpleNamespace

# turret.state
UNKNOWN, LOCKED, LIFT, TURN, REVERSE, CLAMP, SEARCH, UNLOCKED, TIGHTEN = range(9)
STATE_NAMES = ("unknown", "clamped", "lifting", "turning", "reversing", "clamping", "searching", "not clamped", "tightening")
MOVING = (LIFT, TURN, REVERSE, CLAMP, SEARCH, TIGHTEN)

# turret.fault
OK, X_NOT_SAFE, NO_STATION, NOT_LIFTED, WRONG_STATION, NOT_SEATED, INTERRUPTED, NOT_TURNING = range(8)

SETTLE_S = 0.05  # the sensors are read this long after the motor stops
SENSOR_WINDOW_DEG = 4.0  # the board reports a station within +- this angle (assumed)


@dataclass
class TurretConfig:
    """[TURRET] of machine.inc."""

    stations: int = 8
    lift: float = 2.8  # mm
    spring_travel: float = 0.530  # mm
    screw_lead: float = 5.0  # mm per turn of the worm wheel
    motor_ratio: float = 120.0  # motor turns per turn of the worm wheel
    fast_rpm: float = 2000.0
    clamp_rpm: float = 300.0
    search_rpm: float = 1000.0
    clamp_share: float = 0.6  # last share of the spring travel, driven at clamp_rpm
    safe_x: float = 52.0  # mm, machine X (radius) from which the disc may turn

    @classmethod
    def from_ini(cls, find) -> "TurretConfig":
        """`find(section, key)` as in `linuxcnc.ini`."""
        values = {}
        for f in fields(cls):
            raw = find("TURRET", f.name.upper())
            if raw is None:
                raise SystemExit(f"turret: [TURRET]{f.name.upper()} is missing in the ini")
            values[f.name] = int(raw) if f.name == "stations" else float(raw)
        return cls(**values)

    @property
    def nut_travel(self) -> float:
        """mm from clamped to the dog: spring travel, then lift."""
        return self.spring_travel + self.lift

    def motor_turns(self, mm: float) -> float:
        return mm / self.screw_lead * self.motor_ratio

    def disc_turns(self, degrees: float) -> float:
        """Motor turns that turn the lifted disc by `degrees`."""
        return degrees / 360.0 * self.motor_ratio


class TurretSequence:
    """Call `step(now, i)` every cycle; outputs are attributes of `self.out`.

    Inputs `i`: on, prepare, change, home (bits), pocket (station asked for), x (mm), station (1..n, 0 =
    between stations), seated (bit), motor_pos (motor turns).
    """

    def __init__(self, cfg: TurretConfig):
        self.cfg = cfg
        self.out = SimpleNamespace(state=UNKNOWN, fault=OK, prepared=False, changed=False, motor_target=0.0,
                                   motor_rpm=cfg.fast_rpm, motor_enable=False)
        self.messages: list[tuple[str, str]] = []  # (kind, text): "error" also ends the program
        self._was = SimpleNamespace(on=False, change=False, home=False)
        self._goal = 0  # station of the running change, 0 = homing only
        self._start = 0.0  # motor position when the disc began to turn
        self._arrived: float | None = None
        self._was_station = 0
        self._found = False
        self._homing = False
        self._tightened = False  # once per power-up

    # ---- outputs derived from the state
    @property
    def locked(self) -> bool:
        return self.out.state == LOCKED

    @property
    def hold_motion(self) -> bool:
        """The disc is loose: no G-code motion."""
        return self.out.state not in (UNKNOWN, LOCKED)

    # ---- helpers
    def _error(self, fault: int, text: str) -> None:
        self.out.fault = fault
        self.messages.append(("error", f"Turret: {text}"))

    def _stop(self, fault: int, text: str) -> None:
        """Stop with the disc loose."""
        self.out.motor_enable = False
        self.out.state = UNLOCKED
        self._error(fault, text + " Motion is held. Move X to "
                    f"{self.cfg.safe_x:g} mm or more and home the turret.")

    def _go(self, state: int, target: float, rpm: float) -> None:
        self.out.state, self.out.motor_target, self.out.motor_rpm = state, target, rpm
        self.out.motor_enable = True
        self._arrived = None

    def _settled(self, now: float, i) -> bool:
        if abs(i.motor_pos - self.out.motor_target) > 1e-3:
            self._arrived = None
            return False
        if self._arrived is None:
            self._arrived = now
        return now - self._arrived >= SETTLE_S

    # ---- requests
    def _request(self, i, pocket: int) -> None:
        """Start a change to `pocket`; 0 = home only."""
        c = self.cfg
        self.out.fault = OK
        self._goal = pocket
        if self.locked and (pocket == 0 or i.station == pocket):
            return self._finish()
        if i.x < c.safe_x - 1e-6:
            return self._error(X_NOT_SAFE, f"X is at {i.x:.1f} mm (radius). The disc turns only from {c.safe_x:g} mm outwards.")
        if self.locked:
            self._lift(i)
        else:
            # the height of the disc is not known: go forward until a sensor sees the disc turn in
            reach = c.motor_turns(c.nut_travel) + c.disc_turns(360.0 / c.stations + 4 * SENSOR_WINDOW_DEG)
            self._was_station, self._found, self._homing = i.station, False, True
            self._go(SEARCH, i.motor_pos + reach, c.search_rpm)

    def _lift(self, i) -> None:
        c = self.cfg
        self._homing = False
        steps = (self._goal - i.station) % c.stations
        self._start = i.motor_pos + c.motor_turns(c.nut_travel)
        self._go(LIFT, self._start + c.disc_turns(steps * 360.0 / c.stations), c.fast_rpm)

    def _finish(self) -> None:
        self.out.state = LOCKED
        self.out.motor_enable = False
        self.out.changed = self._was.change

    # ---- the cycle
    def step(self, now: float, i) -> None:
        was, c, o = self._was, self.cfg, self.out
        rose = SimpleNamespace(on=i.on and not was.on, change=i.change and not was.change,
                               home=i.home and not was.home)
        dropped = was.change and not i.change
        was.on, was.change, was.home = i.on, i.change, i.home
        if not i.change:
            o.changed = False
        # The next T word waits until the last `changed` is taken back. Without this, `T2 M6 T1 M6`
        # could take the answer to T2 for the answer to T1 and go on with the wrong tool.
        o.prepared = i.prepare and not o.changed

        if not i.on:
            if o.state == TIGHTEN:  # the disc never left its seat: tighten again when the machine is on
                o.state, o.motor_enable = UNKNOWN, False
            elif o.state in MOVING:
                self._stop(INTERRUPTED, "the machine was switched off during a change.")
            return
        if rose.on and o.state in (UNKNOWN, LOCKED):
            if i.seated and i.station:
                o.state = LOCKED
                if not self._tightened:
                    self._go(TIGHTEN, i.motor_pos - c.motor_turns(c.spring_travel), c.clamp_rpm)
            else:
                o.state = UNLOCKED
                self.messages.append(("text", "Turret: the disc is not seated. Motion is held. Move X to "
                                              f"{c.safe_x:g} mm or more and home the turret."))

        if o.state == TIGHTEN:  # the disc does not turn, so X may stand anywhere
            was.change = was.home = False  # a request made meanwhile is answered afterwards
            if self._settled(now, i):
                self._tightened = True
                if i.seated and i.station:
                    self._finish()
                else:
                    self._stop(NOT_SEATED, "the disc is not seated after power-up.")
            return
        if o.state in MOVING:
            if dropped and self._goal:
                return self._stop(INTERRUPTED, "the change was interrupted.")
            if i.x < c.safe_x - 1e-6:
                return self._stop(X_NOT_SAFE, f"X moved to {i.x:.1f} mm during the change.")
            return self._run(now, i)
        if rose.change:
            if i.pocket == 0:  # T0: nothing to turn to
                o.changed = True
            elif not 1 <= i.pocket <= c.stations:
                self._error(NO_STATION, f"the tool is in pocket {i.pocket}, the disc has {c.stations} stations.")
            else:
                self._request(i, i.pocket)
        elif rose.home:
            self._request(i, 0)

    def _run(self, now: float, i) -> None:
        c, o = self.cfg, self.out
        if o.state == LIFT and i.motor_pos >= self._start - 1e-3:
            if i.seated:
                return self._stop(NOT_LIFTED, "the disc did not lift.")
            o.state = TURN
        elif o.state == SEARCH and not self._found:
            if i.station and i.station != self._was_station:
                # the edge of the next station's window: its middle is one window further
                self._found = True
                self._go(SEARCH, i.motor_pos + c.disc_turns(SENSOR_WINDOW_DEG), c.search_rpm)
            self._was_station = i.station
        if not self._settled(now, i):
            return
        if o.state == TURN:
            if i.station != self._goal:
                return self._stop(WRONG_STATION, f"station {i.station or 'unknown'} instead of {self._goal}.")
            self._reverse(i)
        elif o.state == SEARCH:
            if not self._found:
                return self._stop(NOT_TURNING, "the disc did not turn.")
            self._reverse(i)
        elif o.state == REVERSE:
            slow = c.clamp_share * c.spring_travel
            self._go(CLAMP, o.motor_target - c.motor_turns(slow), c.clamp_rpm)
        elif o.state == CLAMP:
            self._tightened = True
            if not i.seated:
                return self._stop(NOT_SEATED, "the disc is not seated. Look for a chip in the seat.")
            if i.station == 0:
                return self._stop(WRONG_STATION, "the disc sits between two stations.")
            if self._goal and i.station != self._goal:
                if self._homing:  # clamped again, now the change itself
                    return self._lift(i)
                return self._stop(WRONG_STATION, f"station {i.station} instead of {self._goal}.")
            self._finish()

    def _reverse(self, i) -> None:
        c = self.cfg
        slow = c.clamp_share * c.spring_travel
        self._go(REVERSE, i.motor_pos - c.motor_turns(c.nut_travel - slow), c.fast_rpm)


class Operator:
    """Operator messages and the program abort through LinuxCNC's Python interface."""

    def __init__(self):
        self._command = None

    def send(self, kind: str, text: str) -> None:
        import linuxcnc  # noqa: PLC0415

        if self._command is None:
            self._command = linuxcnc.command()
        if kind == "error":
            self._command.error_msg(text)
            self._command.abort()
        else:
            self._command.display_msg(text)


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    cfg = TurretConfig.from_ini(linuxcnc.ini(os.environ["INI_FILE_NAME"]).find)
    seq = TurretSequence(cfg)
    h = hal.component("turret")
    for name in ("on", "prepare", "change", "home", "seated"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    for name in ("pocket", "station"):
        h.newpin(name, hal.HAL_S32, hal.HAL_IN)
    for name in ("x", "motor-pos"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("prepared", "changed", "locked", "moving", "hold-motion", "faulted", "motor-enable"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for name in ("state", "fault"):
        h.newpin(name, hal.HAL_S32, hal.HAL_OUT)
    for name in ("motor-target", "motor-vel"):  # turns, turns per second
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    h["motor-vel"] = cfg.fast_rpm / 60.0
    h.ready()
    operator = Operator()
    try:
        while True:
            seq.step(time.monotonic(), SimpleNamespace(
                on=h["on"], prepare=h["prepare"], change=h["change"], home=h["home"], seated=h["seated"], pocket=h["pocket"],
                station=h["station"], x=h["x"], motor_pos=h["motor-pos"]))
            o = seq.out
            h["motor-target"], h["motor-vel"], h["motor-enable"] = o.motor_target, o.motor_rpm / 60.0, o.motor_enable
            h["state"], h["fault"], h["faulted"] = o.state, o.fault, o.fault != OK
            h["locked"], h["moving"], h["hold-motion"] = seq.locked, o.state in MOVING, seq.hold_motion
            h["changed"] = o.changed  # after hold-motion: motion is free before the program goes on
            h["prepared"] = o.prepared
            while seq.messages:
                operator.send(*seq.messages.pop(0))
            time.sleep(0.005)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
