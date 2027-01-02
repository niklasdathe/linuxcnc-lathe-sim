#!/usr/bin/env python3
"""Mains of the drives and axis positions of the real Intui lathe (HAL components `power` and `spindle-load`).

Original code (proprietary, see LICENSE). Design: IntuiLATHE `mechanics/docs/safety.md` and `control-board.md`. The drives
have no safe torque off input, so an open lid or a pressed stop button takes the mains from them through two contactors,
without any software. The axes then lose their position in LinuxCNC. The encoders keep it (battery), so this component:

- closes the contactors only on the operator's request, with the lid shut, and only when both report "open" before,
- waits until the axis drives answer, reads both absolute positions over RS485 and hands them to LinuxCNC,
- lets the machine out of the emergency stop only then,
- checks at every opening of the lid and every press of the stop button that the contacts alone have opened both contactors,
- compares drive and LinuxCNC while the slides stand: lost steps switch the machine off,
- brakes the spindle with its drive before the contactors open when LinuxCNC itself asks for the stop.

`DrivePower` holds the logic without LinuxCNC.
"""

from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, fields
from types import SimpleNamespace

OFF, CLOSING, WAKING, READY, STOPPING, CHECKING, FAULT = range(7)
AXES = ("x", "z")
ENCODER = 131072  # counts per turn: 17 bit, StepperOnline A6 manual
TEXT = {
    "waking": "The drives start. This takes about {:.0f} seconds.",
    "hangs": "A contactor of the drives is still closed although it should be open. Its contacts may be welded. The lathe stays off: "
             "have it repaired.",
    "channel": "Lid and stop button did not open both contactors by themselves. A contact is stuck or bridged. The lathe stays off: "
               "have it repaired.",
    "blind": "The contactors are closed, but their own contacts still say open. That wire is broken or bridged, so a welded contactor "
             "would not be noticed. The lathe stays off: have it repaired.",
    "silent": "The {} drive does not answer. Check its cable and its display, then switch on again.",
    "alarm": "A drive reports an alarm. Read its display. After an encoder alarm the position is lost: see the lathe's manual.",
    "outside": "The {} drive says {:.1f} mm, which is outside the travel. Its zero has to be set again. Homing is locked, jog slowly.",
    "steps": "{} stands {:.2f} mm away from where LinuxCNC thinks it is. The lathe was switched off. Look for a crash or a loose "
             "belt, then switch on again: the position is read back.",
    "encoder": "The spindle drive turns but the spindle encoder does not. Check belt and encoder. The lathe was switched off.",
}


@dataclass
class PowerConfig:
    """[DRIVES] of machine.inc."""

    lead: float  # mm per turn of the motor
    x_sign: float
    z_sign: float
    x_zero: float  # mm that the drive shows at machine zero
    z_zero: float
    wake_s: float  # the encoders answer this long after switching on
    silent_s: float  # a drive that has not answered by then is reported
    contactor_s: float  # both contactors have opened or closed after this
    lost_mm: float  # a difference this large at standstill is a lost step
    brake_s: float  # longest wait for the spindle before LinuxCNC's own stop takes the mains away
    limits: dict = None  # axis -> (min, max), mm

    @classmethod
    def from_ini(cls, find) -> "PowerConfig":
        values = {}
        for f in fields(cls):
            if f.name == "limits":
                continue
            raw = find("DRIVES", f.name.upper())
            if raw is None:
                raise SystemExit(f"power: [DRIVES]{f.name.upper()} is missing in the ini")
            values[f.name] = float(raw)
        limits = {a: (float(find(f"JOINT_{k}", "MIN_LIMIT")), float(find(f"JOINT_{k}", "MAX_LIMIT"))) for k, a in enumerate(AXES)}
        return cls(**values, limits=limits)

    def position(self, axis: str, counts: int) -> float:
        """Machine position in mm from the counts of the absolute encoder."""
        return getattr(self, f"{axis}_sign") * counts / ENCODER * self.lead - getattr(self, f"{axis}_zero")


class DrivePower:
    """`step` takes `ask` (the operator wants the emergency stop away), `wanted` (LinuxCNC does not ask for a stop), `safe`
    (lid shut and tried, stop button released), `cut` (lid or stop button has opened its contacts), `released` (both
    contactors open), `no_alarm`, `answers` (axis -> the drive answers without errors), `counts` and `steps` (axis -> encoder
    counts, LinuxCNC's step position in mm), `still` (slides), `spindle_still`, `encoder_rpm` and `drive_rpm` (spindle)."""

    def __init__(self, cfg: PowerConfig):
        self.cfg, self.state = cfg, OFF
        self.close = False  # common return of both contactors
        self.talk = False  # ask the axis drives for their position
        self.offset = {a: 0.0 for a in AXES}
        self.valid = False  # positions read and within the travel
        self.messages: list[tuple[str, str]] = []
        self.cancel = False  # take the operator's request back, set for one step: it must not come true later by itself
        self._ask = self._cut = False
        self._since: float | None = None
        self._good = 0.0
        self._last = None
        self._apart = self._odd = None

    @property
    def ok(self) -> bool:
        return self.state == READY

    def _go(self, now: float, state: int) -> None:
        self.state, self._since = state, now

    def _say(self, key: str, *a, kind: str = "error") -> None:
        self.messages.append((kind, TEXT[key].format(*a)))

    def _open(self, now: float, state: int = OFF) -> None:
        self.close = self.talk = False
        self.cancel = True
        self._go(now, state)

    def step(self, now: float, s) -> None:
        self._since = now if self._since is None else self._since
        c, since = self.cfg, now - self._since
        rising, self._ask = s.ask and not self._ask, s.ask
        self.cancel = False
        if self.state in (CLOSING, WAKING, READY, STOPPING) and s.cut:
            # the contacts must do it alone: this output stays closed for a moment
            self.valid = False
            return self._go(now, CHECKING)
        if self.state == CHECKING:
            if s.released:
                self._open(now)
            elif since > c.contactor_s:
                self._say("channel")
                self._open(now, FAULT)
        elif self.state == OFF:
            if since > c.contactor_s and not s.released:
                self._say("hangs")
                self._open(now, FAULT)
            elif rising and s.safe and s.released:
                self.close, self.valid = True, False
                self._go(now, CLOSING)
                self._say("waking", c.wake_s, kind="info")
            elif s.ask:
                self.cancel = True
        elif self.state == FAULT:
            self.cancel = s.ask
        elif self.state == CLOSING:
            if since > c.contactor_s:  # one mirror contact cannot tell whether both have closed: the drives will
                self._go(now, WAKING)
        elif self.state == WAKING:
            self._wake(now, since, s)
        elif self.state == READY:
            self._watch(now, s)
        elif self.state == STOPPING:
            if s.spindle_still or since > c.brake_s:
                self._open(now)

    def _wake(self, now: float, since: float, s) -> None:
        c = self.cfg
        if not s.wanted:
            return self._open(now)
        if since < c.wake_s:
            return
        self.talk = True
        counts = tuple(s.counts[a] for a in AXES)
        if not (all(s.answers.values()) and s.no_alarm) or self._last is None or max(abs(p - q) for p, q in zip(counts, self._last)) > 40:
            self._good, self._last = now, counts  # 40 counts: 1.5 um of trembling
            if since > c.silent_s:
                quiet = [a for a in AXES if not s.answers[a]]
                self._say("silent", quiet[0].upper()) if quiet else self._say("alarm")
                self._last = None
                self._open(now)
            return
        if now - self._good < 0.3:
            return
        self._last, self.valid = None, True
        for a in AXES:
            at = c.position(a, s.counts[a])
            self.offset[a] = at - s.steps[a]
            low, high = c.limits[a]
            if not low - 1.0 <= at <= high + 1.0:
                self.valid = False
                self._say("outside", a.upper(), at)
        self._apart = self._odd = None
        self._go(now, READY)

    def _watch(self, now: float, s) -> None:
        c = self.cfg
        if not s.wanted:
            return self._go(now, STOPPING)
        if s.released:  # the drives answer, so there is power
            self._say("blind")
            return self._open(now, FAULT)
        if not s.no_alarm:
            self._say("alarm")
            return self._open(now)
        quiet = [a for a in AXES if not s.answers[a]]
        if quiet:
            self._say("silent", quiet[0].upper())
            return self._open(now)
        far = {a: c.position(a, s.counts[a]) - s.steps[a] - self.offset[a] for a in AXES}
        bad = [a for a in AXES if abs(far[a]) > c.lost_mm]
        self._apart = (self._apart if self._apart is not None else now) if bad and s.still else None
        if self._apart is not None and now - self._apart > 0.5:
            self._say("steps", bad[0].upper(), abs(far[bad[0]]))
            return self._open(now)
        odd = abs(s.drive_rpm) > 100.0 and abs(s.encoder_rpm) < 1.0
        self._odd = (self._odd if self._odd is not None else now) if odd else None
        if self._odd is not None and now - self._odd > 0.5:
            self._say("encoder")
            self._go(now, STOPPING)


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
    power = DrivePower(PowerConfig.from_ini(ini.find))
    rated, belt = float(ini.find("SPINDLE_DRIVE", "RATED_NM")), float(ini.find("SPINDLE_DRIVE", "BELT"))
    h = hal.component("power")
    for name in ("ask", "wanted", "lid-ok", "lid-shut", "latch", "magnet", "after-stop", "released", "no-alarm", "x-answers", "z-answers", "still",
                 "spindle-still", "machine-on"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    for name in ("x-counts", "z-counts", "spindle-drive-rpm", "spindle-drive-torque"):
        h.newpin(name, hal.HAL_S32, hal.HAL_IN)
    for name in ("x-steps", "z-steps", "spindle-cmd", "encoder-rpm", "vx", "vz"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("close", "talk", "ok", "valid", "lock-homing", "stop-pressed", "axes-on", "spindle-on"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for name in ("x-offset", "z-offset", "x-drive", "z-drive"):  # x-drive: what the encoder says, for setting the zero
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    h.newpin("state", hal.HAL_S32, hal.HAL_OUT)
    # the same pins as the simulated machine's spindle_load.py, so that screens need not know the difference
    load = hal.component("spindle-load")
    for name in ("percent", "torque"):
        load.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)
    h["lock-homing"] = True
    load.ready()
    h.ready()
    command, status, turned = None, linuxcnc.stat(), 0.0
    try:
        while True:
            time.sleep(0.005)
            if status is not None:  # the inputs mean nothing before LinuxCNC runs
                try:
                    status.poll()
                except linuxcnc.error:
                    continue
                # LinuxCNC's task answers before its start script has loaded the last HAL file and started the threads
                # (`halcmd start`). Until then every input is still off, which would look like a welded contactor.
                if not hal.get_value("motion.servo.last-period"):
                    continue
                status = None
            now = time.monotonic()
            pressed = h["latch"] and not h["after-stop"]
            power.step(now, SimpleNamespace(
                ask=h["ask"], wanted=h["wanted"], safe=h["lid-ok"] and h["lid-shut"] and not pressed,
                cut=not (h["after-stop"] and h["magnet"]), released=h["released"], no_alarm=h["no-alarm"],
                answers={a: h[f"{a}-answers"] for a in AXES}, counts={a: h[f"{a}-counts"] for a in AXES},
                steps={a: h[f"{a}-steps"] for a in AXES}, still=abs(h["vx"]) + abs(h["vz"]) < 1e-6, spindle_still=h["spindle-still"],
                encoder_rpm=h["encoder-rpm"], drive_rpm=h["spindle-drive-rpm"]))
            h["close"], h["talk"], h["state"] = power.close, power.talk, power.state
            for a in AXES:
                h[f"{a}-offset"], h[f"{a}-drive"] = power.offset[a], power.cfg.position(a, h[f"{a}-counts"])
            h["valid"], h["lock-homing"], h["stop-pressed"] = power.valid, not power.valid, pressed
            h["ok"] = power.ok  # after the offsets
            h["axes-on"] = power.ok and h["machine-on"]
            # the drive holds and brakes the spindle while it turns; at rest the chuck is free to turn by hand
            if h["spindle-cmd"] != 0.0 or not h["spindle-still"]:
                turned = now
            h["spindle-on"] = power.state in (READY, STOPPING) and now - turned < 0.5
            torque = abs(h["spindle-drive-torque"]) / 1000.0
            load["percent"], load["torque"] = 100.0 * torque, torque * rated * belt
            if power.cancel:
                command = command or linuxcnc.command()
                command.state(linuxcnc.STATE_ESTOP)
            while power.messages:
                kind, text = power.messages.pop(0)
                command = command or linuxcnc.command()
                (command.error_msg if kind == "error" else command.display_msg)(text)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
