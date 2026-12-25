#!/usr/bin/env python3
"""Lid of the Intui lathe: what the control does with its two sensors and its latch (HAL component `lid`).

Original code (proprietary, see LICENSE). Design: IntuiLATHE `mechanics/docs/safety.md`. The lid has a cheap electric
latch with a contact, which holds it without power, and a magnet sensor of another kind. On the machine both contacts
and the stop button also take the mains from the drives without any software; this component is the part of the
control beside them:

- it opens the latch only on request, when the spindle encoder and the spindle drive both say that the chuck
  stands, the slides stand and no program runs,
- while the lid is not shut it holds spindle, programs, jogs and homing, and it ends whatever is started in
  that time, so that shutting the lid never starts anything,
- the latch pushes the lid ajar, so both sensors must change each time it opens. One that does not is broken, bridged
  or has a magnet taped to it: the lathe goes off until a later opening shows both change,
- the same try is asked for once after power-up (`TEST_AT_START`),
- a lid that comes open by itself, a pressed stop button or a fault switches the machine off.

`LidLock` holds the logic without LinuxCNC.
"""

from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, fields
from types import SimpleNamespace

LOCKED, WAITING, UNLOCKED, OPEN, TEST, FAULT, STOP, LOST = range(8)
REASON = {
    WAITING: "The lid opens as soon as the chuck stands.",
    UNLOCKED: "The latch of the lid is open. Press the lid shut, then start again.",
    OPEN: "The lid is open. Shut it, then start again.",
    TEST: "Open the lid once and shut it again. This checks the lock after switching on.",
    FAULT: "A sensor of the lid still says shut although the latch was opened. Look for a magnet or a bridged wire "
           "there, then unlock the lid again. The lathe stays off until both sensors change.",
    STOP: "The stop button is pressed. Turn it to release it, then switch on again.",
    LOST: "The lid came open or a sensor lost the signal. The lathe was switched off. Shut the lid, then switch on again.",
}


@dataclass
class LidConfig:
    """[LID] of machine.inc."""

    still_rpm: float  # the spindle encoder counts as standing below this
    still_s: float  # for this long
    wait_s: float  # a request to open the lid lapses after this
    pulse_s: float  # current on the latch; its coil bears less than 5 s
    drop_s: float  # both sensors must have changed this long after the latch opened
    test_at_start: float

    @classmethod
    def from_ini(cls, find) -> "LidConfig":
        values = {}
        for f in fields(cls):
            raw = find("LID", f.name.upper())
            if raw is None:
                raise SystemExit(f"lid: [LID]{f.name.upper()} is missing in the ini")
            values[f.name] = float(raw)
        return cls(**values)


class LidLock:
    """`step` takes the inputs `on` (machine on), `reset` (the operator wants the emergency stop away), `magnet` and
    `latch` (the two sensors, on while the lid is shut), `stop`, `ask`, `rpm` (spindle encoder), `drive_still`, `moving` (slides), `running`
    (a program or an MDI line, not paused) and `spindle_on` (commanded)."""

    def __init__(self, cfg: LidConfig):
        self.cfg = cfg
        self.unlock = False  # current on the latch
        self.hold = True  # spindle, programs, jogs and homing
        self.enable = False  # into the emergency stop
        self.state = OPEN
        self.messages: list[tuple[str, str]] = []
        self.abort = False  # end what was started, set for one step
        self._tested = not cfg.test_at_start
        self._bridged = self._lost = False
        self._free = True  # the lid may be open: from unlocking until it is shut again
        self._trying = False  # the latch was opened, both sensors must change
        self._unlocked_at = 0.0
        self._wanted_until: float | None = None
        self._still_since: float | None = None
        self._ask = self._reset = self._stop = self._busy = False
        self._aborted_at = float("-inf")

    def step(self, now: float, s) -> None:
        self.abort = False
        still = abs(s.rpm) < self.cfg.still_rpm and s.drive_still and not s.moving
        self._still_since = (self._still_since if self._still_since is not None else now) if still else None
        stands = still and now - self._still_since >= self.cfg.still_s

        self._request(now, s, stands)
        self._watch(now, s)

        shut = s.magnet and s.latch
        safe = shut and not self.unlock and self._tested and not (self._bridged or self._lost or s.stop)
        self.state = self._state(s)
        busy = s.running or s.spindle_on
        if not safe:
            self.hold = True
        elif not busy and not s.moving:
            self.hold = False
        self.enable = not (s.stop or self._bridged or self._lost) and (s.on or not self.hold)
        if self.hold and busy and s.on:
            if now - self._aborted_at > 0.5:
                self.abort, self._aborted_at = True, now
            if not self._busy:
                self.messages.append(("error", REASON.get(self.state, REASON[UNLOCKED])))
        self._busy = busy

        if s.stop and not self._stop:
            self.messages.append(("error", REASON[STOP]))
        elif s.reset and not self._reset and not self.enable:
            self.messages.append(("error", REASON.get(self.state, REASON[UNLOCKED])))
        self._stop, self._reset = s.stop, s.reset

    def _request(self, now: float, s, stands: bool) -> None:
        rising, self._ask = s.ask and not self._ask, s.ask
        if rising:
            if s.running:
                self.messages.append(("error", "A program is running. Stop it, then open the lid."))
            elif s.latch and not self.unlock:
                self._wanted_until = now + self.cfg.wait_s
                if not stands:
                    self.messages.append(("info", REASON[WAITING]))
        if self._wanted_until is not None:
            if now > self._wanted_until:
                self._wanted_until = None
            elif stands and not s.spindle_on and not s.running:
                self._wanted_until = None
                self.unlock = self._free = self._trying = True
                self._unlocked_at = now

    def _watch(self, now: float, s) -> None:
        since = now - self._unlocked_at
        self.unlock = self.unlock and since < self.cfg.pulse_s
        if self._trying:
            if not s.magnet and not s.latch:
                self._trying = self._bridged = False
                self._tested = True
            elif since > self.cfg.drop_s:
                self._trying = False
                self._bridged = True
                self.messages.append(("error", REASON[FAULT]))
        if s.magnet and s.latch:
            if not self.unlock:
                self._free = False
            if not s.stop:
                self._lost = False
        elif not self._free and not self._lost and not self._bridged:
            self._lost = True
            self.messages.append(("error", REASON[LOST]))

    def _state(self, s) -> int:
        if self._bridged:
            return FAULT
        if s.stop:
            return STOP
        if self._lost:
            return LOST
        if not s.magnet and not s.latch:
            return OPEN
        if self.unlock or not (s.magnet and s.latch):
            return UNLOCKED
        if self._wanted_until is not None:
            return WAITING
        return LOCKED if self._tested else TEST


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    lid = LidLock(LidConfig.from_ini(linuxcnc.ini(os.environ["INI_FILE_NAME"]).find))
    h = hal.component("lid")
    for name in ("on", "reset", "magnet", "latch", "stop", "ask", "drive-still"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    for name in ("rpm", "vx", "vz"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("unlock", "hold", "enable", "shut"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    h.newpin("state", hal.HAL_S32, hal.HAL_OUT)  # LOCKED .. LOST above
    h["hold"], h["state"] = True, OPEN
    h.ready()
    status, command = linuxcnc.stat(), None
    try:
        while True:
            time.sleep(0.005)
            running = spindle_on = False
            try:
                status.poll()
                running = status.interp_state not in (0, linuxcnc.INTERP_IDLE) and not status.paused
                spindle_on = bool(status.spindle[0]["enabled"])
            except linuxcnc.error:  # LinuxCNC is still starting
                pass
            lid.step(time.monotonic(), SimpleNamespace(
                on=h["on"], reset=h["reset"], magnet=h["magnet"], latch=h["latch"], stop=h["stop"], ask=h["ask"], rpm=h["rpm"],
                drive_still=h["drive-still"], moving=abs(h["vx"]) + abs(h["vz"]) > 1e-3, running=running, spindle_on=spindle_on))
            h["unlock"], h["hold"], h["enable"], h["state"] = lid.unlock, lid.hold, lid.enable, lid.state
            h["shut"] = h["magnet"] and h["latch"]
            if lid.messages or lid.abort:
                command = command or linuxcnc.command()
            if lid.abort:
                command.abort()
            while lid.messages:
                kind, text = lid.messages.pop(0)
                (command.error_msg if kind == "error" else command.display_msg)(text)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
