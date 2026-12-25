#!/usr/bin/env python3
"""Simulated lid of the Intui lathe with its latch, its two sensors and its hinge (HAL component `lid-sim`).

Original code (proprietary, see LICENSE). The latch is that of a parcel locker (IntuiLATHE `mechanics/params/safety.yaml`):
its hook holds the lid without power, a short pulse frees it and pushes the lid ajar, and it catches again when the
lid is shut. Its contact and a magnet sensor report. Pins to play the operator, and somebody who tricks the sensors:

    lid-sim.open          lift the lid, and shut it again; it moves only when the latch is free
    lid-sim.taped-magnet  a magnet is taped to the magnet sensor
    lid-sim.bridge        the wires of the latch's contact are bridged
    lid-sim.force         the lid is torn open against the latch
    lid-sim.encoder-dead  the spindle encoder shows no movement
    lid-sim.drive-lies    the spindle drive says that it stands
"""

from __future__ import annotations

import sys
import time

OPEN_DEG = 78.0  # IntuiLATHE mechanics/design/enclosure.py
AJAR_DEG = 2.0  # assumed: the latch pushes the front of the lid out by some 20 mm
OPEN_S = 0.8  # assumed, by hand
MAGNET_DEG = 1.0  # assumed: the sensor sees its magnet up to some 10 mm
DRIVE_STILL_RPM = 10.0 / 1.5  # the drive's "zero speed" output: 10 rpm of the motor, belt 1.5:1 (IntuiLATHE)


class Lid:
    def __init__(self):
        self.angle = 0.0
        self.hooked = True
        self.taped = self.bridge = False
        self._lifted = False

    def move(self, dt: float, coil: bool, lift: bool, force: bool = False) -> None:
        if coil or force:
            self.hooked = False
        turn = OPEN_DEG / OPEN_S * dt
        if not self.hooked:
            if lift or force:
                self.angle = min(OPEN_DEG, self.angle + turn)
                self._lifted = True
            elif self._lifted:  # put down and pressed shut
                self.angle = max(0.0, self.angle - turn)
                if self.angle == 0.0 and not coil:
                    self.hooked, self._lifted = True, False
            else:
                self.angle = min(AJAR_DEG, self.angle + turn)

    @property
    def magnet(self) -> bool:
        return self.taped or self.angle < MAGNET_DEG

    @property
    def latch(self) -> bool:
        return self.bridge or self.hooked


def main() -> int:
    import hal  # noqa: PLC0415

    lid = Lid()
    h = hal.component("lid-sim")
    for name in ("coil", "open", "taped-magnet", "bridge", "force", "encoder-dead", "drive-lies"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_IN)
    h.newpin("rpm", hal.HAL_FLOAT, hal.HAL_IN)
    for name in ("magnet", "latch", "drive-still"):
        h.newpin(name, hal.HAL_BIT, hal.HAL_OUT)
    for name in ("angle", "encoder-rpm"):
        h.newpin(name, hal.HAL_FLOAT, hal.HAL_OUT)

    def publish() -> None:
        h["magnet"], h["latch"], h["angle"] = lid.magnet, lid.latch, lid.angle
        h["encoder-rpm"] = 0.0 if h["encoder-dead"] else h["rpm"]
        h["drive-still"] = h["drive-lies"] or abs(h["rpm"]) < DRIVE_STILL_RPM

    publish()
    h.ready()
    last = time.monotonic()
    try:
        while True:
            time.sleep(0.005)
            now = time.monotonic()
            lid.bridge, lid.taped = h["bridge"], h["taped-magnet"]
            lid.move(now - last, h["coil"], h["open"], h["force"])
            last = now
            publish()
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
