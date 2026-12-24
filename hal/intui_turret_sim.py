#!/usr/bin/env python3
"""Simulated mechanism of the Intui lathe's turret (HAL component `turret-sim`).

Original code (proprietary, see LICENSE). Geometry from IntuiLATHE `mechanics/params/turret.yaml`.
Turns the motor position into the height and angle of the disc and what the sensor board sees:

    nut travel 0 .. spring_travel          the spring relaxes, the disc still sits
    .. spring_travel + lift                the disc lifts
    further forward                        the dog turns the disc
    reverse                                ball plungers hold the disc while the screw pulls it in

Pins that make things go wrong (set them with `halcmd setp`):

    turret-sim.jam       the motor turns, the mechanism does not follow
    turret-sim.slip      the disc turns on by this many stations while it is pulled in
    turret-sim.chip      a chip falls into the open seat and keeps the disc this far up (mm)
"""

from __future__ import annotations

import os
import sys
import time

from intui_turret import SENSOR_WINDOW_DEG, TurretConfig

SEATED_MM = 0.1  # the board reports "seated" below this lift (assumed)
DETENT_DEG = 5.0  # the ball plungers pull the disc in from this far (assumed)
GROOVE_DEG = 15.0  # 24 grooves in the seat: the disc can also sit between two stations


class TurretMechanism:
    def __init__(self, cfg: TurretConfig, station: int = 1, lifted: bool = False, degrees: float = 0.0,
                 relaxed: float = 0.0):
        self.cfg = cfg
        self.pitch = 360.0 / cfg.stations
        self.nut = cfg.nut_travel if lifted else relaxed
        self.angle = (station - 1) * self.pitch + degrees
        self.jam = False
        self.slip = 0
        self.chip = 0.0
        self._motor = 0.0
        self._forward = lifted
        self._opened = lifted

    def move(self, motor_pos: float) -> None:
        d = (motor_pos - self._motor) / self.cfg.motor_ratio * self.cfg.screw_lead  # mm of the nut
        self._motor = motor_pos
        if self.jam or d == 0.0:
            return
        if d > 0.0:
            lift = min(d, self.cfg.nut_travel - self.nut)
            self.nut += lift
            self._opened = self._opened or self.nut >= self.cfg.nut_travel
            self.angle += (d - lift) / self.cfg.screw_lead * 360.0
            self._forward = True
            return
        if self._forward:
            self._forward = False
            station = round(self.angle / self.pitch) * self.pitch
            near = abs(self.angle - station) <= DETENT_DEG
            self.angle = station if near else round(self.angle / GROOVE_DEG) * GROOVE_DEG
            self.angle += self.slip * self.pitch
        self.nut = max(0.0, self.nut + d)

    @property
    def lift(self) -> float:
        return max(0.0, self.chip if self._opened else 0.0, self.nut - self.cfg.spring_travel)

    @property
    def clamp(self) -> float:
        """Share of the clamp force: the disc spring's force taken as linear over its travel."""
        return max(0.0, 1.0 - self.nut / self.cfg.spring_travel)

    @property
    def seated(self) -> bool:
        return self.lift < SEATED_MM

    @property
    def station(self) -> int:
        n = round(self.angle / self.pitch)
        return n % self.cfg.stations + 1 if abs(self.angle - n * self.pitch) <= SENSOR_WINDOW_DEG else 0


def main() -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
    start = {k: float(ini.find("TURRET_SIM", k) or d) for k, d in
             (("START_STATION", 1), ("START_LIFTED", 0), ("START_DEGREES", 0), ("START_RELAXED", 0))}
    m = TurretMechanism(TurretConfig.from_ini(ini.find), int(start["START_STATION"]),
                        bool(start["START_LIFTED"]), start["START_DEGREES"], start["START_RELAXED"])
    h = hal.component("turret-sim")
    h.newpin("motor-pos", hal.HAL_FLOAT, hal.HAL_IN)
    h.newpin("jam", hal.HAL_BIT, hal.HAL_IN)
    h.newpin("slip", hal.HAL_S32, hal.HAL_IN)
    h.newpin("chip", hal.HAL_FLOAT, hal.HAL_IN)
    h.newpin("station", hal.HAL_S32, hal.HAL_OUT)
    h.newpin("seated", hal.HAL_BIT, hal.HAL_OUT)
    h.newpin("lift", hal.HAL_FLOAT, hal.HAL_OUT)  # mm
    h.newpin("clamp", hal.HAL_FLOAT, hal.HAL_OUT)  # share of the clamp force; the real machine cannot see it
    h.newpin("angle", hal.HAL_FLOAT, hal.HAL_OUT)  # degrees, 0 = station 1 at the work

    def publish() -> None:
        h["station"], h["seated"], h["lift"], h["angle"], h["clamp"] = m.station, m.seated, m.lift, m.angle % 360.0, m.clamp

    publish()
    h.ready()
    try:
        while True:
            m.jam, m.slip, m.chip = h["jam"], h["slip"], h["chip"]
            m.move(h["motor-pos"])
            publish()
            time.sleep(0.002)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
