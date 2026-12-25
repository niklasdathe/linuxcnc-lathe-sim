#!/usr/bin/env python3
"""Vismach 3D model for the parametric 6-station desktop turret lathe.

Clean-room original Vismach scene (proprietary, see LICENSE).
Features an 80 mm 3-jaw chuck with clamped bar stock extending inside the jaws
(`-grip_length .. stock_front`) and a 6-station rotating disc turret along Z.
"""

import os
import sys

import hal
from vismach import (
    Capture,
    Collection,
    Color,
    HalRotate,
    HalTranslate,
    Hud,
    Rotate,
    Translate,
    main,
)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from step_scene import box, cylinder, finished_part  # noqa: E402


def build_model():
    comp = hal.component("desktop_turret_gui")
    comp.newpin("x_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("z_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("spindle_rev", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("tool_station", hal.Type.REAL, hal.Dir.IN)
    comp.ready()

    tooltip = Capture()
    work = Capture()

    # Palette
    enamel_dark = (0.17, 0.19, 0.22, 1.0)
    enamel_red = (0.66, 0.14, 0.16, 1.0)
    steel_bright = (0.78, 0.80, 0.84, 1.0)
    jaw_steel = (0.36, 0.38, 0.42, 1.0)
    carbide_gold = (0.88, 0.72, 0.24, 1.0)
    stock_steel = (0.64, 0.68, 0.74, 1.0)
    turret_anodized = (0.25, 0.29, 0.34, 1.0)

    # Enclosure & slant bed base
    base = box(-80.0, -105.0, -165.0, 95.0, -68.0, 75.0)
    ways = box(-48.0, -68.0, -160.0, 52.0, -45.0, 70.0)
    headstock = box(-55.0, -45.0, -160.0, 55.0, 58.0, -68.0)
    spindle_collar = cylinder(-68.0, 22.0, -52.0)

    fixed_frame = Collection([
        Color(enamel_dark, [base, ways]),
        Color(enamel_red, [headstock]),
        Color(steel_bright, [spindle_collar]),
    ])

    # 80 mm 3-jaw chuck & clamped bar stock (-grip_length .. stock_front)
    chuck_face_z = -24.0
    grip_length = 20.0
    stock_radius = 16.0
    stock_front_z = 20.0

    chuck_body = Color(steel_bright, [cylinder(-52.0, 40.0, chuck_face_z)])

    jaws = []
    for idx in range(3):
        grip_step = box(-6.0, stock_radius, chuck_face_z - 5.0, 6.0, stock_radius + 11.0, chuck_face_z + 8.0)
        heel = box(-6.0, stock_radius + 9.0, chuck_face_z - 10.0, 6.0, 38.0, chuck_face_z + 2.0)
        jaws.append(Rotate([Color(jaw_steel, [grip_step, heel])], idx * 120.0, 0.0, 0.0, 1.0))

    part = finished_part()
    part = Translate([part], 0.0, 0.0, stock_front_z) if part else cylinder(chuck_face_z - grip_length, stock_radius, stock_front_z)
    clamped_bar = Color(stock_steel, [part])

    spindle_group = HalRotate(
        [chuck_body, Collection(jaws), clamped_bar],
        comp,
        "spindle_rev",
        360.0,
        0.0,
        0.0,
        1.0,
    )

    # Moving Z carriage, X cross-slide & 6-station indexing disc turret
    saddle = Color(enamel_dark, [box(-40.0, -48.0, -32.0, 88.0, -28.0, 32.0)])
    cross_slide = Color(jaw_steel, [box(-10.0, -28.0, -22.0, 92.0, -10.0, 22.0)])

    turret_radius = 34.0
    turret_hub = Color(turret_anodized, [cylinder(-18.0, turret_radius, 18.0)])
    stations = []
    for idx in range(6):
        holder = Color(jaw_steel, [box(-turret_radius - 18.0, -5.0, -6.0, -turret_radius + 4.0, 5.0, 6.0)])
        tip = Color(carbide_gold, [box(-turret_radius - 22.0, -2.0, -2.5, -turret_radius - 17.0, 2.0, 2.5)])
        stations.append(Rotate([holder, tip], idx * 60.0, 0.0, 0.0, 1.0))

    turret_disc = Translate(
        [
            HalRotate(
                [turret_hub, Collection(stations)],
                comp,
                "tool_station",
                -60.0,
                0.0,
                0.0,
                1.0,
            ),
            Translate([tooltip], -turret_radius - 22.0, 0.0, 0.0),
        ],
        turret_radius + 22.0,
        0.0,
        0.0,
    )

    x_stage = HalTranslate([cross_slide, turret_disc], comp, "x_pos", 1.0, 0.0, 0.0)
    z_stage = HalTranslate([saddle, x_stage], comp, "z_pos", 0.0, 0.0, 1.0)

    model = Collection([
        fixed_frame,
        spindle_group,
        work,  # fixed work frame: the tool trace is the X/Z path, not a helix
        z_stage,
    ])

    hud = Hud()
    hud.show("Desktop Turret Lathe (6-station X/Z metric)")
    hud.add_pin("X = {:.3f} mm", "desktop_turret_gui.x_pos")
    hud.add_pin("Z = {:.3f} mm", "desktop_turret_gui.z_pos")
    hud.add_pin("Station T{:.0f}", "desktop_turret_gui.tool_station")

    # Lay the spindle (model Z) along the screen's horizontal axis, chuck on the left.
    model = Rotate([model], 90.0, 0.0, 1.0, 0.0)

    return model, tooltip, work, hud


if __name__ == "__main__":
    model, tooltip, work, hud = build_model()
    # Default camera; override per run with VISMACH_SIZE / VISMACH_LAT / VISMACH_LON.
    main(
        model,
        tooltip,
        work,
        size=float(os.environ.get("VISMACH_SIZE", 300)),
        hud=hud,
        lat=float(os.environ.get("VISMACH_LAT", 30)),
        lon=float(os.environ.get("VISMACH_LON", -25)),
    )
