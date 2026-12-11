#!/usr/bin/env python3
"""Vismach 3D model for ModuLathe v2 (manual QCTP lathe with clamped bar stock).

Clean-room original Vismach scene (MIT OR Apache-2.0).
Envelope dimensions match `configs/modulathe_v2/machine.inc`:
- Spindle speed cap: 2000 rpm, 100 mm 3-jaw chuck
- Clamped bar stock rendered inside the jaws (`-grip_length .. stock_front`)
"""

import os

import hal
from vismach import (
    Box,
    Capture,
    Collection,
    Color,
    CylinderZ,
    HalRotate,
    HalTranslate,
    Hud,
    Rotate,
    Translate,
    main,
)


def build_model():
    comp = hal.component("modulathe_v2_gui")
    comp.newpin("x_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("z_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("spindle_rev", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("tool_station", hal.Type.REAL, hal.Dir.IN)
    comp.ready()

    tooltip = Capture()
    work = Capture()

    # Palette
    cast_iron = (0.24, 0.27, 0.31, 1.0)
    enamel_blue = (0.14, 0.34, 0.56, 1.0)
    steel_bright = (0.76, 0.78, 0.82, 1.0)
    jaw_steel = (0.38, 0.40, 0.44, 1.0)
    brass = (0.85, 0.68, 0.22, 1.0)
    stock_steel = (0.62, 0.66, 0.72, 1.0)
    black_oxide = (0.12, 0.12, 0.14, 1.0)

    # Machine bed & headstock (fixed in world frame; Z=0 near chuck/part datum)
    bed_rail_front = Box(-55.0, -90.0, -240.0, -18.0, -56.0, 120.0)
    bed_rail_rear = Box(18.0, -90.0, -240.0, 55.0, -56.0, 120.0)
    bed_base = Box(-70.0, -125.0, -250.0, 70.0, -90.0, 130.0)
    headstock_housing = Box(-68.0, -56.0, -235.0, 68.0, 65.0, -100.0)
    spindle_nose = CylinderZ(-100.0, 26.0, -78.0, 26.0)

    fixed_frame = Collection([
        Color(cast_iron, [bed_rail_front, bed_rail_rear]),
        Color(enamel_blue, [bed_base, headstock_housing]),
        Color(steel_bright, [spindle_nose]),
    ])

    # 3-jaw 100 mm chuck & clamped bar stock extending into jaws (-grip_length .. 0)
    chuck_face_z = -36.0
    grip_length = 24.0
    stock_radius = 16.0
    stock_front_z = 26.0

    chuck_body = Color(steel_bright, [CylinderZ(-78.0, 50.0, chuck_face_z, 50.0)])

    jaws = []
    for idx in range(3):
        jaw_step_1 = Box(-7.0, stock_radius, chuck_face_z - 6.0, 7.0, stock_radius + 14.0, chuck_face_z + 10.0)
        jaw_step_2 = Box(-7.0, stock_radius + 10.0, chuck_face_z - 12.0, 7.0, 48.0, chuck_face_z + 2.0)
        jaws.append(Rotate([Color(jaw_steel, [jaw_step_1, jaw_step_2])], idx * 120.0, 0.0, 0.0, 1.0))

    # Bar stock extends through the gripped length inside the chuck jaws
    clamped_bar = Color(
        stock_steel,
        [CylinderZ(chuck_face_z - grip_length, stock_radius, stock_front_z, stock_radius)],
    )

    spindle_group = HalRotate(
        [chuck_body, Collection(jaws), clamped_bar],
        comp,
        "spindle_rev",
        360.0,
        0.0,
        0.0,
        1.0,
    )

    # Moving Z carriage and X cross-slide with QCTP toolpost
    carriage_saddle = Color(
        cast_iron,
        [Box(-75.0, -60.0, -45.0, 75.0, -34.0, 45.0)],
    )
    cross_slide = Color(
        jaw_steel,
        [Box(-30.0, -34.0, -24.0, 95.0, -14.0, 24.0)],
    )
    qctp_block = Color(
        black_oxide,
        [Box(-2.0, -14.0, -16.0, 42.0, 14.0, 16.0)],
    )
    tool_shank = Color(
        jaw_steel,
        [Box(-2.0, -6.0, -6.0, 32.0, 6.0, 6.0)],
    )
    insert = Color(
        brass,
        [Box(-3.0, -1.5, -2.5, 2.0, 1.5, 2.5)],
    )

    x_stage = HalTranslate(
        [cross_slide, qctp_block, tool_shank, insert, tooltip],
        comp,
        "x_pos",
        1.0,
        0.0,
        0.0,
    )
    z_stage = HalTranslate(
        [carriage_saddle, x_stage],
        comp,
        "z_pos",
        0.0,
        0.0,
        1.0,
    )

    model = Collection([
        fixed_frame,
        spindle_group,
        work,  # fixed work frame: the tool trace is the X/Z path, not a helix
        Translate([z_stage], 0.0, 0.0, 0.0),
    ])

    hud = Hud()
    hud.show("ModuLathe v2 — QCTP Simulation (X/Z metric)")
    hud.add_pin("X = {:.3f} mm", "modulathe_v2_gui.x_pos")
    hud.add_pin("Z = {:.3f} mm", "modulathe_v2_gui.z_pos")
    hud.add_pin("Tool T{:.0f}", "modulathe_v2_gui.tool_station")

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
        lat=float(os.environ.get("VISMACH_LAT", -15)),
        lon=float(os.environ.get("VISMACH_LON", 0)),
    )
