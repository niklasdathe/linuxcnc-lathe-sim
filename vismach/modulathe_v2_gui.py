#!/usr/bin/env python3
"""Vismach 3D model for ModuLathe v2 (manual QCTP lathe with clamped bar stock).

Original Vismach scene (MIT OR Apache-2.0). The machine parts are the STL meshes in
`vismach/models/modulathe_v2/`, exported by IntuiCAM's ModuLathe v2 machine model,
which follows Maxim Kachurovskiy's MIT-licensed ModuLathe design (see SOURCE.md there).

Frames
------
The STL files use ISO 841 / DIN 66217 lathe axes: +Z along the spindle towards the
tailstock, +X radial towards the cross slide, -Y up, z = 0 on the chuck jaw face.

This scene's world frame is the LinuxCNC machine frame (machine zero = 0, 0):

* the bar stock sticks out `STOCK_STICKOUT` mm from the jaw face and machine Z = 0 is
  on its front face, so the jaw face sits at machine Z = -STOCK_STICKOUT;
* machine X = 0, Z = 0 puts the tool tip on the spindle axis at the stock face;
* `x_pos` moves the cross slide + toolpost + tool along +X, `z_pos` moves the carriage
  and everything on it along +Z; the chuck, jaws, spindle and stock turn with
  `spindle_rev`.

Stock stick-out, grip length and the tool holder are simulation choices, not taken
from the ModuLathe drawings (unverified).
"""

import os
import struct

import hal
from vismach import (
    AsciiSTL,
    Box,
    Capture,
    Collection,
    Color,
    CylinderZ,
    HalRotate,
    HalTranslate,
    Hud,
    Rotate,
    Scale,
    Translate,
    main,
)

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(HERE, "models", "modulathe_v2")

STOCK_STICKOUT = 40.0  # mm from jaw face to stock front face (machine Z = 0)
GRIP_LENGTH = 24.0  # mm of stock inside the jaws
STOCK_RADIUS = 15.0  # mm, the jaws' inner step radius in the STL (chuck_jaw_1 x_min)

# Tool tip in the STL frame at the as-exported carriage/cross-slide pose: on the
# chuck-side face of the toolpost (z = 30), at centre height (y = 0), reaching
# 30 mm out of the toolpost face (x = 50) towards the axis.
TOOL_TIP_STL = (20.0, 0.0, 30.0)


def load_stl(name):
    """Read a binary STL and hand it to Vismach's AsciiSTL (which only parses ASCII)."""
    with open(os.path.join(MODEL_DIR, name + ".stl"), "rb") as f:
        data = f.read()
    (count,) = struct.unpack_from("<I", data, 80)
    lines = []
    for i in range(count):
        vals = struct.unpack_from("<12f", data, 84 + 50 * i)
        lines.append("facet normal %f %f %f" % vals[0:3])
        for k in range(3):
            lines.append("vertex %f %f %f" % vals[3 + 3 * k : 6 + 3 * k])
    return AsciiSTL(data="\n".join(lines))


def build_model():
    comp = hal.component("modulathe_v2_gui")
    comp.newpin("x_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("z_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("spindle_rev", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("tool_station", hal.Type.REAL, hal.Dir.IN)
    comp.ready()

    tooltip = Capture()
    work = Capture()

    cast_iron = (0.24, 0.27, 0.31, 1.0)
    enamel_blue = (0.14, 0.34, 0.56, 1.0)
    steel_bright = (0.76, 0.78, 0.82, 1.0)
    jaw_steel = (0.45, 0.47, 0.52, 1.0)
    slide_grey = (0.55, 0.57, 0.60, 1.0)
    black_oxide = (0.12, 0.12, 0.14, 1.0)
    stock_steel = (0.70, 0.73, 0.78, 1.0)
    brass = (0.85, 0.68, 0.22, 1.0)

    # --- STL frame (jaw face z = 0, -Y up) ------------------------------------------
    fixed = Collection([
        Color(enamel_blue, [load_stl("bed")]),
        Color(enamel_blue, [load_stl("head")]),
        Color(cast_iron, [load_stl("tailstock_body"), load_stl("tailstock_plate")]),
    ])

    stock = Color(stock_steel, [CylinderZ(-GRIP_LENGTH, STOCK_RADIUS, STOCK_STICKOUT, STOCK_RADIUS)])
    spinning = HalRotate(
        [
            Color(steel_bright, [load_stl("spindle"), load_stl("chuck_body")]),
            Color(jaw_steel, [load_stl("chuck_jaw_1"), load_stl("chuck_jaw_2"), load_stl("chuck_jaw_3")]),
            stock,
        ],
        comp, "spindle_rev", 360.0, 0.0, 0.0, 1.0,
    )

    tx, ty, tz = TOOL_TIP_STL
    # Tool holder from the toolpost face (x = 50) to the tip, resting on the toolpost top
    # (y = 20, -Y up) with the insert's top at centre height. tooltip is captured exactly at the tip.
    holder = Color(black_oxide, [Box(tx + 4.0, ty + 2.0, tz, 50.0, 20.0, tz + 12.0)])  # down to the toolpost top (y = 20)
    insert = Color(brass, [Box(tx, ty - 1.5, tz, tx + 4.0, ty + 1.5, tz + 6.0)])
    tip = Translate([tooltip], tx, ty, tz)

    # Place the as-exported moving parts so the tip is at machine X = 0, Z = 0.
    x_group = Translate(
        [Color(slide_grey, [load_stl("cross_slide")]), Color(black_oxide, [load_stl("toolpost")]), holder, insert, tip],
        -tx, 0.0, STOCK_STICKOUT - tz,
    )
    carriage = Translate([Color(cast_iron, [load_stl("carriage")])], 0.0, 0.0, STOCK_STICKOUT - tz)

    x_stage = HalTranslate([x_group], comp, "x_pos", 1.0, 0.0, 0.0)
    z_stage = HalTranslate([carriage, x_stage], comp, "z_pos", 0.0, 0.0, 1.0)

    # Spindle-side parts: shift so the jaw face is at machine Z = -STOCK_STICKOUT.
    headstock_side = Translate([fixed, spinning], 0.0, 0.0, -STOCK_STICKOUT)

    # The work frame does not turn with the spindle, so the trace shows the X/Z path.
    machine = Collection([headstock_side, z_stage, work])

    # -Y up in the STL frame -> +Y up on screen (mirror Y only; X and Z keep ISO 841).
    model = Scale([machine], 1.0, -1.0, 1.0)

    hud = Hud()
    hud.show("ModuLathe v2  QCTP Simulation (X/Z metric)")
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
        size=float(os.environ.get("VISMACH_SIZE", 600)),
        hud=hud,
        lat=float(os.environ.get("VISMACH_LAT", -25)),
        lon=float(os.environ.get("VISMACH_LON", 0)),
    )
