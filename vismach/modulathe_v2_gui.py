#!/usr/bin/env python3
"""Vismach 3D model for ModuLathe v2 (manual QCTP lathe with clamped bar stock).

Original Vismach scene (proprietary, see LICENSE). The machine is the full ModuLathe v2
assembly in `models/step/modulathe_v2` (exact solids and a manifest with their places; from
Maxim Kachurovskiy's MIT-licensed ModuLathe FreeCAD assembly, see SOURCE.md there) with the
chuck IntuiCAM draws in it (`models/step/modulathe_v2/chuck`).

Frames
------
The manifest uses ISO 841 / DIN 66217 lathe axes: +Z along the spindle towards the
tailstock, +X radial towards the cross slide, -Y up, z = 0 on the chuck jaw face. The slides
are moved here from where it has them to pose zero: the tool-tip reference point (20 mm outside the toolpost's
-X face, in its chuck-side -Z face, where the upstream holds its parting blade; IntuiCAM
issue #234) is at x = 0, z = 0. Groups: `static`, `spindle` (turns
about Z), `carriage_z` (moves in Z), `cross_slide_x` (moves in X on the carriage) and
`tailstock` (fixed here).

This scene's world frame is the LinuxCNC machine frame (machine zero = 0, 0):

* the bar stock sticks out `STOCK_STICKOUT` mm from the jaw face and machine Z = 0 is
  on its front face, so the static, spindle and tailstock groups are shifted to put
  the jaw face at machine Z = -STOCK_STICKOUT;
* machine X = 0, Z = 0 puts the tool tip on the spindle axis at the stock face;
* `x_pos` moves the cross slide group, `z_pos` the carriage group; the spindle group
  and the stock turn with `spindle_rev`.

The export includes the parts IntuiCAM adds to the upstream assembly (the X stepper, the
X ball nut mounted, controller display, power supplies, M12 head-to-bed rods, spindle
belt, tailstock quill, MT2 live centre and handwheel ...; see SOURCE.md). Left out of it:
`ToolParting20` (a parting blade reaching 32.5 mm past the tip reference) and IntuiCAM's
`TurningToolSDJCR2020K11` (beside it on the toolpost); the sim draws a small turning tool
at the tip instead. Stock stick-out, grip length
and the turning tool are simulation choices, not from the ModuLathe drawings
(unverified).
"""

import json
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
    Scale,
    Translate,
    main,
)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from step_scene import StepPart, box, cylinder, finished_part  # noqa: E402

MODEL_DIR = os.path.join(os.path.dirname(HERE), "models", "step", "modulathe_v2")
LEFT_OUT = ("ToolParting20", "TurningToolSDJCR2020K11")  # on the toolpost; the scene draws its own tool

STOCK_STICKOUT = 40.0  # mm from jaw face to stock front face (machine Z = 0)
GRIP_LENGTH = 24.0  # mm of stock inside the jaws
STOCK_RADIUS = 15.0  # mm, the jaws' inner step radius (chuck_jaw_1 x_min)
TOOLPOST_FACE_X = 20.0  # Toolpost60's -X face at pose zero
TOOLPOST_TOP_Y = 20.0  # Toolpost60's top face at pose zero (-Y up)


def load_model():
    """{group: [(name, file, rows of its matrix)]} at pose zero, in the manifest's order, and the chuck."""
    with open(os.path.join(MODEL_DIR, "manifest.json"), encoding="utf-8") as f:
        instances = json.load(f)["instances"]
    post = next(i for i in instances if i["label"] == "Toolpost60")
    tip = (post["min"][0] - TOOLPOST_FACE_X, post["min"][2])  # where the manifest has the tool tip, x and z
    moved = {"carriage_z": (0.0, tip[1]), "cross_slide_x": tip}
    model = {}
    for i in instances:
        if i["label"] in LEFT_OUT:
            continue
        dx, dz = moved.get(i["group"], (0.0, 0.0))
        rows = [list(r) for r in i["matrix"]]
        rows[0][3] -= dx
        rows[2][3] -= dz
        path = os.path.join(MODEL_DIR, "parts", i["part"] + ".step")
        model.setdefault(i["group"], []).append((i["label"], path, rows))
    for name in ("chuck_body", "chuck_jaw_1", "chuck_jaw_2", "chuck_jaw_3"):
        model["spindle"].append((name, os.path.join(MODEL_DIR, "chuck", name + ".step"), None))
    return model


def draw_group(parts, colors, default, extra=()):
    """All parts of one kinematic group, coloured by part-name prefix, plus `extra` scene nodes that move
    with the group (marker captures for `runner/vismach_poses.py`)."""
    nodes = list(extra)
    for name, path, rows in parts:
        color = next((c for prefix, c in colors if name.startswith(prefix)), default)
        nodes.append(Color(color, [StepPart(path, rows)]))
    return Collection(nodes)


def hal_component():
    comp = hal.component("modulathe_v2_gui")
    comp.newpin("x_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("z_pos", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("spindle_rev", hal.Type.REAL, hal.Dir.IN)
    comp.newpin("tool_station", hal.Type.REAL, hal.Dir.IN)
    comp.ready()
    return comp


def build_model(comp=None, markers=None):
    """The scene. `comp` is the HAL component whose pins drive it (made here when None);
    `markers` maps a group name to extra scene nodes placed in that group's frame,
    which `runner/vismach_poses.py` uses to read the group transforms back."""
    if comp is None:
        comp = hal_component()
    markers = markers or {}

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

    painted = [
        ("Bed", enamel_blue), ("Head", enamel_blue), ("EngineCover", enamel_blue),
        ("Cabinet", enamel_blue), ("Rail", steel_bright), ("DFU", steel_bright),
        ("SFU", steel_bright), ("NEMA", black_oxide), ("Motor1100w", black_oxide),
        ("Encoder", black_oxide), ("chuck_jaw", jaw_steel), ("Spindle", steel_bright),
        ("chuck_body", steel_bright), ("Toolpost", black_oxide), ("Handwheel", brass),
    ]
    parts = load_model()
    # --- the manifest's frame (jaw face z = 0, -Y up, pose zero) ---------------------------------
    part = finished_part()
    part = Translate([part], 0.0, 0.0, STOCK_STICKOUT) if part else cylinder(-GRIP_LENGTH, STOCK_RADIUS, STOCK_STICKOUT)
    stock = Color(stock_steel, [part])
    spinning = HalRotate(
        [draw_group(parts["spindle"], painted, steel_bright, markers.get("spindle", ())), stock],
        comp, "spindle_rev", 360.0, 0.0, 0.0, 1.0,
    )
    headstock_side = Translate(
        [draw_group(parts["static"], painted, cast_iron, markers.get("static", ())), draw_group(parts["tailstock"], painted, cast_iron, markers.get("tailstock", ())), spinning],
        0.0, 0.0, -STOCK_STICKOUT,
    )

    # Turning tool: holder from the toolpost face to the tip, resting on the toolpost
    # top, insert top at centre height, tooltip captured exactly at the tip (0, 0, 0).
    holder = Color(black_oxide, [box(4.0, 2.0, 0.0, TOOLPOST_FACE_X, TOOLPOST_TOP_Y, 12.0)])
    insert = Color(brass, [box(0.0, -1.5, 0.0, 4.0, 1.5, 6.0)])

    x_stage = HalTranslate(
        [draw_group(parts["cross_slide_x"], painted, slide_grey, markers.get("cross_slide_x", ())), holder, insert, tooltip],
        comp, "x_pos", 1.0, 0.0, 0.0,
    )
    z_stage = HalTranslate(
        [draw_group(parts["carriage_z"], painted, cast_iron, markers.get("carriage_z", ())), x_stage],
        comp, "z_pos", 0.0, 0.0, 1.0,
    )

    # The work frame does not turn with the spindle, so the trace shows the X/Z path.
    machine = Collection([headstock_side, z_stage, work])

    # -Y up in the manifest's frame -> +Y up on screen (mirror Y only; X and Z keep ISO 841).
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
    # Default camera: from above (lat -25 looked at the machine from below the bed);
    # override per run with VISMACH_SIZE / VISMACH_LAT / VISMACH_LON.
    main(
        model,
        tooltip,
        work,
        size=float(os.environ.get("VISMACH_SIZE", 600)),
        hud=hud,
        lat=float(os.environ.get("VISMACH_LAT", 30)),
        lon=float(os.environ.get("VISMACH_LON", 20)),
    )
