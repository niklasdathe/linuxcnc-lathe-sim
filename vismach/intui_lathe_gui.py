#!/usr/bin/env python3
"""Vismach 3D model of the Intui lathe with its 8-station turret.

Original Vismach scene (proprietary, see LICENSE). The bodies are exported from the machine's own CAD
(IntuiLATHE, `python3 -m design.sim_model`, see SOURCE.md) into `models/intui_lathe/<group>/`; colours, the
turret's index axis and the ends of the bellows come from the `manifest.json` written with them.

Frames
------
STEP files: ISO 841 axes, +Z towards the tailstock, +X away from the spindle axis to the turret, +Y out of
the 45 degree bed, z = 0 on the front of the chuck jaws, slides at pose zero (tool tip on x = 0, z = 0).
Scene: the LinuxCNC machine frame. Machine zero is the tool tip on the spindle axis `STOCK_STICKOUT` mm in
front of the jaws (`configs/intui_lathe/machine.inc`), so everything that stands still is shifted by
-STOCK_STICKOUT.

Groups: `static` stands still, `tailstock` where `tailstock.position` has it (0 shift: parked, as in the files),
its quill run out by `quill_shift` on top, `spindle` turns, `carriage_z` moves
in Z, `cross_slide_x` in X and Z, `turret_disc` and `turret_tools` ride on the cross slide and turn and lift
with the simulated turret (`turret-sim.angle`, `.lift`), `bellows` are stretched between their two ends.
The lid turns about its hinge with `lid-sim.angle`; it is not shown unless VISMACH_LID=1. The bar in the chuck
is a simulation choice; VISMACH_PART=part.step shows a finished part instead, its front face at machine zero.
"""

import json
import os
import sys

import hal
from OpenGL.GL import GL_MODELVIEW, glMatrixMode, glPopMatrix, glPushMatrix, glScalef, glTranslatef
from vismach import Capture, Collection, Color, HalRotate, HalTranslate, Hud, Rotate, Translate, main

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from step_scene import StepPart, cylinder, finished_part  # noqa: E402

MODEL_DIR = os.path.join(HERE, "models", "intui_lathe")
STOCK_STICKOUT = 100.0  # mm, machine zero in front of the jaws: the longest part held in the chuck alone
HINGE = (357.54, -56.26)  # x, y of the lid's hinge in the model's frame (IntuiLATHE mechanics/design/enclosure.py, turned())
GRIP_LENGTH = 19.0  # mm of the bar inside the jaws, which stand 19.5 in front of the chuck body
PINS = ("x_pos", "z_pos", "spindle_rev", "turret_angle", "turret_lift", "tailstock_shift", "quill_shift", "lid_angle")
QUILL = ("tailstock_quill", "live_centre")  # what the quill carries out of the tailstock's head


class Stretch(Collection):
    """A body along `axis`, x or z, from -length (near end) to 0 (far end), stretched between two ends.
    `ends(comp)` gives where the near and the far end stand in the parent's frame."""

    def __init__(self, parts, comp, axis, length, ends):
        super().__init__(parts)
        self.comp, self.axis, self.length, self.ends = comp, axis, length, ends

    def apply(self):
        near, far = self.ends(self.comp)
        k = max(far - near, 1.0) / self.length
        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        if self.axis == "x":
            glTranslatef(far, 0.0, 0.0)
            glScalef(k, 1.0, 1.0)
        else:
            glTranslatef(0.0, 0.0, far)
            glScalef(1.0, 1.0, k)

    def unapply(self):
        glMatrixMode(GL_MODELVIEW)
        glPopMatrix()


def rgb(color):
    return tuple(int(color[k : k + 2], 16) / 255.0 for k in (1, 3, 5)) + (1.0,)


def hal_component():
    comp = hal.component("intui_lathe_gui")
    for pin in PINS:
        comp.newpin(pin, hal.Type.REAL, hal.Dir.IN)
    comp.ready()
    return comp


def build_model(comp=None, markers=None):
    """The scene. `comp` is the HAL component whose pins drive it (made here when None); `markers` maps a
    group name to extra scene nodes placed in that group's frame, which `runner/vismach_poses.py`
    uses to read the group transforms back."""
    if comp is None:
        comp = hal_component()
    markers = markers or {}
    with open(os.path.join(MODEL_DIR, "manifest.json"), encoding="utf-8") as f:
        manifest = json.load(f)

    def group(name, skip=(), only=None):
        parts = [
            Color(rgb(p["color"]), [StepPart(os.path.join(MODEL_DIR, name, p["part"] + ".step"))])
            for p in manifest["parts"]
            if p["group"] == name and p["part"] not in skip and (only is None or p["part"] in only)
        ]
        return Collection([*(markers.get(name, ()) if only is None else ()), *parts])

    def bellows(name):
        q = next(b for b in manifest["bellows"] if b["part"] == name)
        body = Color(rgb(q["color"]), [StepPart(os.path.join(MODEL_DIR, "bellows", name + ".step"))])
        if q["axis"] == "z":  # from the saddle to the right wall, drawn in the machine frame
            return Stretch([body], comp, "z", q["length"], lambda c: (q["near_at"] + c["z_pos"], q["far_at"] - STOCK_STICKOUT))
        # between saddle and cross slide, drawn on the saddle
        near, far = (float(q[end] == "cross_slide_x") for end in ("near_in", "far_in"))
        return Stretch([body], comp, "x", q["length"],
                       lambda c: (q["near_at"] + near * c["x_pos"], q["far_at"] + far * c["x_pos"]))

    tooltip, work = Capture(), Capture()
    grip = manifest["jaw_grip_radius"]
    part = finished_part()
    part = Translate([part], 0.0, 0.0, STOCK_STICKOUT) if part else cylinder(-GRIP_LENGTH, grip, STOCK_STICKOUT)
    bar = Color((0.79, 0.64, 0.36, 1.0), [part])
    spindle = HalRotate([group("spindle"), bar], comp, "spindle_rev", 360.0, 0.0, 0.0, 1.0)
    quill = HalTranslate([group("tailstock", only=QUILL)], comp, "quill_shift", 0.0, 0.0, 1.0)
    tailstock = HalTranslate([group("tailstock", skip=QUILL), quill], comp, "tailstock_shift", 0.0, 0.0, 1.0)
    standing = [group("static"), tailstock, spindle]
    if os.environ.get("VISMACH_LID") == "1":
        lid = Translate([group("lid")], -HINGE[0], -HINGE[1], 0.0)
        lid = HalRotate([lid], comp, "lid_angle", -1.0, 0.0, 0.0, 1.0)
        standing.append(Translate([lid], *HINGE, 0.0))
    standing = Translate(standing, 0.0, 0.0, -STOCK_STICKOUT)

    # The simulated turret counts its angle up with the station; the disc turns negative about +Z.
    turret = manifest["turret"]
    axis = turret["index_axis_x"]
    disc = Translate([group("turret_disc"), group("turret_tools")], -axis, 0.0, 0.0)
    disc = HalRotate([disc], comp, "turret_angle", turret["station_deg"] / 45.0, 0.0, 0.0, 1.0)
    disc = HalTranslate([disc], comp, "turret_lift", 0.0, 0.0, -1.0)
    disc = Translate([disc], axis, 0.0, 0.0)

    x_bellows = [b["part"] for b in manifest["bellows"] if b["axis"] == "x"]
    x_stage = HalTranslate([group("cross_slide_x"), disc, tooltip], comp, "x_pos", 1.0, 0.0, 0.0)
    z_stage = HalTranslate([group("carriage_z"), *map(bellows, x_bellows), x_stage], comp, "z_pos", 0.0, 0.0, 1.0)

    # The work frame does not turn with the spindle, so the trace shows the X/Z path.
    model = Collection([standing, bellows("bellows_z"), z_stage, work])

    hud = Hud()
    hud.show("Intui lathe, 8-station turret (X/Z metric)")
    hud.add_pin("X = {:.3f} mm", "intui_lathe_gui.x_pos")
    hud.add_pin("Z = {:.3f} mm", "intui_lathe_gui.z_pos")
    hud.add_pin("Turret {:.0f} deg", "intui_lathe_gui.turret_angle")

    # As the machine stands: bed at 45 degrees, spindle along the screen with the chuck on the left, seen
    # from the operator's side.
    model = Rotate([Rotate([model], manifest["slope_deg"], 0.0, 0.0, 1.0)], 90.0, 0.0, 1.0, 0.0)
    return model, tooltip, work, hud


if __name__ == "__main__":
    model, tooltip, work, hud = build_model()
    # Default camera; override per run with VISMACH_SIZE / VISMACH_LAT / VISMACH_LON.
    main(
        model,
        tooltip,
        work,
        size=float(os.environ.get("VISMACH_SIZE", 560)),
        hud=hud,
        lat=float(os.environ.get("VISMACH_LAT", 20)),
        lon=float(os.environ.get("VISMACH_LON", 0)),
    )
