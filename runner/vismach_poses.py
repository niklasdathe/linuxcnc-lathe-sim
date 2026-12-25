#!/usr/bin/env python3
"""Read a machine's group transforms back from Vismach (closed-loop phase C1).

Original program (proprietary, see LICENSE). It is the reference IntuiCAM's machine twin is
checked against: LinuxCNC's own `vismach.py` scene classes (`HalTranslate`, `HalRotate`,
`Translate`, `Scale`, `Rotate`, `Capture`, `invert`) build the scene of
`vismach/modulathe_v2_gui.py` (or, with `--machine intui-lathe`, `vismach/intui_lathe_gui.py`) and traverse it on a real OpenGL matrix stack (Mesa through
GLFW, a hidden window on the X display). Nothing of LinuxCNC is copied: `vismach.py` is
loaded from the LinuxCNC tree given on the command line (`--vismach`, or
`$LINUXCNC_DIR/lib/python/vismach.py`) and run as it is.

Only the GUI modules `vismach.py` imports at the top (`rs274.OpenGLTk`, `glnav`, and
`hal` when no LinuxCNC build is on the path) are replaced by empty stand-ins; the scene
classes do not use them. The HAL component is a dict holding the pin values.

Markers: three corners of the axis-aligned box of one part per group (ModuLathe: `Head`,
`TailstockPlate`, `ShaftKey4x4`, `MiddlePlate`, `Toolpost60`, `TopPlate`), taken from the
STEP file the scene loads, are placed in that group's frame as `Translate([Capture()])`
nodes. Each pose sets the pins, traverses the scene from an identity model-view matrix and
writes every marker, and the scene's own `tooltip` capture, in the scene's `work` frame
(the LinuxCNC machine frame), with Vismach's own `invert` the way its GUI computes the
tool position: `p_machine = [0 0 0 1] · capture · invert(work)`.

Poses: a 5 × 4 grid over the ini's X/Z soft limits with assorted spindle angles, and,
with `--trace`, evenly spaced rows of a `run_sim.py --trace` CSV (pins from `x_mm`,
`z_mm`, `spindle_revs`, `tool`); each trace pose keeps its CSV row so the consumer can
drive its own model from the same row.

    DISPLAY=:99 python3 runner/vismach_poses.py --vismach /tmp/lcnc/lib/python/vismach.py \\
        --trace run.trace.csv.gz --rows 25 --out poses.json
"""

import argparse
import csv
import gzip
import importlib.util
import io
import json
import os
import platform
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Scene and models, and per machine (marker group, part): parts whose box is bounded by plane
# faces, so the box of their corners is exact.
MACHINES = {
    "modulathe-v2": ("modulathe_v2", [
        ("static", "Head"),
        ("tailstock", "TailstockPlate"),
        ("spindle", "ShaftKey4x4"),
        ("carriage_z", "MiddlePlate"),
        ("cross_slide_x", "Toolpost60"),
        ("cross_slide_x", "TopPlate"),
    ]),
    "intui-lathe": ("intui_lathe", [
        ("static", "z_shoulder"),
        ("tailstock", "tailstock"),
        ("spindle", "chuck_jaw_1"),
        ("carriage_z", "x_shoulder"),
        ("cross_slide_x", "x_lip"),
        ("turret_disc", "turret_disc"),
        ("turret_tools", "station_1"),
    ]),
}
# Box corners per part: for each axis "min" or "max".
CORNERS = [("min", "min", "min"), ("max", "max", "max"), ("min", "max", "max")]

# Spread over the ModuLathe v2 soft limits ([AXIS_X] -5 .. 75, [AXIS_Z] -120 .. 280 of
# configs/modulathe_v2/machine.inc) and beyond them, so the kinematics are compared away
# from the travel too.
X_GRID = [-5.0, 29.0, 63.0, 97.0, 131.0]
Z_GRID = [-385.0, -252.0, -118.0, 15.0]
# (angle, lift) of the simulated turret, only read by the Intui lathe's scene
TURRET = [(0.0, 0.0), (45.0, 0.0), (112.5, 2.8), (270.0, 0.0), (315.0, 2.8), (20.0, 1.4)]
SPINDLE_REVS = [0.0, 0.125, 0.3, 0.5, 1.75, -0.2, 2.6, 0.0625, 3.9, -1.33]


def part_box(machine, group, name):
    """Box of a part in its group's frame, from its STEP file."""
    from step_scene import points  # vismach/, on the path since the scene was loaded

    if machine == "intui-lathe":
        path, rows = os.path.join(ROOT, "vismach", "models", "intui_lathe", group, name + ".step"), None
    else:
        parts = sys.modules["modulathe_v2_gui"].load_model()[group]
        path, rows = next((p, m) for n, p, m in parts if n == name)
    at = points(path)
    if rows:
        at = [[sum(r[k] * q[k] for k in range(3)) + r[3] for r in rows[:3]] for q in at]
    return [min(q[j] for q in at) for j in range(3)], [max(q[j] for q in at) for j in range(3)]


def load_vismach(path):
    """Import LinuxCNC's vismach.py with stand-ins for its GUI-only imports."""
    rs274 = types.ModuleType("rs274")
    opengltk = types.ModuleType("rs274.OpenGLTk")

    class Opengl:  # base class of vismach.O (the Tk widget), unused here
        pass

    opengltk.Opengl = Opengl
    rs274.OpenGLTk = opengltk
    sys.modules.setdefault("rs274", rs274)
    sys.modules.setdefault("rs274.OpenGLTk", opengltk)
    sys.modules.setdefault("glnav", types.ModuleType("glnav"))
    try:
        import hal  # noqa: F401  (a LinuxCNC build on the path)
    except ImportError:
        hal = types.ModuleType("hal")

        class component(dict):  # noqa: N801  (vismach tests isinstance(x, hal.component))
            pass

        hal.component = component
        sys.modules["hal"] = hal
    try:
        import tkinter  # noqa: F401
    except ImportError:
        sys.modules["tkinter"] = types.ModuleType("tkinter")
    spec = importlib.util.spec_from_file_location("vismach", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["vismach"] = module
    spec.loader.exec_module(module)
    return module


def load_scene_module(name):
    path = os.path.join(ROOT, "vismach", name + "_gui.py")
    spec = importlib.util.spec_from_file_location(name + "_gui", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name + "_gui"] = module
    spec.loader.exec_module(module)
    # only the places are read back: nothing has to be drawn
    sys.modules["step_scene"].StepPart.draw = lambda self: None
    return module


def gl_context():
    """A current OpenGL context in a hidden window: GLFW when installed, else GLUT
    (PyOpenGL's, e.g. Ubuntu's python3-opengl with freeglut). Returns a closer."""
    try:
        import glfw
    except ImportError:
        glfw = None
    if glfw is not None:
        if not glfw.init():
            raise SystemExit("GLFW could not start (is DISPLAY set to a running X server?)")
        glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
        window = glfw.create_window(64, 64, "vismach_poses", None, None)
        if not window:
            raise SystemExit("GLFW could not open an OpenGL window")
        glfw.make_context_current(window)

        def close():
            glfw.destroy_window(window)
            glfw.terminate()

        return close
    from OpenGL import GLUT

    GLUT.glutInit([sys.argv[0]])
    GLUT.glutInitDisplayMode(GLUT.GLUT_RGBA | GLUT.GLUT_DEPTH)
    GLUT.glutInitWindowSize(64, 64)
    GLUT.glutCreateWindow(b"vismach_poses")
    # freeglut's teardown under Xvfb raises an X error (MIT-SHM put on a gone window) after
    # the work is done, which would turn the exit status to 1: leave without it.

    def close():
        sys.stdout.flush()
        os._exit(0)

    return close


def read_trace_rows(path, count):
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", newline="") as f:
        text = f.read()
    lines = text.splitlines()
    header, body = lines[0], [l for l in lines[1:] if l.strip()]
    if count >= len(body):
        picks = list(range(len(body)))
    else:
        picks = [round(i * (len(body) - 1) / (count - 1)) for i in range(count)]
    rows = []
    for i in picks:
        values = next(csv.DictReader(io.StringIO(header + "\n" + body[i] + "\n")))
        rows.append((body[i], values))
    return header, rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    default_vismach = os.path.join(os.environ.get("LINUXCNC_DIR", ""), "lib", "python", "vismach.py")
    ap.add_argument("--vismach", default=default_vismach, help="LinuxCNC's lib/python/vismach.py")
    ap.add_argument("--machine", default="modulathe-v2", choices=sorted(MACHINES))
    ap.add_argument("--linuxcnc-commit", default="", help="recorded in the output")
    ap.add_argument("--trace", help="run_sim.py --trace CSV (.csv or .csv.gz)")
    ap.add_argument("--trace-name", help="name recorded for the trace (default: file name)")
    ap.add_argument("--rows", type=int, default=25, help="trace rows to sample")
    ap.add_argument("--no-grid", action="store_true", help="only the trace rows")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    if not os.path.isfile(args.vismach):
        raise SystemExit(f"vismach.py not found: {args.vismach!r} (set --vismach or LINUXCNC_DIR)")
    close_gl = gl_context()
    vismach = load_vismach(args.vismach)
    from OpenGL.GL import GL_MODELVIEW, GL_RENDERER, GL_VERSION, glGetString, glLoadIdentity, glMatrixMode

    name, marker_parts = MACHINES[args.machine]
    scene = load_scene_module(name)

    markers = []
    nodes = {}
    for group, stem in marker_parts:
        lo, hi = part_box(args.machine, group, stem)
        for corner in CORNERS:
            point = [lo[j] if corner[j] == "min" else hi[j] for j in range(3)]
            capture = vismach.Capture()
            nodes.setdefault(group, []).append(vismach.Translate([capture], *point))
            markers.append(
                {
                    "name": f"{stem}.{'_'.join(corner)}",
                    "group": group,
                    "part": stem,
                    "corner": list(corner),
                    "point": point,
                    "capture": capture,
                }
            )

    comp = {"x_pos": 0.0, "z_pos": 0.0, "spindle_rev": 0.0, "tool_station": 0.0, "turret_angle": 0.0, "turret_lift": 0.0,
            "tailstock_shift": 0.0, "quill_shift": 0.0, "lid_angle": 0.0}
    if isinstance(getattr(sys.modules["hal"], "component", None), type) and issubclass(
        sys.modules["hal"].component, dict
    ):
        comp = sys.modules["hal"].component(comp)
    model, tooltip, work, _hud = scene.build_model(comp=comp, markers=nodes)
    # Vismach's GUI traverses Collection([model, world]) (vismach.main), so the scene's top
    # node is applied as a child; do the same
    root = vismach.Collection([model])

    def evaluate(x, z, revs, tool):
        comp.update(x_pos=x, z_pos=z, spindle_rev=revs, tool_station=tool)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        root.traverse()
        view2work = vismach.invert(work.t)

        def in_work(capture):
            m = capture.t
            return [
                float(sum(m[3][k] * view2work[k][j] for k in range(4))) for j in range(3)
            ]

        return {
            "tooltip": in_work(tooltip),
            "markers": {mk["name"]: in_work(mk["capture"]) for mk in markers},
        }

    out = {
        "reference": "LinuxCNC vismach.py scene classes on an OpenGL matrix stack",
        "vismach": "/".join(os.path.abspath(args.vismach).split(os.sep)[-3:]),
        "linuxcnc_commit": args.linuxcnc_commit,
        "gl_renderer": glGetString(GL_RENDERER).decode(),
        "gl_version": glGetString(GL_VERSION).decode(),
        "python": platform.python_version(),
        "scene": f"vismach/{name}_gui.py",
        "stock_stickout_mm": scene.STOCK_STICKOUT,
        "frame": "LinuxCNC machine frame (the scene's work capture), mm",
        "markers": [{k: v for k, v in mk.items() if k != "capture"} for mk in markers],
        "poses": [],
    }
    if not args.no_grid:
        i = 0
        for x in X_GRID:
            for z in Z_GRID:
                revs = SPINDLE_REVS[i % len(SPINDLE_REVS)]
                pose = {"kind": "grid", "x_pos": x, "z_pos": z, "spindle_rev": revs, "tool_station": 1.0}
                if args.machine == "intui-lathe":
                    pose["turret_angle"], pose["turret_lift"] = TURRET[i % len(TURRET)]
                    comp.update(turret_angle=pose["turret_angle"], turret_lift=pose["turret_lift"])
                pose.update(evaluate(x, z, revs, 1.0))
                out["poses"].append(pose)
                i += 1
    if args.trace:
        header, rows = read_trace_rows(args.trace, args.rows)
        out["trace"] = {"name": args.trace_name or os.path.basename(args.trace), "header": header}
        for line, v in rows:
            x, z, revs, tool = float(v["x_mm"]), float(v["z_mm"]), float(v["spindle_revs"]), float(v["tool"])
            pose = {"kind": "trace", "csv": line, "x_pos": x, "z_pos": z, "spindle_rev": revs, "tool_station": tool}
            pose.update(evaluate(x, z, revs, tool))
            out["poses"].append(pose)

    with open(args.out, "w") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    print(f"{len(out['poses'])} poses, {len(markers)} markers -> {args.out}")
    close_gl()


if __name__ == "__main__":
    main()
