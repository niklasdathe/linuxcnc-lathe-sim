"""STEP parts as Vismach nodes. Original code (proprietary, see LICENSE).

The parts stay exact B-reps in a small program beside the scene (`step_surfaces/`, on solidcore, the
kernel of SolidCraft). OpenGL draws triangles, so the scene asks it for the surfaces of each part as
finely as the picture needs: no triangle strays from the true surface by more than `PIXELS` of a pixel,
every corner carries the exact normal of the surface, and the B-rep's edges are drawn as lines. A
part that is seen larger is asked for again, finer, and replaced when the answer is there. Nothing is
written to disk.

Build it once: `cargo build --release` in `vismach/step_surfaces` (or name the program in
STEP_SURFACES).
"""

import atexit
import math
import os
import shutil
import struct
import subprocess
import threading

from OpenGL import GL

HERE = os.path.dirname(os.path.abspath(__file__))
PIXELS = 0.25  # largest distance of the picture from the true surface
FIRST_CHORD = 0.1  # mm, fineness of the first picture
STEP_FINER = 4.0  # each finer version is at least this much finer
FINEST_CHORD = 0.0005  # mm, below the resolution of the machine
EDGE_COLOR = (0.05, 0.06, 0.07)


def program():
    """The path of `step-surfaces`."""
    built = os.path.join(HERE, "step_surfaces", "target", "release", "step-surfaces")
    for path in (os.environ.get("STEP_SURFACES"), built, shutil.which("step-surfaces")):
        if path and os.path.isfile(path):
            return path
    raise RuntimeError(
        "step-surfaces is not built: run `cargo build --release` in vismach/step_surfaces (Rust from https://rustup.rs)"
    )


class Surfaces:
    """The surfaces of one part at one fineness, as OpenGL takes them."""

    def __init__(self, chord, vertices, corners, edges):
        self.chord, self.vertices, self.corners, self.edges = chord, vertices, corners, edges

    def points(self):
        """The corners of the triangles, points on the exact surface."""
        return [v[3:] for v in struct.iter_unpack("<6f", self.vertices)]


class Kernel:
    """The running program and the parts it holds. `part(path)` before the first `ask`."""

    def __init__(self):
        self.paths, self.run, self.answers, self.reader = [], None, {}, None
        self.ready = threading.Condition()

    def part(self, path):
        path = os.path.abspath(path)
        if not os.path.isfile(path):
            raise FileNotFoundError(path)
        if path not in self.paths:
            if self.run:
                raise RuntimeError("the scene is already drawn")
            self.paths.append(path)
        return self.paths.index(path)

    def ask(self, index, chord):
        if self.run is None:
            self.run = subprocess.Popen([program(), *self.paths], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            atexit.register(self.close)
            self.reader = threading.Thread(target=self._read, daemon=True)
            self.reader.start()
        self.run.stdin.write(b"%d %.9g\n" % (index, chord))
        self.run.stdin.flush()

    def _read(self):
        out = self.run.stdout
        while True:
            head = out.read(24)
            if len(head) < 24:
                break
            index, chord, vertices, corners, edges, error = struct.unpack("<If4I", head)
            got = Surfaces(chord, out.read(24 * vertices), out.read(4 * corners), out.read(12 * edges))
            error = out.read(error).decode("utf-8", "replace")
            if error:
                print(f"{self.paths[index]}: {error}", flush=True)
            with self.ready:
                self.answers[index] = got
                self.ready.notify_all()
        with self.ready:
            self.answers[None] = None  # the program has ended
            self.ready.notify_all()

    def take(self, index, wait=False):
        """The newest answer for a part, None when there is none yet."""
        with self.ready:
            if wait:
                self.ready.wait_for(lambda: index in self.answers or None in self.answers)
                if index not in self.answers:
                    raise RuntimeError("step-surfaces has stopped")
            return self.answers.pop(index, None)

    def close(self):
        if self.run is not None:
            self.run.stdin.close()
            self.run.wait(timeout=10)
            self.run.stdout.close()
            self.run = None


KERNEL = Kernel()


def points(path, chord=FIRST_CHORD):
    """Points of a STEP part's surfaces, for tests and measuring."""
    kernel = Kernel()
    index = kernel.part(path)
    kernel.ask(index, chord)
    got = kernel.take(index, wait=True)
    kernel.close()
    return got.points()


def finished_part():
    """The part named in VISMACH_PART (a STEP file, its axis on Z, the finished front face at z = 0), for the
    scenes to show in the chuck; None without one."""
    path = os.environ.get("VISMACH_PART")
    return StepPart(path) if path else None


def shift(x=0.0, y=0.0, z=0.0, sx=1.0, sy=1.0, sz=1.0):
    """Rows of the matrix that scales and then shifts."""
    return [[sx, 0.0, 0.0, x], [0.0, sy, 0.0, y], [0.0, 0.0, sz, z], [0.0, 0.0, 0.0, 1.0]]


class Shape:
    """One STEP file on the graphics card, shared by all nodes that show it."""

    known = {}

    def __new__(cls, path):
        path = os.path.abspath(path)
        if path not in cls.known:
            self = super().__new__(cls)
            self.index = KERNEL.part(path)
            self.chord = self.asked = None
            self.lists = self.box = None
            cls.known[path] = self
        return cls.known[path]

    def wants(self, chord):
        """Asks for a finer version when the picture needs one."""
        chord = max(chord, FINEST_CHORD)
        if self.asked is None:
            self.asked = FIRST_CHORD
        elif chord < self.asked and self.asked > FINEST_CHORD:
            self.asked = max(min(chord, self.asked / STEP_FINER), FINEST_CHORD)
        else:
            return
        KERNEL.ask(self.index, self.asked)

    def upload(self, wait):
        got = KERNEL.take(self.index, wait)
        if got is None or (self.chord is not None and got.chord >= self.chord):
            return
        if self.box is None:
            p = got.points() or [(0.0, 0.0, 0.0)]
            self.box = [min(q[k] for q in p) for k in range(3)], [max(q[k] for q in p) for k in range(3)]
        if self.lists is None:
            self.lists = GL.glGenLists(2)
        GL.glPushClientAttrib(GL.GL_CLIENT_VERTEX_ARRAY_BIT)
        GL.glNewList(self.lists, GL.GL_COMPILE)
        if got.corners:
            GL.glInterleavedArrays(GL.GL_N3F_V3F, 0, got.vertices)
            GL.glDrawElements(GL.GL_TRIANGLES, len(got.corners) // 4, GL.GL_UNSIGNED_INT, got.corners)
        GL.glEndList()
        GL.glNewList(self.lists + 1, GL.GL_COMPILE)
        if got.edges:
            GL.glInterleavedArrays(GL.GL_V3F, 0, got.edges)
            GL.glDrawArrays(GL.GL_LINES, 0, len(got.edges) // 12)
        GL.glEndList()
        GL.glPopClientAttrib()
        self.chord = got.chord


def needed_chord(box):
    """Chord in the units of the current model frame that is `PIXELS` on the screen where the box comes
    nearest to the eye; None when the box is out of the picture."""
    view = GL.glGetDoublev(GL.GL_MODELVIEW_MATRIX)
    lens = GL.glGetDoublev(GL.GL_PROJECTION_MATRIX)
    height = GL.glGetIntegerv(GL.GL_VIEWPORT)[3]
    lo, hi = box
    eye, out = [], [0] * 6
    for i in range(8):
        p = [(lo, hi)[i >> k & 1][k] for k in range(3)] + [1.0]
        q = [sum(p[j] * view[j][k] for j in range(4)) for k in range(4)]
        c = [sum(q[j] * lens[j][k] for j in range(4)) for k in range(4)]
        eye.append(-q[2])
        for k in range(3):
            out[2 * k] += c[k] < -c[3]
            out[2 * k + 1] += c[k] > c[3]
    if 8 in out:
        return None
    # one unit of the model at its largest, on the screen
    unit = max(math.sqrt(sum(view[j][k] ** 2 for k in range(3))) for j in range(3))
    size = unit * lens[1][1] * height / 2.0
    if lens[3][3] == 0.0:  # perspective; a part round the eye counts as a tenth of its depth away
        size /= max(min(eye), 0.1 * max(eye), 1e-6)
    return PIXELS / size


class StepPart:
    """A STEP file in the scene. `matrix` gives the rows that place it in the parent's frame."""

    def __init__(self, path, matrix=None):
        self.shape = Shape(path)
        self.matrix = None if matrix is None else [matrix[r][c] for c in range(4) for r in range(4)]

    def draw(self):
        s = self.shape
        GL.glPushMatrix()
        if self.matrix:
            GL.glMultMatrixd(self.matrix)
        if s.box is None:
            if s.asked is None:
                for other in Shape.known.values():  # all at once: the program reads them side by side
                    if other.asked is None:
                        other.wants(FIRST_CHORD)
            s.upload(wait=True)
        chord = needed_chord(s.box)
        if chord is not None:
            s.wants(chord)
            s.upload(wait=False)
            GL.glPushAttrib(GL.GL_ENABLE_BIT | GL.GL_POLYGON_BIT | GL.GL_CURRENT_BIT | GL.GL_LINE_BIT | GL.GL_LIGHTING_BIT)
            GL.glEnable(GL.GL_NORMALIZE)
            GL.glShadeModel(GL.GL_SMOOTH)
            GL.glEnable(GL.GL_POLYGON_OFFSET_FILL)
            GL.glPolygonOffset(1.0, 1.0)
            GL.glCallList(s.lists)
            GL.glDisable(GL.GL_LIGHTING)
            GL.glColor3f(*EDGE_COLOR)
            GL.glCallList(s.lists + 1)
            GL.glPopAttrib()
        GL.glPopMatrix()

    def volume(self):
        return 0.0


# Plain shapes, for what is only a choice of the simulation (bars, simple tools): one STEP file each, scaled

SHAPES = os.path.join(HERE, "models", "shapes")
SHAPE_SIZE = 100.0  # mm: the box is a cube of this size, the cylinder has this radius and length


def box(x1, y1, z1, x2, y2, z2):
    """A box between two corners."""
    k = SHAPE_SIZE
    return StepPart(os.path.join(SHAPES, "box.step"), shift(x1, y1, z1, (x2 - x1) / k, (y2 - y1) / k, (z2 - z1) / k))


def cylinder(z1, r, z2):
    """A cylinder about Z."""
    k = SHAPE_SIZE
    return StepPart(os.path.join(SHAPES, "cylinder.step"), shift(0.0, 0.0, z1, r / k, r / k, (z2 - z1) / k))
