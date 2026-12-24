"""Motion-level verification against closed-form results and LinuxCNC documentation."""

from __future__ import annotations

import pytest

from helpers import arc_bbox, motion_segments, rest_to_rest_time

HEADER = "G21 G18 G90 G94 G8 G54 G61\n"


# ---------------------------------------------------------------------------------------
# Final position = commanded end point + G54 offset
# ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("mode", ["radius_G8", "diameter_G7"])
def test_final_position_equals_endpoint_plus_g54(sim, machine, mode):
    # Reference: ISO 6983 / LinuxCNC G-code docs: G10 L2 P1 sets the G54 origin in machine
    # coordinates, machine = work + offset; G7 (lathe diameter mode) makes X a diameter
    # so the radial machine position is offset + X/2. Expected values come from the program.
    g54 = (3.0, -10.0)
    if mode == "radius_G8":
        end_work, prog_end = (10.0, -20.0), "G1 X10 Z-20 F600"
        exp = (g54[0] + 10.0, g54[1] - 20.0)
    else:
        end_work, prog_end = (20.0, -20.0), "G7\nG1 X20 Z-20 F600"
        exp = (g54[0] + 10.0, g54[1] - 20.0)
    r = sim(machine, HEADER + f"G0 X6 Z-4\n{prog_end}\nG4 P0.2\nM2\n", g54=g54)
    assert r["ok"], r["errors"]
    assert r["g54_offset_mm"] == pytest.approx(list(g54), abs=1e-6)
    # Tolerance 1e-3 mm: HAL position feedback is the ideal loopback of the command.
    assert r["final"][0] == pytest.approx(exp[0], abs=1e-3)
    assert r["final"][1] == pytest.approx(exp[1], abs=1e-3)


# ---------------------------------------------------------------------------------------
# G2/G3 arcs: observed envelope == closed-form arc bounding box
# ---------------------------------------------------------------------------------------
ARCS = [  # (word, start angle deg in the (Z,X) plane, signed sweep deg; + = CCW = G3)
    ("G3", 0.0, 90.0),
    ("G2", 0.0, -90.0),
    ("G3", 200.0, 270.0),
    ("G2", 30.0, -135.0),
    ("G3", -90.0, 180.0),
]


@pytest.mark.parametrize("word,th0,sweep", ARCS, ids=[f"{w}_{a:g}_{s:g}" for w, a, s in ARCS])
def test_arc_envelope_matches_closed_form_bbox(sim, machine, word, th0, sweep):
    # Reference: closed-form arc bounding box (end points + cardinal points inside the
    # sweep). Direction per ISO 6983 / LinuxCNC: G3 is counter-clockwise seen from +Y,
    # i.e. Z -> X in the right-handed G18 plane; I is the X offset, K the Z offset.
    import math

    zc, xc, rad = -15.0, 15.0, 8.0
    t0, t1 = math.radians(th0), math.radians(th0 + sweep)
    zs, xs = zc + rad * math.cos(t0), xc + rad * math.sin(t0)
    ze, xe = zc + rad * math.cos(t1), xc + rad * math.sin(t1)
    prog = (HEADER + f"G0 X{xs:.6f} Z{zs:.6f}\n{word} X{xe:.6f} Z{ze:.6f} I{xc - xs:.6f} K{zc - zs:.6f} F600\nG4 P0.2\nM2\n")
    r = sim(machine, prog)
    assert r["ok"], r["errors"]
    bx0, bx1, bz0, bz1 = arc_bbox(zc, xc, rad, th0, sweep)
    # the rapid from the machine origin (0, 0) to the arc start is part of the envelope
    ex0, ex1 = min(bx0, 0.0, xs), max(bx1, 0.0, xs)
    ez0, ez1 = min(bz0, 0.0, zs), max(bz1, 0.0, zs)
    x, z = r["series"]["x"], r["series"]["z"]
    # Tolerance 0.01 mm: samples are ~1 ms apart at 10 mm/s feed (<=0.011 mm along the path).
    tol = 0.01
    assert min(x) == pytest.approx(ex0, abs=tol)
    assert max(x) == pytest.approx(ex1, abs=tol)
    assert min(z) == pytest.approx(ez0, abs=tol)
    assert max(z) == pytest.approx(ez1, abs=tol)
    assert r["final"] == pytest.approx([xe, ze], abs=1e-3)


# ---------------------------------------------------------------------------------------
# Soft limits (MIN_LIMIT / MAX_LIMIT from the ini)
# ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("axis,side", [("X", "max"), ("X", "min"), ("Z", "max"), ("Z", "min")])
def test_move_just_outside_soft_limit_is_rejected(sim, ini_info, machine, axis, side):
    # Reference: LinuxCNC INI docs [AXIS_n] MIN_LIMIT/MAX_LIMIT: motion beyond the soft
    # limits is refused. Limits are read from the ini via bin/inivar, not from the code.
    info = ini_info(machine)
    lim = info[f"{axis.lower()}_{side}_mm"]
    target = lim + 0.01 if side == "max" else lim - 0.01
    other = "Z0" if axis == "X" else "X0"
    r = sim(machine, HEADER + f"G0 {other}\nG0 {axis}{target:.4f}\nM2\n")
    assert not r["ok"] and r["errors"], "move outside the soft limit must raise an error"
    series = r["series"][axis.lower()]
    assert max(series) <= info[f"{axis.lower()}_max_mm"] + 1e-6
    assert min(series) >= info[f"{axis.lower()}_min_mm"] - 1e-6


def test_moves_just_inside_all_soft_limits_pass(sim, ini_info, machine):
    info = ini_info(machine)
    d = 0.01
    x_hi, x_lo = info["x_max_mm"] - d, info["x_min_mm"] + d
    z_hi, z_lo = info["z_max_mm"] - d, info["z_min_mm"] + d
    # X goes out again before Z goes back: the Intui lathe's slide would meet its parked tailstock
    prog = HEADER + f"G0 X{x_hi:.4f}\nG0 Z{z_lo:.4f}\nG0 X{x_lo:.4f}\nG0 X{x_hi:.4f}\nG0 Z{z_hi:.4f}\nG4 P0.2\nM2\n"
    r = sim(machine, prog, timeout=180.0)
    assert r["ok"], r["errors"]
    assert max(r["series"]["x"]) == pytest.approx(x_hi, abs=0.005)
    assert min(r["series"]["x"]) == pytest.approx(x_lo, abs=0.005)
    assert min(r["series"]["z"]) == pytest.approx(z_lo, abs=0.005)
    assert max(r["series"]["z"]) == pytest.approx(z_hi, abs=0.005)
    assert r["final"] == pytest.approx([x_hi, z_hi], abs=1e-3)


# ---------------------------------------------------------------------------------------
# Rest-to-rest move time
# ---------------------------------------------------------------------------------------
def test_rest_to_rest_time_matches_trapezoid_closed_form(sim, ini_info, machine):
    # Reference: closed form for a rest-to-rest move limited by v = MAX_VELOCITY and
    # a = MAX_ACCELERATION: t = d/v + v/a if d >= v^2/a else 2*sqrt(d/a). v, a come from the ini.
    info = ini_info(machine)
    v, a = info["x_max_vel_mm_s"], info["x_max_accel_mm_s2"]
    assert (info["z_max_vel_mm_s"], info["z_max_accel_mm_s2"]) == (v, a)
    dc = v * v / a  # critical distance between triangular and trapezoidal profiles
    moves = [("X", 0.5 * dc), ("Z", 0.5 * dc)]
    if 3.0 * dc <= info["x_max_mm"]:
        moves.append(("X", 3.0 * dc))
    zmax_travel = -info["z_min_mm"]
    moves.append(("Z", 3.0 * dc if 3.0 * dc <= zmax_travel else 1.2 * dc))
    prog = HEADER
    pos = {"X": 0.0, "Z": 0.0}
    expect = []
    for axis, d in moves:
        target = d if axis == "X" else -d
        prog += f"G0 {axis}{target:.6f}\nG4 P0.4\nG0 {axis}0\nG4 P0.4\n"
        expect += [d, d]
    prog += "M2\n"
    r = sim(machine, prog, timeout=240.0)
    assert r["ok"], r["errors"]
    segs = motion_segments(r["series"]["t"], r["series"]["vel"])
    assert len(segs) == len(expect), (segs, expect)
    for (t0, t1), d in zip(segs, expect):
        want = rest_to_rest_time(d, v, a)
        # Tolerance: 3 % + 15 ms (stat polling jitter ~1-2 ms per edge plus the 1 ms servo period).
        assert (t1 - t0) == pytest.approx(want, rel=0.03, abs=0.015), (d, t1 - t0, want)
