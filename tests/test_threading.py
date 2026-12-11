"""G33 / G76 spindle-synchronised threading."""

from __future__ import annotations

import math
import os

import pytest

from conftest import REPO

HEADER = "G21 G18 G90 G94 G8 G54 G61\n"


def _g33_start(z, z0):
    """Index where Z first leaves the G33 start height `z0` after having reached it."""
    top = next(i for i, zz in enumerate(z) if zz >= z0 - 1e-6)
    return next(i for i in range(top, len(z)) if z[i] < z0 - 1e-3)


def _slope_and_span(r, z_hi, z_lo, z0):
    """Least-squares dZ/drev over G33 samples with z_lo < z < z_hi (spindle index re-zeroes `revs`)."""
    revs, z = r["series"]["sig"]["spindle-revs"], r["series"]["z"]
    i0 = _g33_start(z, z0)
    pts = [(rv, zz) for rv, zz in zip(revs[i0:], z[i0:]) if z_lo < zz < z_hi]
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    mz = sum(p[1] for p in pts) / n
    slope = sum((p[0] - mx) * (p[1] - mz) for p in pts) / sum((p[0] - mx) ** 2 for p in pts)
    return slope, n


def test_g33_axial_travel_per_revolution_equals_pitch(sim, machine):
    # Reference: LinuxCNC G33 docs ("Z moves K units per spindle revolution", spindle
    # synchronised via the index pulse) and ISO 261/68-1 (pitch P = axial advance per turn).
    # Expected: K = 1.5 mm/rev -> dZ/drev = -1.5. Tolerance 1 % on the fitted slope.
    pitch, rpm = 1.5, 300
    prog = HEADER + f"G0 X12 Z3\nG97 S{rpm} M3\nG4 P1.0\nG33 Z-10 K{pitch}\nG0 X16\nM5\nM2\n"
    r = sim(machine, prog, signals=("spindle-revs",), timeout=90.0)
    assert r["ok"], r["errors"]
    slope, n = _slope_and_span(r, 1.5, -8.5, 3.0)
    assert n > 1000
    assert slope == pytest.approx(-pitch, rel=0.01)
    # Whole-move check: Z advance (13 mm) / pitch = spindle turns between start and end.
    z, revs = r["series"]["z"], r["series"]["sig"]["spindle-revs"]
    i0 = _g33_start(z, 3.0)
    i1 = next(i for i, zz in enumerate(z) if zz <= -10.0 + 1e-3)
    assert revs[i1] - revs[i0] == pytest.approx(13.0 / pitch, abs=0.08)  # ~0.5 % of 8.67 rev
    # spindle actually ran near the commanded speed (rps = rpm / 60)
    assert (revs[i1] - revs[i0]) / (r["series"]["t"][i1] - r["series"]["t"][i0]) == pytest.approx(rpm / 60.0, rel=0.05)


def _g76_expected_passes(j, k, r_deg, h):
    """LinuxCNC G76 docs: depth of pass n = J * n**(1/R); passes continue until K; plus H spring passes."""
    n = 1
    while j * n ** (1.0 / r_deg) < k:
        n += 1
    return n + h


def test_g76_completes_with_sync_and_pitch(sim, machine):
    # Reference: LinuxCNC G76 docs (P pitch, Z end, J first depth, R degression, K full depth,
    # H spring passes) and ISO 68-1 M16x1.5. Expected pass count from the documented depth
    # law; axial advance per revolution on every cutting pass equals P within 2 %.
    P, ZEND, J, R, K, H = 1.5, -18.0, 0.32, 1.5, 0.92, 1
    prog = (HEADER + "G97 S600 M3\nG4 P1.0\nG0 X22 Z5\nG0 X18 Z3\n"
            f"G76 P{P} Z{ZEND} I-2.0 J{J} R{R} K{K} Q29.5 H{H}\nG0 X30 Z10\nM5\nM2\n")
    r = sim(machine, prog, signals=("spindle-revs",), timeout=170.0)
    assert r["ok"], r["errors"]
    z, revs = r["series"]["z"], r["series"]["sig"]["spindle-revs"]
    assert min(z) == pytest.approx(ZEND, abs=0.02)
    # cutting passes = contiguous runs of Z moving negative by more than 10 mm
    passes, i = [], 0
    while i < len(z) - 1:
        if z[i + 1] < z[i] - 1e-5:
            j = i
            while j < len(z) - 1 and z[j + 1] <= z[j] + 1e-5:
                j += 1
            if z[i] - z[j] > 10.0:
                passes.append((i, j))
            i = j
        i += 1
    assert len(passes) == _g76_expected_passes(J, K, R, H)
    dz = drev = 0.0
    for i0, i1 in passes:
        # the index pulse re-zeroes `revs` when a pass starts: measure after the last wrap,
        # and trim 1.5 mm at either end (synchronisation ramps)
        start = i0
        for k in range(i0 + 1, i1 + 1):
            if revs[k] < revs[k - 1] - 1.0:
                start = k
        idx = [k for k in range(start, i1 + 1) if z[start] - 1.5 > z[k] > z[i1] + 1.5]
        dz += z[idx[0]] - z[idx[-1]]
        drev += revs[idx[-1]] - revs[idx[0]]
    assert dz / drev == pytest.approx(P, rel=0.02)
