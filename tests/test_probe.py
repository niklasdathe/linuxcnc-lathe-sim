"""G38.x probing: #5061/#5063/#5070 semantics against the LinuxCNC G-code documentation."""

from __future__ import annotations

import json
import os
import subprocess
import sys

import pytest

from conftest import MACHINES, REPO
from helpers import last_debug_numbers

HEADER = "G21 G18 G90 G94 G8 G54\n"
RESULT = "(DEBUG, PROBE_RESULT #5061 #5063 #5070)\n"
THRESH_Z = -20.0  # machine Z at which the simulated probe trips (all machines travel below -54)
G54 = (0.0, -10.0)


def run_sim_cli(lcnc, mid, ngc, tmp_path, *extra, g54=G54):
    ngc_path = tmp_path / "p.ngc"
    ngc_path.write_text(ngc)
    out = subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
         "--ini", os.path.join(REPO, MACHINES[mid]["ini"]), "--ngc", str(ngc_path),
         "--tool-table", os.path.join(REPO, MACHINES[mid]["tool_table"]),
         "--g54-x", str(g54[0]), "--g54-z", str(g54[1]), "--feed-override", "1.0", "--timeout", "90", *extra],
        capture_output=True, text=True, check=False,
    )
    return json.loads(out.stdout)


Z_PROBE = HEADER + "G0 X10 Z-5\nG38.2 Z-15 F150\n" + RESULT + "M2\n"


def _check_contact(res_nums, tol):
    p5061, p5063, p5070 = res_nums
    # Reference: LinuxCNC docs, G38.x: #5061-#5069 hold the probe trip point in the current
    # work coordinate system, #5070 = 1 on success. Probe trips at machine Z = -20 with G54 Z = -10
    # => work Z = -10. Tolerance: path speed 150 mm/min = 2.5 mm/s x trip latency (servo period + polling).
    assert p5070 == 1.0
    assert p5061 == pytest.approx(10.0, abs=1e-3)  # X was 10 (radius mode) when the probe tripped
    assert p5063 == pytest.approx(THRESH_Z - G54[1], abs=tol)


def test_g38_2_contact_via_runner_hal_probe(lcnc, machine, tmp_path):
    # Probe input driven by a HAL comp injected by run_sim.py (IntuiCAM runner contract).
    res = run_sim_cli(lcnc, machine, Z_PROBE, tmp_path, "--probe-z-le", str(THRESH_Z))
    assert res["ok"], res
    assert res["probe_tripped"] is True
    nums = last_debug_numbers(res["messages"])
    assert nums, res["messages"]
    _check_contact(nums, 0.01)
    # the stop position (decelerated past the trip point) is at or beyond the trip, never before
    assert res["probed_position_mm"][1] <= THRESH_Z + 0.01


def test_g38_2_contact_via_repo_probe_hal(sim, machine):
    # Same check, but the repo's own hal/probe_sim.hal is used: `probe-in` is raised from
    # outside HAL (Python hal.set_s) when machine Z <= -20. Latency allowance 0.02 mm.
    r = sim(machine, Z_PROBE, g54=G54, trip=("z", THRESH_Z), signals=("probe-in",))
    assert r["ok"], r["errors"]
    nums = last_debug_numbers(r["messages"])
    assert nums, r["messages"]
    _check_contact(nums, 0.02)
    assert max(r["series"]["sig"]["probe-in"]) == 1.0


def test_g38_2_diameter_mode_reports_radial_trip_point(lcnc, tmp_path):
    # Reference: LinuxCNC docs G7 (diameter mode: X words are diameters) with probe results
    # stored in axis units (radius). Probe trips at machine X = 20 with G54 X = 5 -> radial 15.
    prog = HEADER + "G7\nG0 X40 Z-5\nG38.2 X20 F150\n" + RESULT + "M2\n"
    res = run_sim_cli(lcnc, "bench-linuxcnc", prog, tmp_path, "--probe-x-le", "20.0", g54=(5.0, -10.0))
    assert res["ok"], res
    nums = last_debug_numbers(res["messages"])
    assert nums and nums[2] == 1.0
    assert nums[0] == pytest.approx(15.0, abs=0.01)
    assert res["probed_position_mm"][0] <= 20.0 + 0.01


def test_g38_2_miss_is_an_error(lcnc, tmp_path):
    # Reference: LinuxCNC docs: "G38.2 ... signal an error if the probe fails to trip".
    prog = HEADER + "G0 X10 Z-5\nG38.2 Z-8 F300\n" + RESULT + "M2\n"
    res = run_sim_cli(lcnc, "bench-linuxcnc", prog, tmp_path, "--probe-always", "0")
    assert res["ok"] is False
    assert any("G38.2" in e and "contact" in e for e in res["errors"]), res["errors"]
    assert not res["probe_tripped"]


def test_g38_3_miss_is_not_an_error_and_sets_5070_zero(lcnc, tmp_path):
    # Reference: LinuxCNC docs: G38.3 "stop on contact, no error if the probe does not trip";
    # #5070 = 0 when the probe did not trip.
    prog = HEADER + "G0 X10 Z-5\nG38.3 Z-8 F300\n" + RESULT + "M2\n"
    res = run_sim_cli(lcnc, "bench-linuxcnc", prog, tmp_path, "--probe-always", "0")
    assert res["ok"], res
    nums = last_debug_numbers(res["messages"])
    assert nums and nums[2] == 0.0
    # full programmed travel was made: machine Z reached -8 + G54 Z (-10) = -18
    assert res["observed_z_min_mm"] == pytest.approx(-8.0 + G54[1], abs=0.01)


def test_g38_2_with_probe_already_tripped_is_an_error(lcnc, tmp_path):
    # Reference: LinuxCNC docs: G38.2/G38.3 are an error if the probe is already tripped
    # at the start of the move.
    prog = HEADER + "G0 X10 Z-5\nG38.2 Z-8 F300\n" + RESULT + "M2\n"
    res = run_sim_cli(lcnc, "bench-linuxcnc", prog, tmp_path, "--probe-always", "1")
    assert res["ok"] is False
    assert any("probe" in e.lower() for e in res["errors"]), res["errors"]
