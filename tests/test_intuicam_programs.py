"""IntuiCAM-posted LinuxCNC programs run to clean completion inside the virtual lathes."""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys

import pytest

from conftest import MACHINES, REPO

DIR = os.path.join(REPO, "nc_files", "intuicam")
# (program, machine, part length L, stock diameter)  -- values from nc_files/intuicam/SOURCE.md
CASES = [
    ("collar_shaft_bench", "bench-linuxcnc", 60.0, 32.0),
    ("threaded_sleeve_modulathe_g76", "modulathe-v2", 30.0, 38.0),
    ("collar_shaft_modulathe_thread_arcs", "modulathe-v2", 60.0, 32.0),
]


def _tools_in_program(path):
    seen = []
    for line in open(path, encoding="utf-8"):
        line = re.sub(r"\(.*?\)", "", line)  # drop comments
        for m in re.finditer(r"\bT(\d+)\b", line):
            if int(m.group(1)) not in seen:
                seen.append(int(m.group(1)))
    return seen


@pytest.mark.parametrize("name,mid,length,stock_d", CASES, ids=[c[0] for c in CASES])
def test_intuicam_program_runs_clean_within_stock_envelope(lcnc, name, mid, length, stock_d):
    # Reference: G-code written by IntuiCAM (ISO 6983 words, LinuxCNC dialect) from the
    # parts in nc_files/intuicam/SOURCE.md; envelope bounds from that file (part/stock
    # dimensions). The tool order is read from the program's own T words.
    ngc = os.path.join(DIR, f"{name}.ngc")
    out = subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
         "--ini", os.path.join(REPO, MACHINES[mid]["ini"]), "--ngc", ngc,
         "--tool-table", os.path.join(DIR, f"{name}.tbl"),
         "--g54-x", "0", "--g54-z", "0", "--feed-override", "100", "--timeout", "600"],
        capture_output=True, text=True, check=False,
    )
    res = json.loads(out.stdout)
    assert res["ok"], res["errors"]
    assert res["soft_limit_error"] is False and res["timed_out"] is False
    assert res["tools_seen"] == _tools_in_program(ngc)
    assert res["observed_x_max_mm"] <= stock_d / 2 + 12.0
    assert res["observed_x_min_mm"] >= -1.0
    assert res["observed_z_max_mm"] <= 12.0
    assert res["observed_z_min_mm"] >= -(length + 6.0)
    # and inside the machine travel taken from the ini
    info = json.loads(subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "read_ini.py"), "--linuxcnc-dir", lcnc,
         "--ini", os.path.join(REPO, MACHINES[mid]["ini"])], capture_output=True, text=True, check=True).stdout)
    assert info["x_min_mm"] <= res["observed_x_min_mm"] and res["observed_x_max_mm"] <= info["x_max_mm"]
    assert info["z_min_mm"] <= res["observed_z_min_mm"] and res["observed_z_max_mm"] <= info["z_max_mm"]
