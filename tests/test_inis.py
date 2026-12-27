"""Static and inivar checks of every machine config (no motion)."""

from __future__ import annotations

import glob
import json
import os
import re
import subprocess

import pytest

from conftest import MACHINES, REPO
from helpers import read_inc_values
from run_headless import flatten_ini_lines, stage_headless_ini, strip_comment

ALL_INIS = sorted(glob.glob(os.path.join(REPO, "configs", "*", "*.ini")))
KEYS = [
    ("AXIS_X", "MIN_LIMIT"), ("AXIS_X", "MAX_LIMIT"), ("AXIS_X", "MAX_VELOCITY"), ("AXIS_X", "MAX_ACCELERATION"),
    ("AXIS_Z", "MIN_LIMIT"), ("AXIS_Z", "MAX_LIMIT"), ("AXIS_Z", "MAX_VELOCITY"), ("AXIS_Z", "MAX_ACCELERATION"),
    ("JOINT_0", "MIN_LIMIT"), ("JOINT_0", "MAX_LIMIT"), ("JOINT_1", "MIN_LIMIT"), ("JOINT_1", "MAX_LIMIT"),
    ("TRAJ", "MAX_LINEAR_VELOCITY"), ("TRAJ", "MAX_LINEAR_ACCELERATION"), ("SPINDLE_0", "MAX_FORWARD_VELOCITY"),
]

# Values of the IntuiCAM MachineProfile sim inis (IntuiCAM sim/linuxcnc/<id>.ini,  
# `generate_sim_ini` output, IntuiCAM @ bb18d42), the limits/feeds/spindle every profile must keep.
# (AXIS_X min,max / AXIS_Z min,max / max vel / max accel / traj vel / rpm)
INTUICAM_PROFILE = {
    "bench-linuxcnc": (-5.0, 100.0, -300.0, 30.0, 50.0, 500.0, 50.0, 2500.0),
    "modulathe-v2": (-5.0, 67.0, -120.0, 280.0, 50.0, 500.0, 50.0, 2000.0),
    "haas-desktop-lathe": (-5.0, 63.58, -54.85, 15.0, 41.666667, 500.0, 41.666667, 3000.0),
    # IntuiCAM `MachineProfile::intui_lathe()`: travel, rapids and accelerations of IntuiLATHE mechanics/design/motion.json, 3500 rpm chuck limit
    "intui-lathe": (-35.0, 65.0, -97.5, 160.5, 166.666667, 2000.0, 166.666667, 3500.0),
    "generic-fanuc": (-5.0, 160.0, -500.0, 30.0, 333.333333, 500.0, 333.333333, 4000.0),
}


def _flat(ini: str) -> dict[tuple[str, str], list[str]]:
    d: dict[tuple[str, str], list[str]] = {}
    sec = None
    for _, raw in flatten_ini_lines(ini):
        c = strip_comment(raw).strip()
        if not c:
            continue
        if c.startswith("["):
            sec = c[1 : c.index("]")]
        elif "=" in c and sec:
            k, v = c.split("=", 1)
            d.setdefault((sec, k.strip()), []).append(v.strip())
    return d


def test_machines_json_is_complete():
    # Reference: this repo's layout contract (README); IntuiCAM MachineProfile ids.
    assert set(MACHINES) == set(INTUICAM_PROFILE)
    for mid, m in MACHINES.items():
        for rel in [m["ini"], m["tool_table"], *m["guis"].values()]:
            assert os.path.exists(os.path.join(REPO, rel)), (mid, rel)
        d = os.path.join(REPO, m["config_dir"])
        assert len(glob.glob(os.path.join(d, "*.ini"))) == 4
        assert os.path.exists(os.path.join(d, "machine.inc"))


def test_all_inis_and_includes_resolve():
    assert len(ALL_INIS) == 23  # four each of five machines, and three of the real Intui lathe
    for ini in ALL_INIS:
        text = open(ini, encoding="utf-8").read()
        for m in re.finditer(r"^#INCLUDE\s+(\S+)", text, re.M):
            assert os.path.exists(os.path.join(os.path.dirname(ini), m.group(1))), (ini, m.group(1))


@pytest.mark.parametrize("mid", list(INTUICAM_PROFILE))
def test_profile_matches_intuicam_values(mid):
    # Reference: IntuiCAM's generated profile inis (known working sibling implementation):
    # every travel/velocity/acceleration/spindle value must be identical key by key.
    xmin, xmax, zmin, zmax, vel, acc, tvel, rpm = INTUICAM_PROFILE[mid]
    f = _flat(os.path.join(REPO, MACHINES[mid]["ini"]))
    one = lambda s, k: float(f[(s, k)][-1])  # noqa: E731
    for ax, lo, hi in (("AXIS_X", xmin, xmax), ("AXIS_Z", zmin, zmax)):
        assert one(ax, "MIN_LIMIT") == pytest.approx(lo)
        assert one(ax, "MAX_LIMIT") == pytest.approx(hi)
        assert one(ax, "MAX_VELOCITY") == pytest.approx(vel)
        assert one(ax, "MAX_ACCELERATION") == pytest.approx(acc)
    for j, lo, hi in (("JOINT_0", xmin, xmax), ("JOINT_1", zmin, zmax)):
        assert one(j, "MIN_LIMIT") == pytest.approx(lo)
        assert one(j, "MAX_LIMIT") == pytest.approx(hi)
    assert one("TRAJ", "MAX_LINEAR_VELOCITY") == pytest.approx(tvel)
    assert one("TRAJ", "MAX_LINEAR_ACCELERATION") == pytest.approx(acc)
    assert one("SPINDLE_0", "MAX_FORWARD_VELOCITY") == pytest.approx(rpm)
    assert one("DISPLAY", "MAX_SPINDLE_0_SPEED") == pytest.approx(rpm)
    assert f[("TRAJ", "LINEAR_UNITS")] == ["mm"] and f[("TRAJ", "COORDINATES")] == ["X Z"]
    assert f[("KINS", "JOINTS")] == ["2"]


def test_headless_inis_have_no_tool_change_park_move():
    # Regression: M6 in LinuxCNC moves to [EMCIO] TOOL_CHANGE_POSITION when set; IntuiCAM
    # profiles carry none, so headless inis must not either (GUI inis may).
    for mid, m in MACHINES.items():
        assert ("EMCIO", "TOOL_CHANGE_POSITION") not in _flat(os.path.join(REPO, m["ini"])), mid


@pytest.mark.parametrize("ini", ALL_INIS, ids=[os.path.relpath(p, REPO) for p in ALL_INIS])
def test_tool_change_position_inside_soft_limits(ini):
    # Reference: LinuxCNC 2.10 docs, INI configuration, [EMCIO] TOOL_CHANGE_POSITION: M6
    # moves there before the change, and the move is checked against the [AXIS_*] soft
    # limits like any other ("Linear move ... would exceed X's positive limit", #15).
    f = _flat(ini)
    tcp = f.get(("EMCIO", "TOOL_CHANGE_POSITION"))
    if not tcp:
        return
    x, _y, z = (float(v) for v in tcp[-1].split())
    for ax, v in (("AXIS_X", x), ("AXIS_Z", z)):
        lo, hi = float(f[(ax, "MIN_LIMIT")][-1]), float(f[(ax, "MAX_LIMIT")][-1])
        assert lo <= v <= hi, (ax, v, lo, hi)


@pytest.mark.parametrize("ini", ALL_INIS, ids=[os.path.relpath(p, REPO) for p in ALL_INIS])
def test_ini_expands_and_inivar_matches_machine_inc(ini, lcnc, tmp_path):
    # Reference: LinuxCNC INI documentation ([AXIS_n]/[JOINT_n]/[TRAJ]/[SPINDLE_0] keys,
    # `#INCLUDE`), read back through LinuxCNC's own `bin/inivar`. Expected values come from
    # the machine.inc next to the ini, parsed independently of the runner.
    expected = read_inc_values(os.path.join(os.path.dirname(ini), "machine.inc"))
    inivar = os.path.join(lcnc, "bin", "inivar")
    env = dict(os.environ, LD_LIBRARY_PATH=os.path.join(lcnc, "lib") + ":" + os.environ.get("LD_LIBRARY_PATH", ""))
    staged = str(tmp_path / "staged.ini")
    stage_headless_ini(ini, staged, display_cmd="dummy", param_file="/tmp/sim.var", tool_table="/tmp/tool.tbl")
    for target in (ini, staged):  # raw #INCLUDE ini and the flattened staged copy
        for sec, key in KEYS:
            got = subprocess.run([inivar, "-ini", target, "-sec", sec, "-var", key],
                                 capture_output=True, text=True, env=env, check=True).stdout.strip()
            assert float(got) == pytest.approx(float(expected[(sec, key)])), (target, sec, key, got)
        machine = subprocess.run([inivar, "-ini", target, "-sec", "EMC", "-var", "MACHINE"],
                                 capture_output=True, text=True, env=env, check=True).stdout.strip()
        assert machine == expected[("EMC", "MACHINE")]


@pytest.mark.parametrize("ini", sorted(glob.glob(os.path.join(REPO, "configs", "*", "*_axis.ini"))), ids=os.path.basename)
def test_program_opened_at_start_uses_tools_of_the_machine(ini):
    # Reference: LinuxCNC docs, "Tool Compensation": a T word without an entry in the tool table is an error; INI docs: of two equal
    # entries the first counts. AXIS showed this error at start when the Intui lathe got its own tool set.
    folder = os.path.dirname(ini)
    with open(os.path.join(folder, _flat(ini)[("DISPLAY", "OPEN_FILE")][0]), encoding="utf-8") as fh:
        used = set(re.findall(r"\bT(\d+)", re.sub(r";.*|\(.*?\)", "", fh.read())))
    with open(os.path.join(folder, "tool.tbl"), encoding="utf-8") as fh:
        table = set(re.findall(r"^\s*T(\d+)", fh.read(), re.M))
    assert used and used <= table


def test_modulathe_v2_tool_table_matches_paulimot_set():
    # Reference: IntuiCAM's default ModuLathe v2 library (`ToolLibrary::paulimot_12mm()`
    # T1..T9 and `paulimot_12mm_with_drills()` T10..T16) and `Program::linuxcnc_tool_table()`
    # (`D = 2 * nose_radius`, LinuxCNC lathe tool orientation `Q`, `P == T`, `X0 Z0`).
    expected = {
        1: (0.8, 2),
        2: (0.8, 2),
        3: (0.8, 2),
        4: (0.8, 2),
        5: (0.8, 1),
        6: (0.8, 3),
        7: (0.2, 2),
        8: (0.1, 2),
        9: (0.1, 3),
        10: (0.0, 0),
        11: (0.0, 0),
        12: (0.0, 0),
        13: (0.0, 0),
        14: (0.0, 0),
        15: (0.0, 0),
        16: (0.0, 0),
    }
    tbl_path = os.path.join(REPO, MACHINES["modulathe-v2"]["tool_table"])
    parsed = {}
    with open(tbl_path, encoding="utf-8") as fh:
        for line in fh:
            body = line.split(";", 1)[0].strip()
            if not body or body.startswith("#"):
                continue
            words = {tok[0].upper(): float(tok[1:]) for tok in body.split()}
            t = int(words["T"])
            assert int(words["P"]) == t
            assert words.get("X", 0.0) == pytest.approx(0.0)
            assert words.get("Z", 0.0) == pytest.approx(0.0)
            parsed[t] = (words["D"], int(words["Q"]))
    assert set(parsed) == set(expected)
    for t, (exp_d, exp_q) in expected.items():
        got_d, got_q = parsed[t]
        assert got_d == pytest.approx(exp_d, abs=1e-6), f"T{t} D mismatch: {got_d} vs {exp_d}"
        assert got_q == exp_q, f"T{t} Q mismatch: {got_q} vs {exp_q}"



def test_intui_lathe_tool_table_is_its_own_set():
    # Reference: IntuiLATHE mechanics/params/tools.yaml 0.3.0: `stations` is the order round the disc (T3, T7, T1, T5, free, T6, T4, T8), T2 is the tool for the free one;
    # T9 is the bar stop, which uses that place too (IntuiLATHE #199);
    # a swap part has its own number and stands in the station of the tool it replaces. D and Q as IntuiCAM posts them (D = 2 x nose
    # radius or the drill's diameter, orientation 2 outside, 3 inside, 0 on the axis); RE 0.4 of DCMT070204 and CCMT060204 is ISO 1832's "04".
    order = [3, 7, 1, 5, 2, 6, 4, 8]
    swaps = {2: [9], 6: [10, *range(11, 17), *range(41, 46)], 8: range(21, 26), 4: [31, 32]}
    want = {t: n + 1 for n, t in enumerate(order)}
    want |= {new: want[old] for old, news in swaps.items() for new in news}
    got = {}
    with open(os.path.join(REPO, MACHINES["intui-lathe"]["tool_table"]), encoding="utf-8") as fh:
        for line in fh:
            words = {tok[0]: float(tok[1:]) for tok in line.split(";", 1)[0].split()}
            got[int(words["T"])] = (int(words["P"]), words["D"], int(words["Q"]))
    assert {t: p for t, (p, _, _) in got.items()} == want
    assert all(p % 2 == (1 if t in (1, 2, 3, 4, 9, 31, 32) else 0) for t, (p, _, _) in got.items()), "outside tools stand in the odd stations"
    assert got[1][1:] == (0.8, 2) and got[7][1:] == (0.8, 3) and got[6][1:] == (10.2, 0) and got[8][2] == 3
