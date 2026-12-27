"""Runner CLI/JSON contract consumed by IntuiCAM (crates/intuicam-nc/tests/linuxcnc_sim.rs)."""

from __future__ import annotations

import json
import os
import subprocess
import sys

import pytest

from conftest import MACHINES, REPO

# Reference: the `SimResult` / `IniJson` structs IntuiCAM's linuxcnc_sim.rs deserialises
# (known consumer implementation) -- required keys must stay present.
SIM_KEYS = {
    "ok", "timed_out", "soft_limit_error", "errors", "messages", "m00_pauses", "tools_seen",
    "g54_offset_mm", "observed_x_min_mm", "observed_x_max_mm", "observed_z_min_mm", "observed_z_max_mm",
    "motion_elapsed_s", "program_elapsed_s", "peak_vel_mm_s", "probe_tripped", "probed_position_mm",
}
INI_KEYS = {
    "linear_unit_mm", "is_lathe", "machine_name", "tool_table", "x_min_mm", "x_max_mm", "z_min_mm", "z_max_mm",
    "traj_max_vel_mm_min", "x_max_accel_mm_s2", "z_max_accel_mm_s2", "traj_max_accel_mm_s2", "max_rpm",
    "tool_change_position_zr_mm",
}


def test_read_ini_contract(lcnc, machine):
    out = subprocess.run([sys.executable, os.path.join(REPO, "runner", "read_ini.py"), "--linuxcnc-dir", lcnc,
                          "--ini", os.path.join(REPO, MACHINES[machine]["ini"])],
                         capture_output=True, text=True, check=True).stdout
    data = json.loads(out)
    assert INI_KEYS <= set(data)
    assert data["is_lathe"] is True and data["linear_unit_mm"] == 1.0
    assert data["tool_table"] == "tool.tbl"
    assert data["tool_change_position_zr_mm"] is None


def test_run_sim_contract_and_soft_limit_flag(lcnc, tmp_path):
    ini = os.path.join(REPO, MACHINES["bench-linuxcnc"]["ini"])

    def run(prog, g54x="3", g54z="-10"):
        p = tmp_path / "p.ngc"
        p.write_text(prog)
        o = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
                            "--ini", ini, "--ngc", str(p), "--g54-x", g54x, "--g54-z", g54z,
                            "--feed-override", "1.0", "--timeout", "60"], capture_output=True, text=True)
        return o.returncode, json.loads(o.stdout)

    rc, ok = run("G21 G18 G90 G54 G8\nG0 X20 Z5\nG1 X10 Z-20 F600\nM2\n")
    assert rc == 0 and SIM_KEYS <= set(ok) and ok["ok"] is True and ok["soft_limit_error"] is False
    assert ok["g54_offset_mm"] == [3.0, -10.0]
    # envelope = start (0,0) .. G0 target (X20+3, Z5-10); Z end = -20-10
    assert ok["observed_x_max_mm"] == __import__("pytest").approx(23.0, abs=0.01)
    assert ok["observed_z_min_mm"] == __import__("pytest").approx(-30.0, abs=0.01)
    rc, bad = run("G21 G18 G90 G54 G8\nG0 X500\nM2\n", g54x="0", g54z="0")
    assert SIM_KEYS <= set(bad) and bad["ok"] is False and bad["soft_limit_error"] is True


def test_run_sim_starts_a_program_again(lcnc, tmp_path):
    # Reference: LinuxCNC docs, "M2" (ends the program, the tool stays in), "O Codes" (if) and #5400, the tool in the spindle:
    # the first start ends at Z -5 with T2, only a second one goes on to Z -9.
    p = tmp_path / "p.ngc"
    p.write_text("G21 G18 G90 G54 G8\no1 if [#5400 NE 2]\nT2 M6\nG0 X20 Z-5\nM2\no1 endif\nG0 Z-9\nM2\n")

    table = tmp_path / "t.tbl"
    table.write_text("T2 P2 X0 Z0 D0.8 Q2\n")

    def z_min(*starts):
        o = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc, "--ini",
                            os.path.join(REPO, MACHINES["bench-linuxcnc"]["ini"]), "--ngc", str(p), "--tool-table", str(table),
                            *starts],
                           capture_output=True, text=True, check=False)
        r = json.loads(o.stdout)
        assert r["ok"], r["errors"]
        return r["observed_z_min_mm"]

    assert z_min() == pytest.approx(-5.0, abs=0.01)
    assert z_min("--starts", "2") == pytest.approx(-9.0, abs=0.01)


def test_run_sim_answers_two_stops_in_a_row(lcnc, tmp_path):
    # Reference: ISO 6983-1, M00 (program stop): the program goes on only when the operator starts it again, so a
    # program with four stops ends after four answers. Work held in the tailstock asks twice in a row: the centre
    # in, then the next tool by hand.
    p = tmp_path / "stops.ngc"
    p.write_text("G21 G18 G90 G54 G8\nM05\n(CENTRE IN)\nM00\nM05\n(LOAD T1)\nM00\nG0 X20 Z5\n"
                 "M05\nM00\nM05\nM00\nG0 X21\nM2\n", encoding="utf-8")
    o = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
                        "--ini", os.path.join(REPO, MACHINES["modulathe-v2"]["ini"]), "--ngc", str(p),
                        "--g54-x", "0", "--g54-z", "0", "--feed-override", "100", "--timeout", "30"],
                       capture_output=True, text=True)
    data = json.loads(o.stdout)
    assert data["ok"] and not data["timed_out"], data
    assert data["m00_pauses"] == 4


def test_run_headless_cli_still_works(lcnc):
    # Reference: sample program semantics: 01_facing_and_od_turn.ngc commands T1 then T2.
    out = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_headless.py"),
                          "--ini", os.path.join(REPO, MACHINES["modulathe-v2"]["ini"]),
                          "--ngc", os.path.join(REPO, "nc_files", "01_facing_and_od_turn.ngc"),
                          "--linuxcnc-dir", lcnc], capture_output=True, text=True)
    data = json.loads(out.stdout)
    assert out.returncode == 0 and data["ok"] and data["tools_seen"] == [1, 2]


def test_run_sim_parses_g55_flags():
    import run_sim

    args = run_sim.build_arg_parser().parse_args(
        ["--ini", "a.ini", "--ngc", "b.ngc", "--g55-x", "1.5", "--g55-z", "-25.25"]
    )
    assert args.g55_x == 1.5
    assert args.g55_z == -25.25

    defaults = run_sim.build_arg_parser().parse_args(["--ini", "a.ini", "--ngc", "b.ngc"])
    assert defaults.g55_x is None
    assert defaults.g55_z is None


def test_run_sim_g55_offset(lcnc, tmp_path):
    # Reference: LinuxCNC G-code docs (`G10 L2 P2` writes the G55 coordinate system offset;
    # `G55` activates it without altering G54).
    ini = os.path.join(REPO, MACHINES["bench-linuxcnc"]["ini"])
    p = tmp_path / "g55.ngc"
    p.write_text("G21 G18 G90 G55 G8\nG0 X12 Z4\nG1 X8 Z-10 F600\nM2\n", encoding="utf-8")
    o = subprocess.run(
        [
            sys.executable,
            os.path.join(REPO, "runner", "run_sim.py"),
            "--linuxcnc-dir",
            lcnc,
            "--ini",
            ini,
            "--ngc",
            str(p),
            "--g54-x",
            "0",
            "--g54-z",
            "-40",
            "--g55-x",
            "2",
            "--g55-z",
            "-25",
            "--feed-override",
            "1.0",
            "--timeout",
            "60",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    data = json.loads(o.stdout)
    assert o.returncode == 0 and data["ok"] is True, data["errors"]
    assert data["g54_offset_mm"] == [0.0, -40.0]
    assert data["g55_offset_mm"] == [2.0, -25.0]
    assert data["observed_x_max_mm"] == __import__("pytest").approx(14.0, abs=0.01)
    assert data["observed_z_min_mm"] == __import__("pytest").approx(-35.0, abs=0.01)



def test_run_sim_rejects_unknown_flags():
    # Reference: Python argparse docs, `ArgumentParser.error` / "Exiting methods": invalid
    # arguments print the usage to stderr and exit with status 2. No LinuxCNC needed (#31).
    out = subprocess.run(
        [sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", "/nonexistent",
         "--ini", "a.ini", "--ngc", "b.ngc", "--g56-z", "-50"],
        capture_output=True, text=True)
    assert out.returncode == 2
    assert out.stdout == ""
    assert "unrecognized arguments: --g56-z -50" in out.stderr


def test_run_sim_driver_mode_accepts_linuxcnc_ini_argument(monkeypatch):
    # Reference: LinuxCNC INI docs, [DISPLAY]DISPLAY: the launcher runs the display program
    # with `-ini <file>` added, so the driver must not reject it (#31).
    import run_sim

    seen = []
    monkeypatch.setattr(run_sim, "run_driver", lambda cfg: seen.append(cfg) or 0)
    monkeypatch.setattr(sys, "argv", ["run_sim.py", "--driver", "--config", "c.json", "-ini", "m.ini"])
    assert run_sim.main() == 0
    assert seen == ["c.json"]
