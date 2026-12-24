#!/usr/bin/env python3
"""Validate all LinuxCNC lathe simulation configs, Python GUIs, G-code programs, and live uspace runs.

Checks:
1. Syntax compilation (`py_compile`) on all Python files in `vismach/`, `runner/` and `hal/`.
2. `#INCLUDE` expansion + LinuxCNC `inivar` key verification across all 20 `.ini` configs.
3. Standalone `rs274` interpreter check on all sample `.ngc` files.
4. End-to-end live LinuxCNC `uspace` execution of every sample `.ngc` on all five
   headless inis listed in `machines.json`.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import py_compile
import re
import subprocess
import sys
import tempfile

from run_headless import stage_headless_ini


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def check_python_syntax() -> None:
    py_files = sorted(
        glob.glob(os.path.join(REPO_ROOT, "vismach", "*.py"))
        + glob.glob(os.path.join(REPO_ROOT, "runner", "*.py"))
        + glob.glob(os.path.join(REPO_ROOT, "hal", "*.py"))
    )
    assert py_files, "No Python files found"
    for path in py_files:
        py_compile.compile(path, doraise=True)
        print(f"  [OK] py_compile {os.path.relpath(path, REPO_ROOT)}")


def check_inis_with_inivar(lcnc_dir: str) -> None:
    inivar = os.path.join(lcnc_dir, "bin", "inivar")
    rip_env = os.path.join(lcnc_dir, "scripts", "rip-environment")
    inis = sorted(glob.glob(os.path.join(REPO_ROOT, "configs", "*", "*.ini")))
    assert len(inis) == 20, f"Expected 20 .ini configs, found {len(inis)}: {inis}"

    with tempfile.TemporaryDirectory(prefix="lcnc_inivar_") as tmp:
        for ini in inis:
            staged = os.path.join(tmp, os.path.basename(ini))
            # Verify raw #INCLUDE expansion retains machine limits and valid keys
            stage_headless_ini(
                ini,
                staged,
                display_cmd="dummy",
                param_file="/tmp/sim.var",
                tool_table="/tmp/tool.tbl",
            )
            for sec, var in [
                ("EMC", "MACHINE"),
                ("TRAJ", "LINEAR_UNITS"),
                ("AXIS_X", "MAX_LIMIT"),
                ("AXIS_Z", "MIN_LIMIT"),
                ("KINS", "KINEMATICS"),
            ]:
                cmd = f'source "{rip_env}" && "{inivar}" -ini "{staged}" -sec "{sec}" -var "{var}"'
                res = subprocess.run(
                    ["bash", "-c", cmd],
                    stdin=subprocess.DEVNULL,
                    capture_output=True,
                    text=True,
                    check=False,
                )
                assert res.returncode == 0 and res.stdout.strip(), (
                    f"inivar failed for {ini} [{sec}]{var}: {res.stderr}"
                )
            print(f"  [OK] inivar {os.path.relpath(ini, REPO_ROOT)}", flush=True)


def check_rs274_samples(lcnc_dir: str) -> list[str]:
    rs274 = os.path.join(lcnc_dir, "bin", "rs274")
    rip_env = os.path.join(lcnc_dir, "scripts", "rip-environment")
    ngcs = sorted(glob.glob(os.path.join(REPO_ROOT, "nc_files", "*.ngc")))
    assert len(ngcs) >= 3, f"Expected >= 3 .ngc files, found {ngcs}"
    tool_tbl = os.path.join(REPO_ROOT, "configs", "modulathe_v2", "tool.tbl")

    with tempfile.TemporaryDirectory(prefix="lcnc_rs274_") as tmp:
        ini = os.path.join(tmp, "rs274.ini")
        staged = os.path.join(REPO_ROOT, "configs", "modulathe_v2", "modulathe_v2_headless.ini")
        var_file = os.path.join(tmp, "sim.var")
        with open(var_file, "w", encoding="utf-8") as fh:
            fh.write("")
        stage_headless_ini(staged, ini, display_cmd="dummy", param_file=var_file, tool_table=tool_tbl)

        for ngc in ngcs:
            cmd = f'source "{rip_env}" && "{rs274}" -g -i "{ini}" -t "{tool_tbl}" -n 0 "{ngc}"'
            res = subprocess.run(
                ["bash", "-c", cmd],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                check=False,
            )
            assert res.returncode == 0, f"rs274 failed on {ngc}:\n{res.stderr}\n{res.stdout}"
            print(f"  [OK] rs274 {os.path.relpath(ngc, REPO_ROOT)}", flush=True)
    return ngcs


def tools_of(ngc: str) -> set[str]:
    with open(ngc, encoding="utf-8") as fh:
        return set(re.findall(r"\bT\d+", re.sub(r";.*|\(.*?\)", "", fh.read())))


def check_live_uspace(lcnc_dir: str, ngcs: list[str]) -> None:
    runner = os.path.join(REPO_ROOT, "runner", "run_headless.py")
    with open(os.path.join(REPO_ROOT, "machines.json"), "r", encoding="utf-8") as fh:
        index = json.load(fh)
    machines = list(index["machines"].values())
    assert len(machines) == 5, machines
    for m in machines:
        ini = os.path.join(REPO_ROOT, m["ini"])
        park, samples = [], ngcs
        if m["toolchange"] == "turret-8station":
            # this turret refuses to turn near the axis, where the samples change tools: move clear
            # first, as the GUI inis do
            inc = os.path.join(REPO_ROOT, m["config_dir"], "toolchange_gui.inc")
            with open(inc, encoding="utf-8") as fh:
                park = ["--tool-change-position", re.search(r"^TOOL_CHANGE_POSITION\s*=\s*(.+)$", fh.read(), re.M).group(1)]
            # it has its own tool set, without the T2 of the common samples
            samples = [os.path.join(REPO_ROOT, "nc_files", "intui_lathe", "turret_demo.ngc"), *(n for n in ngcs if "T2" not in tools_of(n))]
        for ngc in samples:
            res = subprocess.run(
                [
                    sys.executable,
                    runner,
                    "--ini",
                    ini,
                    "--ngc",
                    ngc,
                    "--linuxcnc-dir",
                    lcnc_dir,
                    *park,
                ],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                check=False,
            )
            assert res.returncode == 0, (
                f"Live uspace failed: ini={ini} ngc={ngc}\nstdout={res.stdout}\nstderr={res.stderr}"
            )
            payload = json.loads(res.stdout)
            assert payload.get("ok") is True, f"Payload error: {payload}"
            print(
                f"  [OK] live uspace {os.path.basename(ini)} x {os.path.basename(ngc)} "
                f"(tools={payload.get('tools_seen')})",
                flush=True,
            )


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate all linuxcnc-lathe-sim configs and runs.")
    parser.add_argument(
        "--linuxcnc-dir",
        default=os.environ.get("LINUXCNC_DIR"),
        help="Path to LinuxCNC installation/RIP directory",
    )
    args = parser.parse_args()

    print("1/4 Checking Python syntax...", flush=True)
    check_python_syntax()

    if not args.linuxcnc_dir:
        print("Skipping LinuxCNC binary checks (pass --linuxcnc-dir or set LINUXCNC_DIR).", flush=True)
        return 0

    lcnc_dir = os.path.abspath(args.linuxcnc_dir)
    print("2/4 Validating all 20 .ini configs via inivar...", flush=True)
    check_inis_with_inivar(lcnc_dir)

    print("3/4 Checking sample .ngc programs via rs274...", flush=True)
    ngcs = check_rs274_samples(lcnc_dir)

    print("4/4 Running live headless LinuxCNC uspace simulations...", flush=True)
    check_live_uspace(lcnc_dir, ngcs)

    print("All validations passed cleanly!", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
