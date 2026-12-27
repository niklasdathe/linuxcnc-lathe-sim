#!/usr/bin/env python3
"""Headless LinuxCNC 2.10 `uspace` runner for lathe simulation configurations.

Supports configs composed with `#INCLUDE`, Stages temporary `DISPLAY` driver and
writable `sim.var` / `tool.tbl` files without modifying the repository, executes a
G-code program through LinuxCNC's task controller and real-time motion loop, and
reports observed axis bounds, tools, and errors as JSON.

Original tooling for linuxcnc-lathe-sim (proprietary, see LICENSE).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time


def wait_for_turret(timeout: float = 10.0) -> None:
    """Wait until the Intui lathe's turret has been tightened after power-up (`hal/intui_turret.py`; it
    holds motion until then), so that a program's time does not include it. No effect on other machines."""
    import hal  # noqa: PLC0415

    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            if hal.get_value("turret.state") != 0 and not hal.get_value("turret.moving"):
                return
        except Exception:  # noqa: BLE001  no such pin: another machine
            return
        time.sleep(0.02)


class Operator:
    """What the operator does where a program stops (M0), or ends to be started again: puts the tailstock where
    its comments say, on a machine that has one (`hal/tailstock.py`). The run then goes on."""

    def __init__(self, program: str):
        sys.path.append(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hal"))
        from tailstock import orders  # noqa: PLC0415

        with open(program, encoding="utf-8", errors="replace") as fh:
            self.orders = orders(fh.read())
        self.stops = 0
        self._answered: tuple[int, float] | None = None

    def new_stop(self, paused: bool, line: int) -> bool:
        """Whether the program waits at a stop not answered yet. Two stops can follow each other faster than
        the status is read, so it never shows the run between them: another line is another stop, and so is
        the same line (a loop) when it still waits a second after the answer."""
        if not paused:
            self._answered = None
            return False
        now = time.monotonic()
        if self._answered is not None and self._answered[0] == line and now - self._answered[1] < 1.0:
            return False
        self._answered = (line, now)
        return True

    def at_stop(self) -> None:
        order = self.orders[self.stops] if self.stops < len(self.orders) else None
        self.stops += 1
        if order is None:
            return
        import hal  # noqa: PLC0415

        try:
            hal.get_value("tailstock.position")
        except Exception:  # noqa: BLE001  no such pin: another machine
            return
        position, run_in = order
        hal.set_p("tailstock.position", str(position))
        hal.set_p("tailstock.quill", str(self.quill(run_in)))
        time.sleep(0.02)  # seen by the component before the slides move

    @staticmethod
    def quill(run_in: bool) -> float:
        import linuxcnc  # noqa: PLC0415

        key = "QUILL_WORK" if run_in else "QUILL_BACK"
        return float(linuxcnc.ini(os.environ["INI_FILE_NAME"]).find("TAILSTOCK", key))


def tailstock_least_room() -> float | None:
    """Least room between turret and tailstock since power-up, mm; None on a machine without one."""
    import hal  # noqa: PLC0415

    try:
        return float(hal.get_value("tailstock.least-room"))
    except Exception:  # noqa: BLE001  no such pin
        return None


def launch_env(ini: str) -> dict[str, str]:
    """Environment for the `linuxcnc` launcher of this staged ini: no `DISPLAY`; fallback RTAPI UID when root; a simulated board
    for the inis that want one (bench.py).

    `rtapi_app` refuses to run as root unless `RTAPI_UID` names a fallback user
    (LinuxCNC `uspace_rtapi_main.cc`); containers that run as root get `nobody` (65534).
    """
    env = os.environ.copy()
    env.pop("DISPLAY", None)
    if os.geteuid() == 0 and not env.get("RTAPI_UID"):
        env["RTAPI_UID"] = "65534"
    from bench import with_board  # noqa: PLC0415

    return with_board(env, ini)


def lcnc_python(lcnc_dir: str) -> str:
    """The Python interpreter a LinuxCNC build was compiled against.

    `lib/python/_hal.so` and `linuxcnc.so` are built for one CPython ABI (the `PYTHON`
    variable in the build's `src/Makefile.inc`). The headless driver imports them, so it
    must run under that interpreter, not whatever `python3` is first on `PATH`. Falls
    back to the current interpreter for installed (packaged) LinuxCNC trees, then checks
    once that `linuxcnc` imports, so a mismatch fails with one clear message instead of
    an `ImportError` inside the launcher log (linuxcnc-lathe-sim#5).
    """
    python = sys.executable
    makefile_inc = os.path.join(lcnc_dir, "src", "Makefile.inc")
    if os.path.exists(makefile_inc):
        with open(makefile_inc, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                key, sep, value = line.partition("=")
                if sep and key.strip() == "PYTHON" and value.strip():
                    python = value.strip()
                    break
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(
        p for p in (os.path.join(lcnc_dir, "lib", "python"), env.get("PYTHONPATH")) if p
    )
    env["LD_LIBRARY_PATH"] = os.pathsep.join(
        p for p in (os.path.join(lcnc_dir, "lib"), env.get("LD_LIBRARY_PATH")) if p
    )
    probe = subprocess.run(
        [python, "-c", "import sys, linuxcnc, hal; print(sys.version.split()[0])"],
        env=env,
        capture_output=True,
        text=True,
    )
    if probe.returncode != 0:
        detail = (probe.stderr.strip().splitlines() or ["(no output)"])[-1]
        raise RuntimeError(
            f"LinuxCNC's Python modules in {lcnc_dir}/lib/python do not import under {python} "
            f"(Python {sys.version.split()[0]} runs this script). Run the sim with the Python "
            f"LinuxCNC was built against (PYTHON in {makefile_inc}). Import error: {detail}"
        )
    return python


def strip_comment(line: str) -> str:
    for idx, ch in enumerate(line):
        if ch in ("#", ";"):
            return line[:idx]
    return line


def flatten_ini_lines(path: str, visited: set[str] | None = None) -> list[tuple[str, str]]:
    """Expand `#INCLUDE` directives recursively, tagging each line with its source dir."""
    abs_path = os.path.abspath(path)
    if visited is None:
        visited = set()
    if abs_path in visited:
        raise RuntimeError(f"Recursive #INCLUDE detected at {abs_path}")
    visited.add(abs_path)

    base_dir = os.path.dirname(abs_path)
    out: list[tuple[str, str]] = []
    with open(abs_path, "r", encoding="utf-8") as fh:
        for raw in fh:
            stripped = raw.strip()
            if stripped.upper().startswith("#INCLUDE"):
                target = stripped[len("#INCLUDE") :].strip().strip('"').strip("'")
                inc_path = target if os.path.isabs(target) else os.path.join(base_dir, target)
                out.extend(flatten_ini_lines(inc_path, visited))
            else:
                out.append((base_dir, raw))
    visited.remove(abs_path)
    return out


def stage_headless_ini(
    src_ini: str,
    dst_ini: str,
    *,
    display_cmd: str,
    param_file: str,
    tool_table: str,
    extra_halfiles: list[str] | None = None,
    drop_halfiles: tuple[str, ...] = (),
    tool_change_position: str | None = None,
    python: str | None = None,
) -> tuple[float, float]:
    """Flatten `#INCLUDE`s, normalize relative `HALFILE`s, and inject headless `DISPLAY`.

    `extra_halfiles` are appended to `[HAL]` (absolute paths); `drop_halfiles` removes
    `HALFILE`s whose basename matches (used by run_sim.py to replace `probe_sim.hal`).
    `tool_change_position` ("X Y Z", machine) adds the park move that the GUI inis have.
    `python` is the interpreter for HAL components in Python (`[PYTHON_HAL]`).
    Returns `(linear_unit_mm, max_feed_override)`.
    """
    raw_lines = flatten_ini_lines(src_ini)
    sections: dict[str, list[tuple[str, str]]] = {}
    section_order: list[str] = []
    cur_sec: str | None = None

    for base_dir, raw in raw_lines:
        clean = strip_comment(raw).strip()
        if not clean:
            continue
        if clean.startswith("[") and "]" in clean:
            cur_sec = clean[1 : clean.index("]")].strip()
            if cur_sec not in sections:
                sections[cur_sec] = []
                section_order.append(cur_sec)
            continue
        if cur_sec is not None and "=" in clean:
            k, v = clean.split("=", 1)
            key = k.strip()
            val = v.strip()
            if cur_sec == "HAL" and key == "HALFILE" and not val.startswith("LIB:") and not os.path.isabs(val):
                parts = val.split(None, 1)
                abs_hal = os.path.abspath(os.path.join(base_dir, parts[0]))
                val = f"{abs_hal} {parts[1]}" if len(parts) > 1 else abs_hal
            if cur_sec == "PYTHON_HAL" and key == "DIR":
                val = os.path.abspath(os.path.join(base_dir, val))
            sections[cur_sec].append((key, val))

    # Override keys for headless CI execution; drop interactive POSTGUI_HALFILE.
    unit_scale = 1.0
    max_override = 1.0
    for k, v in sections.get("TRAJ", []):
        if k == "LINEAR_UNITS":
            u = v.strip().lower()
            if u in ("in", "inch", "imperial"):
                unit_scale = 25.4
            elif u == "cm":
                unit_scale = 10.0
            else:
                unit_scale = 1.0
    for k, v in sections.get("DISPLAY", []):
        if k == "MAX_FEED_OVERRIDE":
            try:
                max_override = float(v)
            except ValueError:
                pass

    def replace_or_append(sec: str, key: str, value: str) -> None:
        items = [(k, v) for (k, v) in sections.setdefault(sec, []) if k != key]
        items.append((key, value))
        sections[sec] = items

    replace_or_append("DISPLAY", "DISPLAY", display_cmd)
    replace_or_append("RS274NGC", "PARAMETER_FILE", param_file)
    replace_or_append("EMCIO", "TOOL_TABLE", tool_table)
    if tool_change_position:
        replace_or_append("EMCIO", "TOOL_CHANGE_POSITION", tool_change_position)
    if python and "PYTHON_HAL" in sections:
        replace_or_append("PYTHON_HAL", "PYTHON", python)
    if "HAL" in sections:
        sections["HAL"] = [(k, v) for (k, v) in sections["HAL"] if k != "POSTGUI_HALFILE"]
        if drop_halfiles:
            sections["HAL"] = [
                (k, v)
                for (k, v) in sections["HAL"]
                if not (k == "HALFILE" and os.path.basename(v.split()[0]) in drop_halfiles)
            ]
    for hal in extra_halfiles or []:
        if "HAL" not in sections:
            sections["HAL"] = []
            section_order.append("HAL")
        sections["HAL"].append(("HALFILE", hal))

    with open(dst_ini, "w", encoding="utf-8") as fh:
        for sec in section_order:
            fh.write(f"[{sec}]\n")
            for k, v in sections[sec]:
                fh.write(f"{k} = {v}\n")
            fh.write("\n")

    return unit_scale, max_override


def run_driver(cfg_path: str) -> int:
    import linuxcnc  # noqa: PLC0415

    with open(cfg_path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)

    program = cfg["program"]
    timeout = float(cfg["timeout"])
    feed_override = float(cfg["feed_override"])
    unit_mm = float(cfg["unit_mm"])
    result_path = cfg["result"]

    errors: list[str] = []
    messages: list[str] = []
    tools_seen: list[int] = []
    x_min = float("inf")
    x_max = float("-inf")
    z_min = float("inf")
    z_max = float("-inf")

    s = linuxcnc.stat()
    c = linuxcnc.command()
    e = linuxcnc.error_channel()

    def poll_errors() -> None:
        while True:
            msg = e.poll()
            if msg is None:
                break
            kind, text = msg
            cleaned = text.strip()
            if not cleaned:
                continue
            if kind in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR):
                if cleaned not in errors:
                    errors.append(cleaned)
            else:
                messages.append(cleaned)

    deadline = time.monotonic() + 10.0
    while True:
        try:
            s.poll()
            break
        except linuxcnc.error:
            if time.monotonic() >= deadline:
                with open(result_path, "w", encoding="utf-8") as fh:
                    json.dump({"ok": False, "errors": ["Timed out waiting for linuxcnc.stat()"]}, fh)
                return 1
            time.sleep(0.02)

    try:
        c.state(linuxcnc.STATE_ESTOP_RESET)
        c.wait_complete(5.0)
        c.state(linuxcnc.STATE_ON)
        c.wait_complete(5.0)
        t_on = time.monotonic() + 5.0
        while time.monotonic() < t_on:
            s.poll()
            poll_errors()
            if s.enabled:
                break
            time.sleep(0.02)

        c.home(-1)
        c.wait_complete(5.0)
        t_home = time.monotonic() + 5.0
        while time.monotonic() < t_home:
            s.poll()
            poll_errors()
            joints = max(1, int(s.joints))
            if all(s.homed[j] == 1 for j in range(joints)):
                break
            time.sleep(0.02)

        c.load_tool_table()
        c.wait_complete(5.0)

        c.mode(linuxcnc.MODE_MDI)
        c.wait_complete(5.0)
        c.mdi("G21 G8 G10 L2 P1 X0 Z0")
        c.wait_complete(5.0)
        c.mdi("G21 G8 G10 L2 P2 X0 Z0")
        c.wait_complete(5.0)

        c.mode(linuxcnc.MODE_AUTO)
        c.wait_complete(5.0)
        c.feedrate(feed_override)
        c.wait_complete(2.0)
        c.program_open(program)
        c.wait_complete(5.0)

        s.poll()
        poll_errors()
        if not errors:
            wait_for_turret()
            operator = Operator(program)
            c.auto(linuxcnc.AUTO_RUN, 0)
            saw_active = False
            run_start = time.monotonic()
            run_deadline = run_start + timeout
            while True:
                s.poll()
                poll_errors()
                pos = s.actual_position
                x_mm = pos[0] * unit_mm
                z_mm = pos[2] * unit_mm
                x_min = min(x_min, x_mm)
                x_max = max(x_max, x_mm)
                z_min = min(z_min, z_mm)
                z_max = max(z_max, z_mm)
                t = int(s.tool_in_spindle)
                if t > 0 and t not in tools_seen:
                    tools_seen.append(t)

                paused = bool(s.paused or s.interp_state == linuxcnc.INTERP_PAUSED)
                if operator.new_stop(paused, s.current_line):
                    operator.at_stop()
                    c.auto(linuxcnc.AUTO_RESUME)

                if s.interp_state != linuxcnc.INTERP_IDLE:
                    saw_active = True
                elif saw_active or (time.monotonic() - run_start) > 0.35:
                    break

                if errors or time.monotonic() >= run_deadline:
                    if time.monotonic() >= run_deadline:
                        errors.append(f"Program execution timed out after {timeout:.1f}s")
                    break
                time.sleep(0.01)

        c.state(linuxcnc.STATE_OFF)
        c.wait_complete(2.0)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"Driver exception: {exc}")

    poll_errors()
    bounds = (
        {
            "x_min_mm": x_min,
            "x_max_mm": x_max,
            "z_min_mm": z_min,
            "z_max_mm": z_max,
        }
        if x_min <= x_max and z_min <= z_max
        else None
    )
    payload = {
        "ok": len(errors) == 0,
        "errors": errors,
        "messages": messages,
        "tools_seen": tools_seen,
        "bounds": bounds,
    }
    with open(result_path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
    return 0


def run_outer(args: argparse.Namespace) -> int:
    lcnc = args.linuxcnc_dir or os.environ.get("LINUXCNC_DIR")
    if not lcnc:
        print("Error: --linuxcnc-dir or LINUXCNC_DIR is required", file=sys.stderr)
        return 2
    lcnc = os.path.abspath(lcnc)
    launcher = os.path.join(lcnc, "scripts", "linuxcnc")
    rip_env = os.path.join(lcnc, "scripts", "rip-environment")
    if not os.path.exists(launcher) or not os.path.exists(rip_env):
        print(f"Error: LinuxCNC runtime not found at {lcnc}", file=sys.stderr)
        return 2

    src_ini = os.path.abspath(args.ini)
    src_ngc = os.path.abspath(args.ngc)
    ini_dir = os.path.dirname(src_ini)
    default_tbl = os.path.join(ini_dir, "tool.tbl")
    src_tbl = os.path.abspath(args.tool_table) if args.tool_table else (default_tbl if os.path.exists(default_tbl) else None)

    with tempfile.TemporaryDirectory(prefix="lcnc_lathe_sim_") as tmp:
        ngc_copy = os.path.join(tmp, "program.ngc")
        shutil.copy2(src_ngc, ngc_copy)

        tbl_copy = os.path.join(tmp, "tool.tbl")
        if src_tbl:
            shutil.copy2(src_tbl, tbl_copy)
        else:
            with open(tbl_copy, "w", encoding="utf-8") as fh:
                fh.write("T1 P1 D0.4 Q2\n")

        var_copy = os.path.join(tmp, "sim.var")
        with open(var_copy, "w", encoding="utf-8") as fh:
            fh.write("")

        ini_copy = os.path.join(tmp, "machine.ini")
        driver_sh = os.path.join(tmp, "driver.sh")
        driver_cfg = os.path.join(tmp, "driver_cfg.json")
        result_path = os.path.join(tmp, "result.json")

        unit_mm, max_override = stage_headless_ini(
            src_ini,
            ini_copy,
            display_cmd=driver_sh,
            param_file=var_copy,
            tool_table=tbl_copy,
            tool_change_position=args.tool_change_position,
            python=lcnc_python(lcnc),
        )
        effective_override = min(max(args.feed_override, 0.1), max(max_override, 1.0))

        with open(driver_cfg, "w", encoding="utf-8") as fh:
            json.dump(
                {
                    "program": ngc_copy,
                    "timeout": args.timeout,
                    "feed_override": effective_override,
                    "unit_mm": unit_mm,
                    "result": result_path,
                },
                fh,
            )

        self_path = os.path.abspath(__file__)
        with open(driver_sh, "w", encoding="utf-8") as fh:
            fh.write(f"#!/bin/sh\nexec {lcnc_python(lcnc)} {self_path} --driver --config {driver_cfg}\n")
        os.chmod(driver_sh, 0o755)

        env = launch_env(ini_copy)
        proc = subprocess.run(
            ["bash", "-c", f'source "{rip_env}" && exec "{launcher}" -r "{ini_copy}"'],
            env=env,
            capture_output=True,
            text=True,
            timeout=args.timeout + 25.0,
            check=False,
        )

        if not os.path.exists(result_path):
            print(
                json.dumps(
                    {
                        "ok": False,
                        "returncode": proc.returncode,
                        "stderr": proc.stderr[-1200:],
                        "stdout": proc.stdout[-1200:],
                    },
                    indent=2,
                )
            )
            return 1

        with open(result_path, "r", encoding="utf-8") as fh:
            payload = json.load(fh)
        payload["linuxcnc_returncode"] = proc.returncode
        print(json.dumps(payload, indent=2))
        return 0 if payload.get("ok") else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Run G-code inside headless LinuxCNC lathe sim.")
    parser.add_argument("--ini", help="Path to machine .ini file (supports #INCLUDE)")
    parser.add_argument("--ngc", help="Path to G-code program")
    parser.add_argument("--tool-table", help="Optional tool table override")
    parser.add_argument("--tool-change-position", metavar="'X Y Z'",
                        help="Machine position M6 moves to first, as the GUI inis have it")
    parser.add_argument("--linuxcnc-dir", help="Path to LinuxCNC run-in-place or prefix dir")
    parser.add_argument("--feed-override", type=float, default=100.0)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--driver", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--config", help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.driver:
        return run_driver(args.config)
    if not args.ini or not args.ngc:
        parser.error("--ini and --ngc are required")
    return run_outer(args)


if __name__ == "__main__":
    raise SystemExit(main())
