#!/usr/bin/env python3
"""Instrumented headless LinuxCNC session used by the pytest suite.

Like `runner/run_sim.py` but records a full time series (machine X/Z, speed, selected
HAL signals) and the final position, and can trip the probe input from Python.
Original test tooling (proprietary, see LICENSE). Expected values never come from here; this
module only measures what LinuxCNC did.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "runner"))

from run_headless import Operator, launch_env, lcnc_python, stage_headless_ini, wait_for_turret  # noqa: E402


def run_session(
    lcnc_dir: str,
    ini: str,
    ngc_text: str,
    *,
    g54: tuple[float, float] = (0.0, 0.0),
    feed_override: float = 1.0,
    timeout: float = 120.0,
    tool_table: str | None = None,
    signals: tuple[str, ...] = (),
    trip: tuple[str, float] | None = None,
    ini_set: dict[tuple[str, str], str] | None = None,
    pins: dict[str, str] | None = None,
    wait_turret: bool = True,
) -> dict:
    """Run `ngc_text` on `ini` and return the measured result dict.

    `trip=("z", -60.0)` sets HAL signal `probe-in` to 1 once machine Z <= -60 (the repo's
    `probe_sim.hal` leaves `probe-in` to be driven externally); `("x", v)` likewise for X.
    `ini_set` replaces ini values of this run, `pins` are set (`setp`) before the machine is
    switched on. `wait_turret=False` starts the program without waiting for the Intui turret's power-up move.
    Series keys: t, x, z (machine mm), vel (mm/s), sig (name -> list).
    """
    lcnc_dir = os.path.abspath(lcnc_dir)
    launcher = os.path.join(lcnc_dir, "scripts", "linuxcnc")
    rip_env = os.path.join(lcnc_dir, "scripts", "rip-environment")
    ini = os.path.abspath(ini)
    tbl_src = tool_table or os.path.join(os.path.dirname(ini), "tool.tbl")
    with tempfile.TemporaryDirectory(prefix="lcnc_session_") as tmp:
        prog = os.path.join(tmp, "program.ngc")
        with open(prog, "w", encoding="utf-8") as fh:
            fh.write(ngc_text)
        tbl = os.path.join(tmp, "tool.tbl")
        shutil.copy2(tbl_src, tbl)
        var = os.path.join(tmp, "sim.var")
        open(var, "w").close()
        ini_copy = os.path.join(tmp, "machine.ini")
        driver_sh = os.path.join(tmp, "driver.sh")
        cfg_path = os.path.join(tmp, "cfg.json")
        result = os.path.join(tmp, "result.json")
        unit_mm, max_override = stage_headless_ini(
            ini, ini_copy, display_cmd=driver_sh, param_file=var, tool_table=tbl,
            python=lcnc_python(lcnc_dir),
        )
        for (sec, key), value in (ini_set or {}).items():
            _replace_ini(ini_copy, sec, key, value)
        with open(cfg_path, "w", encoding="utf-8") as fh:
            json.dump(
                {
                    "program": prog,
                    "g54": list(g54),
                    "feed_override": min(feed_override, max(max_override, 1.0)),
                    "timeout": timeout,
                    "unit_mm": unit_mm,
                    "signals": list(signals),
                    "trip": trip,
                    "pins": pins or {},
                    "wait_for_turret": wait_turret,
                    "result": result,
                },
                fh,
            )
        with open(driver_sh, "w", encoding="utf-8") as fh:
            fh.write(f"#!/bin/sh\nexec {lcnc_python(lcnc_dir)} {os.path.abspath(__file__)} --driver {cfg_path}\n")
        os.chmod(driver_sh, 0o755)
        proc = subprocess.run(
            ["bash", "-c", f'source "{rip_env}" && exec "{launcher}" -r "{ini_copy}"'],
            env=launch_env(),
            capture_output=True,
            text=True,
            timeout=timeout + 40.0,
            check=False,
        )
        if not os.path.exists(result):
            return {
                "ok": False,
                "errors": [f"LinuxCNC exited without result (rc={proc.returncode})", proc.stderr[-800:], proc.stdout[-800:]],
                "messages": [],
                "series": {"t": [], "x": [], "z": [], "vel": [], "sig": {}},
                "final": None,
                "tools_seen": [],
            }
        with open(result, "r", encoding="utf-8") as fh:
            return json.load(fh)


def _replace_ini(path: str, sec: str, key: str, value: str) -> None:
    """Replace `[sec]key` in a flattened ini; the key must exist."""
    with open(path, encoding="utf-8") as fh:
        lines = fh.read().splitlines()
    cur, hits = None, 0
    for n, line in enumerate(lines):
        if line.startswith("["):
            cur = line.strip("[]")
        elif cur == sec and line.split("=", 1)[0].strip() == key:
            lines[n] = f"{key} = {value}"
            hits += 1
    assert hits == 1, f"[{sec}]{key} found {hits} times"
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def driver(cfg_path: str) -> int:
    import hal  # noqa: PLC0415
    import linuxcnc  # noqa: PLC0415

    with open(cfg_path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)
    unit = float(cfg["unit_mm"])
    sig_names = cfg["signals"]
    trip = cfg["trip"]
    errors: list[str] = []
    messages: list[str] = []
    tools_seen: list[int] = []
    series = {"t": [], "x": [], "z": [], "vel": [], "sig": {n: [] for n in sig_names}}
    final = None
    g54_applied = None
    pauses = 0

    s = linuxcnc.stat()
    c = linuxcnc.command()
    e = linuxcnc.error_channel()

    def drain() -> None:
        while True:
            msg = e.poll()
            if msg is None:
                return
            kind, text = msg
            text = text.strip()
            if not text:
                continue
            if kind in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR):
                if text not in errors:
                    errors.append(text)
            else:
                messages.append(text)

    t_boot = time.monotonic() + 10.0
    while True:
        try:
            s.poll()
            break
        except linuxcnc.error:
            if time.monotonic() > t_boot:
                _write(cfg["result"], False, ["timed out waiting for linuxcnc.stat()"], messages, series, None, tools_seen, None, pauses)
                return 1
            time.sleep(0.02)

    tripped = False
    t0 = None

    def sample() -> None:
        nonlocal tripped, t0
        s.poll()
        now = time.monotonic()
        if t0 is None:
            t0 = now
        pos = s.actual_position
        x, z = pos[0] * unit, pos[2] * unit
        series["t"].append(now - t0)
        series["x"].append(x)
        series["z"].append(z)
        series["vel"].append(float(s.current_vel) * unit)
        for n in sig_names:
            try:
                series["sig"][n].append(float(hal.get_value(n)))
            except Exception:  # noqa: BLE001
                series["sig"][n].append(None)
        tl = int(s.tool_in_spindle)
        if tl > 0 and (not tools_seen or tools_seen[-1] != tl):
            tools_seen.append(tl)
        if trip and not tripped:
            axis, val = trip
            cur = z if axis == "z" else x
            if cur <= val:
                hal.set_s("probe-in", "1")
                tripped = True

    try:
        for pin, value in cfg["pins"].items():
            hal.set_p(pin, value)
        c.state(linuxcnc.STATE_ESTOP_RESET)
        c.wait_complete(5.0)
        c.state(linuxcnc.STATE_ON)
        c.wait_complete(5.0)
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            s.poll()
            if s.enabled:
                break
            time.sleep(0.02)
        c.home(-1)
        c.wait_complete(5.0)
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            s.poll()
            if all(s.homed[j] == 1 for j in range(max(1, int(s.joints)))):
                break
            time.sleep(0.02)
        c.load_tool_table()
        c.wait_complete(5.0)
        c.mode(linuxcnc.MODE_MDI)
        c.wait_complete(5.0)
        gx, gz = cfg["g54"]
        c.mdi(f"G21 G8 G10 L2 P1 X{gx:.6f} Z{gz:.6f}")
        c.wait_complete(5.0)
        s.poll()
        g54_applied = [s.g5x_offset[0] * unit, s.g5x_offset[2] * unit]
        drain()
        if not errors:
            c.mode(linuxcnc.MODE_AUTO)
            c.wait_complete(5.0)
            c.feedrate(float(cfg["feed_override"]))
            c.wait_complete(2.0)
            c.program_open(cfg["program"])
            c.wait_complete(5.0)
            drain()
        if not errors:
            if cfg["wait_for_turret"]:
                wait_for_turret()
            operator = Operator(cfg["program"])
            c.auto(linuxcnc.AUTO_RUN, 0)
            start = time.monotonic()
            deadline = start + float(cfg["timeout"])
            saw_active = False
            was_paused = False
            while True:
                sample()
                drain()
                paused = bool(s.paused or s.interp_state == linuxcnc.INTERP_PAUSED)
                if paused and not was_paused:
                    pauses += 1
                    operator.at_stop()
                    c.auto(linuxcnc.AUTO_RESUME)
                was_paused = paused
                if s.interp_state != linuxcnc.INTERP_IDLE or s.exec_state != linuxcnc.EXEC_DONE or s.queue > 0:
                    saw_active = True
                idle = s.interp_state == linuxcnc.INTERP_IDLE and not paused and s.queue == 0
                if errors and s.interp_state == linuxcnc.INTERP_IDLE:
                    break
                if saw_active and idle:
                    break
                if not saw_active and time.monotonic() - start > 1.0 and s.interp_state == linuxcnc.INTERP_IDLE:
                    break
                if time.monotonic() > deadline:
                    errors.append(f"timed out after {cfg['timeout']}s")
                    c.abort()
                    break
                time.sleep(0.001)
            time.sleep(0.15)
            sample()
            drain()
            final = [series["x"][-1], series["z"][-1]]
    except Exception as exc:  # noqa: BLE001
        errors.append(f"driver exception: {exc!r}")
    try:
        c.state(linuxcnc.STATE_OFF)
        c.wait_complete(2.0)
    except Exception:  # noqa: BLE001
        pass
    drain()
    _write(cfg["result"], not errors, errors, messages, series, final, tools_seen, g54_applied, pauses)
    return 0


def _write(path, ok, errors, messages, series, final, tools_seen, g54, pauses) -> None:
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(
            {
                "ok": ok,
                "errors": errors,
                "messages": messages,
                "series": series,
                "final": final,
                "tools_seen": tools_seen,
                "g54_offset_mm": g54,
                "m00_pauses": pauses,
            },
            fh,
        )


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--driver":
        raise SystemExit(driver(sys.argv[2]))
    print("library module; see tests/", file=sys.stderr)
    raise SystemExit(2)
