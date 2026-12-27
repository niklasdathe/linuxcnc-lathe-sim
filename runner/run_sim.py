#!/usr/bin/env python3
"""Run a G-code program inside a headless virtual LinuxCNC (`uspace`) lathe.

Original verification harness (proprietary, see LICENSE), ported from IntuiCAM's
`sim/linuxcnc/run_sim.py`. Invokes LinuxCNC via its command-line launcher
(`scripts/linuxcnc`) and Python status/command IPC. Unlike the IntuiCAM original it
accepts the `#INCLUDE`-composed inis of this repo (flattened by
`run_headless.stage_headless_ini`).

CLI and JSON output are the contract IntuiCAM's `linuxcnc_sim.rs` relies on:
  --linuxcnc-dir --ini --ngc [--tool-table] [--g54-x] [--g54-z] [--g55-x] [--g55-z]
  [--feed-override] [--timeout] [--starts] [--probe-z-le | --probe-x-le | --probe-always | --touch-cup]
  [--stock-diameter --stock-length --stock-front [--stock-kc11 --stock-mc] [--blades]] [--result] [--trace]
  -> one JSON object on stdout (ok, timed_out, soft_limit_error, errors, messages,
  m00_pauses, tools_seen, g54_offset_mm, g55_offset_mm, observed_{x,z}_{min,max}_mm,
  motion_elapsed_s, program_elapsed_s, peak_vel_mm_s, probe_tripped,
  probed_position_mm, linuxcnc_returncode).

With `--trace out.csv` the run is recorded at the servo rate by `hal/trace.hal`
(LinuxCNC `sampler` + `halsampler`) and the JSON gains `trace_path`, `trace_rows`,
`trace_dropped`, `trace_overruns` and `servo_period_s` (see `run_trace.py` for the columns).

With `--stock-diameter` (machines with `hal/spindle_load.hal`) the load on the spindle motor is
estimated and the JSON gains `spindle_load_peak_percent` (100 = the motor's rated torque).
`--stock-kc11` and `--stock-mc` give the bar's cutting force values (Kienzle), `--blades 3:2.0` the
tools that are blades, with their width in mm; without them the machine's ini counts (steel C45).

With `--starts 2` the program is started again when it has ended, as IntuiCAM's programs for the Intui lathe need (the lid is opened
between the starts, which ends any program on the Intui lathe). Bounds, times, tools and trace go over all starts.

On a machine with a tailstock (`hal/tailstock.hal`) the run puts it where the program's comments say at
each M0 and each end it is started again from, and the JSON gains `tailstock_room_mm`, the least room between it and the turret.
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

from run_headless import Operator, launch_env, lcnc_python, stage_headless_ini, tailstock_least_room, wait_for_turret
from run_trace import TRACE_DEPTH, convert_raw_trace, servo_period_s

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRACE_HAL = os.path.join(REPO_ROOT, "hal", "trace.hal")


def run_outer(args: argparse.Namespace) -> int:
    lcnc = args.linuxcnc_dir
    if not lcnc:
        print("missing --linuxcnc-dir or LINUXCNC_DIR", file=sys.stderr)
        return 2
    lcnc = os.path.abspath(lcnc)
    launcher = os.path.join(lcnc, "scripts", "linuxcnc")
    rip_env = os.path.join(lcnc, "scripts", "rip-environment")
    if not os.path.exists(launcher) or not os.path.exists(rip_env):
        print(f"LinuxCNC not built at {lcnc}", file=sys.stderr)
        return 2

    src_ini = os.path.abspath(args.ini)
    src_ngc = os.path.abspath(args.ngc)
    src_tbl = os.path.abspath(args.tool_table) if args.tool_table else None

    with tempfile.TemporaryDirectory(prefix="intuicam_lcnc_sim_") as tmp:
        ngc_copy = os.path.join(tmp, "program.ngc")
        shutil.copy2(src_ngc, ngc_copy)

        tbl_copy = os.path.join(tmp, "tool.tbl")
        if src_tbl:
            shutil.copy2(src_tbl, tbl_copy)
        else:
            with open(tbl_copy, "w", encoding="utf-8") as fh:
                fh.write("T1 P1 D0.0 Q0\n")

        var_path = os.path.join(tmp, "sim.var")
        with open(var_path, "w", encoding="utf-8") as fh:
            fh.write("")

        ini_copy = os.path.join(tmp, "machine.ini")
        driver_sh = os.path.join(tmp, "display_driver.sh")
        driver_cfg = os.path.join(tmp, "driver_cfg.json")
        result_path = os.path.join(tmp, "result.json")

        wants_probe = (
            args.probe_z_le is not None
            or args.probe_x_le is not None
            or args.probe_always is not None
            or args.touch_cup is not None
        )
        probe_hal = os.path.join(tmp, "probe_sim.hal") if wants_probe else None
        raw_trace = os.path.join(tmp, "trace.raw") if args.trace else None
        extra_hal = [h for h in (probe_hal, TRACE_HAL if args.trace else None) if h]

        # The repo's own probe_sim.hal drives motion.probe-input; replace it with the
        # per-run probe HAL (two drivers on one pin would be a HAL error).
        unit_mm, max_override = stage_headless_ini(
            src_ini,
            ini_copy,
            display_cmd=driver_sh,
            param_file=var_path,
            tool_table=tbl_copy,
            extra_halfiles=extra_hal or None,
            drop_halfiles=("probe_sim.hal",) if probe_hal else (),
            python=lcnc_python(lcnc),
        )

        if args.stock_diameter is not None:
            set_stock(ini_copy, args.stock_diameter, args.stock_length, args.stock_front)
            set_cut(ini_copy, args.stock_kc11, args.stock_mc, args.blades)

        if raw_trace:
            # [TRACE] is read by hal/trace.hal through halcmd's ini substitution.
            with open(ini_copy, "a", encoding="utf-8") as fh:
                fh.write(f"\n[TRACE]\nFILE = {raw_trace}\nDEPTH = {TRACE_DEPTH}\n")

        if probe_hal:
            hal_lines: list[str] = []
            if args.touch_cup is not None:
                # hal/touch_cup_sim.py: a cup on a touch switch in the chuck
                sim = os.path.join(REPO_ROOT, "hal", "touch_cup_sim.py")
                with open(ini_copy, "a", encoding="utf-8") as fh:
                    fh.write(f"\n[TOUCH_CUP]\nFILE = {os.path.abspath(args.touch_cup)}\n")
                hal_lines.extend([
                    f"loadusr -Wn touch-cup-sim {lcnc_python(lcnc)} {sim}\n",
                    "net j0-pos => touch-cup-sim.x\n",
                    "net j1-pos => touch-cup-sim.z\n",
                    "net tool-number-s32 => touch-cup-sim.tool\n",
                    "net trace-line <= motion.program-line => touch-cup-sim.line\n",
                    "net probe-in <= touch-cup-sim.closed => motion.probe-input\n",
                ])
            elif args.probe_always is not None:
                val = 1 if int(args.probe_always) != 0 else 0
                hal_lines.append(f"setp motion.probe-input {val}\n")
            elif args.probe_z_le is not None:
                thresh = args.probe_z_le / unit_mm
                hal_lines.extend([
                    "loadrt comp names=probe_z\n",
                    "addf probe_z servo-thread\n",
                    f"setp probe_z.in1 {thresh:.6f}\n",
                    "net j1-pos => probe_z.in0\n",
                    "net probe-in <= probe_z.out => motion.probe-input\n",
                ])
            elif args.probe_x_le is not None:
                thresh = args.probe_x_le / unit_mm
                hal_lines.extend([
                    "loadrt comp names=probe_x\n",
                    "addf probe_x servo-thread\n",
                    f"setp probe_x.in1 {thresh:.6f}\n",
                    "net j0-pos => probe_x.in0\n",
                    "net probe-in <= probe_x.out => motion.probe-input\n",
                ])
            with open(probe_hal, "w", encoding="utf-8") as fh:
                fh.writelines(hal_lines)

        effective_override = min(max(args.feed_override, 0.01), max(max_override, 1.0))
        with open(driver_cfg, "w", encoding="utf-8") as fh:
            json.dump(
                {
                    "program": ngc_copy,
                    "g54_x": args.g54_x,
                    "g54_z": args.g54_z,
                    "g55_x": args.g55_x,
                    "g55_z": args.g55_z,
                    "feed_override": effective_override,
                    "timeout": args.timeout,
                    "starts": args.starts,
                    "unit_mm": unit_mm,
                    "result": result_path,
                    "trace": bool(raw_trace),
                    "load": args.stock_diameter is not None,
                },
                fh,
            )

        self_path = os.path.abspath(__file__)
        with open(driver_sh, "w", encoding="utf-8") as fh:
            fh.write(
                f"#!/bin/sh\nexec {lcnc_python(lcnc)} {self_path} --driver --config {driver_cfg} \"$@\"\n"
            )
        os.chmod(driver_sh, 0o755)

        env = launch_env(ini_copy)
        cmd = [
            "bash",
            "-c",
            f'source "{rip_env}" && exec "{launcher}" -r "{ini_copy}"',
        ]
        try:
            proc = subprocess.run(
                cmd,
                env=env,
                capture_output=True,
                text=True,
                timeout=args.timeout + 25.0,
                check=False,
            )
            lcnc_rc = proc.returncode
            lcnc_stdout = proc.stdout
            lcnc_stderr = proc.stderr
        except subprocess.TimeoutExpired as exc:
            lcnc_rc = -1
            lcnc_stdout = (exc.stdout or b"").decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
            lcnc_stderr = (exc.stderr or b"").decode("utf-8", errors="replace") if isinstance(exc.stderr, bytes) else (exc.stderr or "")

        if os.path.exists(result_path):
            with open(result_path, "r", encoding="utf-8") as fh:
                payload = json.load(fh)
            payload["linuxcnc_returncode"] = lcnc_rc
        else:
            payload = {
                "ok": False,
                "timed_out": lcnc_rc == -1,
                "soft_limit_error": False,
                "errors": [
                    f"LinuxCNC exited before simulation finished (rc={lcnc_rc})",
                    lcnc_stderr[-1200:] if lcnc_stderr else lcnc_stdout[-1200:],
                ],
                "messages": [],
                "m00_pauses": 0,
                "tools_seen": [],
                "g54_offset_mm": None,
                "g55_offset_mm": None,
                "observed_x_min_mm": None,
                "observed_x_max_mm": None,
                "observed_z_min_mm": None,
                "observed_z_max_mm": None,
                "motion_elapsed_s": None,
                "program_elapsed_s": None,
                "peak_vel_mm_s": None,
                "probe_tripped": False,
                "probed_position_mm": None,
                "linuxcnc_returncode": lcnc_rc,
            }

        if raw_trace and not os.path.exists(raw_trace):
            # LinuxCNC stopped before halsampler wrote anything: report the run's own
            # failure instead of a FileNotFoundError from the converter (#13)
            payload["ok"] = False
            payload.setdefault("errors", []).append("no trace recorded: LinuxCNC never started the sampler")
        elif raw_trace:
            period = servo_period_s(ini_copy)
            info = convert_raw_trace(raw_trace, os.path.abspath(args.trace), unit_mm, period)
            payload["trace_path"] = os.path.abspath(args.trace)
            payload["trace_rows"] = info["rows"]
            payload["trace_dropped"] = info["dropped"]
            payload["trace_overruns"] = max(info["overrun_lines"], int(payload.get("trace_overruns") or 0))
            payload["servo_period_s"] = period

        if args.result:
            with open(args.result, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, indent=2)

        print(json.dumps(payload))
        return 0 if os.path.exists(result_path) else 1


def set_stock(ini_path: str, diameter: float, length: float, front: float) -> None:
    """Replace [STOCK] in a flattened ini (`inivar` reads the first match of a key)."""
    with open(ini_path, encoding="utf-8") as fh:
        text = fh.read()
    if "[STOCK]" not in text:
        raise SystemExit("--stock-diameter: this machine has no spindle load estimate")
    section = f"[STOCK]\nDIAMETER = {diameter}\nLENGTH = {length}\nFRONT = {front}\n\n"
    with open(ini_path, "w", encoding="utf-8") as fh:
        fh.write(re.sub(r"\[STOCK\]\n(?:[^\[\n].*\n|\n)*", section, text))


def set_cut(ini_path: str, kc11: float | None, mc: float | None, blades: str | None) -> None:
    """Replace the given cutting values of [SPINDLE_LOAD] in a flattened ini."""
    values = {"KC11": kc11, "MC": mc, "GROOVE_TOOLS": blades}
    with open(ini_path, encoding="utf-8") as fh:
        head, section, rest = fh.read().partition("[SPINDLE_LOAD]\n")
    end = rest.find("\n[") + 1 or len(rest)
    lines = [ln for ln in rest[:end].splitlines(True) if values.get(ln.split("=")[0].strip()) is None]
    new = [f"{key} = {value}\n" for key, value in values.items() if value is not None]
    with open(ini_path, "w", encoding="utf-8") as fh:
        fh.write(head + section + "".join(new + lines) + rest[end:])


def blade_list(text: str) -> str:
    """`3:2.0 12:3` or `3:2.0,12:3`: tool number and width in mm; an empty text means no blades."""
    items = text.replace(",", " ").split()
    for item in items:
        if not re.fullmatch(r"\d+:\d+(\.\d+)?", item) or float(item.split(":")[1]) <= 0.0:
            raise argparse.ArgumentTypeError(f"{item!r} is not tool:width, such as 3:2.0")
    return " ".join(items)


def drain_errors(err_chan, errors: list[str], linuxcnc_mod, messages: list[str] | None = None) -> None:
    while True:
        msg = err_chan.poll()
        if msg is None:
            break
        kind, text = msg
        cleaned = text.strip()
        if not cleaned:
            continue
        if kind in (linuxcnc_mod.NML_ERROR, linuxcnc_mod.OPERATOR_ERROR):
            if cleaned not in errors:
                errors.append(cleaned)
        elif messages is not None and kind in (
            linuxcnc_mod.OPERATOR_DISPLAY,
            linuxcnc_mod.OPERATOR_TEXT,
            linuxcnc_mod.NML_DISPLAY,
            linuxcnc_mod.NML_TEXT,
        ):
            messages.append(cleaned)


def is_soft_limit_msg(msg: str) -> bool:
    low = msg.lower()
    return (
        "limit" in low
        or "exceed" in low
        or "bounds" in low
        or bool(re.search(r"\bjoint \d+ on limit\b", low))
    )


def run_driver(cfg_path: str) -> int:
    import linuxcnc  # noqa: PLC0415

    with open(cfg_path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)

    program = cfg["program"]
    g54_x = float(cfg["g54_x"])
    g54_z = float(cfg["g54_z"])
    g55_x = cfg.get("g55_x")
    g55_z = cfg.get("g55_z")
    feed_override = float(cfg["feed_override"])
    timeout = float(cfg["timeout"])
    starts_left = int(cfg["starts"]) - 1
    unit_mm = float(cfg.get("unit_mm", 1.0))
    result_path = cfg["result"]
    want_trace = bool(cfg.get("trace"))
    trace_overruns: int | None = None

    errors: list[str] = []
    messages: list[str] = []
    tools_seen: list[int] = []
    m00_pauses = 0
    timed_out = False
    g54_offset_mm: list[float] | None = None
    g55_offset_mm: list[float] | None = None
    x_min = float("inf")
    x_max = float("-inf")
    z_min = float("inf")
    z_max = float("-inf")
    motion_start_t: float | None = None
    motion_end_t: float | None = None
    program_elapsed_s: float | None = None
    peak_vel_mm_s = 0.0

    s = linuxcnc.stat()
    c = linuxcnc.command()
    e = linuxcnc.error_channel()

    # Wait for NML status channel to come online.
    boot_deadline = time.monotonic() + 10.0
    while True:
        try:
            s.poll()
            break
        except linuxcnc.error:
            if time.monotonic() >= boot_deadline:
                errors.append("timed out waiting for linuxcnc.stat()")
                write_result(
                    result_path,
                    ok=False,
                    timed_out=True,
                    errors=errors,
                    messages=messages,
                    m00_pauses=0,
                    tools_seen=[],
                    g54_offset_mm=None,
                    bounds=None,
                )
                return 1
            time.sleep(0.02)

    drain_errors(e, errors, linuxcnc, messages)

    def record_sample(track_motion: bool = False) -> None:
        nonlocal x_min, x_max, z_min, z_max, motion_start_t, motion_end_t, peak_vel_mm_s
        pos = s.actual_position
        x_mm = pos[0] * unit_mm
        z_mm = pos[2] * unit_mm
        x_min = min(x_min, x_mm)
        x_max = max(x_max, x_mm)
        z_min = min(z_min, z_mm)
        z_max = max(z_max, z_mm)
        t = int(s.tool_in_spindle)
        if t > 0 and (not tools_seen or tools_seen[-1] != t):
            if t not in tools_seen:
                tools_seen.append(t)
        if track_motion:
            vel_mm_s = float(s.current_vel) * unit_mm
            if vel_mm_s > peak_vel_mm_s:
                peak_vel_mm_s = vel_mm_s
            if vel_mm_s > 1e-3:
                now = time.monotonic()
                if motion_start_t is None:
                    motion_start_t = now
                motion_end_t = now

    try:
        c.state(linuxcnc.STATE_ESTOP_RESET)
        c.wait_complete(5.0)
        c.state(linuxcnc.STATE_ON)
        c.wait_complete(5.0)

        wait_until = time.monotonic() + 5.0
        while time.monotonic() < wait_until:
            s.poll()
            drain_errors(e, errors, linuxcnc, messages)
            if s.enabled:
                break
            time.sleep(0.02)

        c.home(-1)
        c.wait_complete(5.0)
        wait_until = time.monotonic() + 5.0
        while time.monotonic() < wait_until:
            s.poll()
            drain_errors(e, errors, linuxcnc, messages)
            joints = max(1, int(s.joints))
            if all(s.homed[j] == 1 for j in range(joints)):
                break
            time.sleep(0.02)

        c.load_tool_table()
        c.wait_complete(5.0)

        c.mode(linuxcnc.MODE_MDI)
        c.wait_complete(5.0)
        c.mdi(f"G21 G8 G10 L2 P1 X{g54_x:.6f} Z{g54_z:.6f}")
        c.wait_complete(5.0)
        s.poll()
        drain_errors(e, errors, linuxcnc, messages)
        g54_offset_mm = [s.g5x_offset[0] * unit_mm, s.g5x_offset[2] * unit_mm]

        if g55_x is not None or g55_z is not None:
            g55_rx = 0.0 if g55_x is None else float(g55_x)
            g55_rz = 0.0 if g55_z is None else float(g55_z)
            c.mdi(f"G21 G8 G10 L2 P2 X{g55_rx:.6f} Z{g55_rz:.6f}")
            c.wait_complete(5.0)
            s.poll()
            drain_errors(e, errors, linuxcnc, messages)
            g55_offset_mm = [g55_rx, g55_rz]

        if not errors:
            c.mode(linuxcnc.MODE_AUTO)
            c.wait_complete(5.0)
            if feed_override > 0:
                c.feedrate(feed_override)
                c.wait_complete(2.0)

            c.program_open(program)
            c.wait_complete(5.0)
            s.poll()
            drain_errors(e, errors, linuxcnc, messages)

        if not errors:
            wait_for_turret()
            operator = Operator(program)
            if want_trace:
                set_trace_enable(True)
            c.auto(linuxcnc.AUTO_RUN, 0)
            saw_active = False
            poll_dt = 0.002 if feed_override <= 1.5 else 0.01
            start_t = started_t = time.monotonic()
            deadline = start_t + timeout

            while True:
                s.poll()
                drain_errors(e, errors, linuxcnc, messages)
                record_sample(track_motion=True)

                paused = bool(s.paused or s.interp_state == linuxcnc.INTERP_PAUSED)
                if operator.new_stop(paused, s.current_line):
                    m00_pauses += 1
                    operator.at_stop()
                    c.auto(linuxcnc.AUTO_RESUME)

                active = (
                    s.interp_state != linuxcnc.INTERP_IDLE
                    or s.exec_state != linuxcnc.EXEC_DONE
                    or s.queue > 0
                )
                if active:
                    saw_active = True

                if errors and s.interp_state == linuxcnc.INTERP_IDLE:
                    break
                if saw_active and s.interp_state == linuxcnc.INTERP_IDLE and not paused and s.queue == 0:
                    if starts_left > 0:
                        starts_left -= 1
                        saw_active = False
                        c.wait_complete(2.0)
                        operator.at_stop()
                        c.auto(linuxcnc.AUTO_RUN, 0)
                        started_t = time.monotonic()
                        continue
                    program_elapsed_s = time.monotonic() - start_t
                    time.sleep(0.05)
                    s.poll()
                    drain_errors(e, errors, linuxcnc, messages)
                    record_sample(track_motion=True)
                    break
                if not saw_active and (time.monotonic() - started_t) > 1.0 and s.interp_state == linuxcnc.INTERP_IDLE:
                    break
                if time.monotonic() >= deadline:
                    timed_out = True
                    errors.append(f"simulation timed out after {timeout:.1f}s")
                    c.abort()
                    break
                time.sleep(poll_dt)

    except Exception as exc:  # noqa: BLE001
        errors.append(f"driver exception: {exc}")

    if want_trace:
        try:
            trace_overruns = stop_trace()
        except Exception as exc:  # noqa: BLE001
            errors.append(f"trace: {exc}")

    try:
        s.poll()
    except linuxcnc.error as exc:
        errors.append(f"no status at the end: {exc}")
    drain_errors(e, errors, linuxcnc, messages)
    bounds = (
        (x_min, x_max, z_min, z_max)
        if x_min != float("inf") and z_min != float("inf")
        else None
    )
    motion_elapsed_s = (
        None
        if motion_start_t is None or motion_end_t is None
        else max(0.0, motion_end_t - motion_start_t)
    )
    probe_tripped = bool(getattr(s, "probe_tripped", False))
    raw_probe = getattr(s, "probed_position", None)
    probed_position_mm = (
        [raw_probe[0] * unit_mm, raw_probe[2] * unit_mm] if raw_probe is not None else None
    )
    ok = (len(errors) == 0) and (not timed_out)
    write_result(
        result_path,
        ok=ok,
        timed_out=timed_out,
        errors=errors,
        messages=messages,
        m00_pauses=m00_pauses,
        tools_seen=tools_seen,
        g54_offset_mm=g54_offset_mm,
        g55_offset_mm=g55_offset_mm,
        bounds=bounds,
        motion_elapsed_s=motion_elapsed_s,
        program_elapsed_s=program_elapsed_s,
        peak_vel_mm_s=peak_vel_mm_s if motion_start_t is not None else None,
        probe_tripped=probe_tripped,
        probed_position_mm=probed_position_mm,
        trace_overruns=trace_overruns,
        load_peak_percent=load_peak_percent() if cfg.get("load") else None,
        tailstock_room_mm=tailstock_least_room(),
    )
    return 0


def load_peak_percent() -> float:
    import hal  # noqa: PLC0415

    return float(hal.get_value("spindle-load.peak-percent"))


def set_trace_enable(on: bool) -> None:
    import hal  # noqa: PLC0415  (LinuxCNC's HAL Python module)

    hal.set_p("sampler.0.enable", "1" if on else "0")


def stop_trace(drain_timeout_s: float = 5.0) -> int:
    """Disable the sampler, wait until halsampler has emptied the FIFO, return overruns."""
    import hal  # noqa: PLC0415

    set_trace_enable(False)
    deadline = time.monotonic() + drain_timeout_s
    while time.monotonic() < deadline:
        if int(hal.get_value("sampler.0.curr-depth")) == 0:
            break
        time.sleep(0.01)
    time.sleep(0.1)  # let halsampler flush its last line to the file
    return int(hal.get_value("sampler.0.overruns"))


def write_result(
    path: str,
    *,
    ok: bool,
    timed_out: bool,
    errors: list[str],
    m00_pauses: int,
    tools_seen: list[int],
    g54_offset_mm: list[float] | None,
    bounds: tuple[float, float, float, float] | None,
    g55_offset_mm: list[float] | None = None,
    messages: list[str] | None = None,
    motion_elapsed_s: float | None = None,
    program_elapsed_s: float | None = None,
    peak_vel_mm_s: float | None = None,
    probe_tripped: bool = False,
    probed_position_mm: list[float] | None = None,
    trace_overruns: int | None = None,
    load_peak_percent: float | None = None,
    tailstock_room_mm: float | None = None,
) -> None:
    payload = {
        "ok": ok,
        "timed_out": timed_out,
        "soft_limit_error": any(is_soft_limit_msg(m) for m in errors),
        "errors": errors,
        "messages": [] if messages is None else messages,
        "m00_pauses": m00_pauses,
        "tools_seen": tools_seen,
        "g54_offset_mm": g54_offset_mm,
        "g55_offset_mm": g55_offset_mm,
        "observed_x_min_mm": None if bounds is None else bounds[0],
        "observed_x_max_mm": None if bounds is None else bounds[1],
        "observed_z_min_mm": None if bounds is None else bounds[2],
        "observed_z_max_mm": None if bounds is None else bounds[3],
        "motion_elapsed_s": motion_elapsed_s,
        "program_elapsed_s": program_elapsed_s,
        "peak_vel_mm_s": peak_vel_mm_s,
        "probe_tripped": probe_tripped,
        "probed_position_mm": probed_position_mm,
    }
    if trace_overruns is not None:
        payload["trace_overruns"] = trace_overruns
    if load_peak_percent is not None:
        payload["spindle_load_peak_percent"] = load_peak_percent
    if tailstock_room_mm is not None:
        payload["tailstock_room_mm"] = tailstock_room_mm
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", action="store_true")
    ap.add_argument("--config")
    ap.add_argument("--linuxcnc-dir", default=os.environ.get("LINUXCNC_DIR"))
    ap.add_argument("--ini")
    ap.add_argument("--ngc")
    ap.add_argument("--tool-table")
    ap.add_argument("--g54-x", type=float, default=0.0)
    ap.add_argument("--g54-z", type=float, default=0.0)
    ap.add_argument("--g55-x", type=float, default=None)
    ap.add_argument("--g55-z", type=float, default=None)
    ap.add_argument("--feed-override", type=float, default=25.0)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--starts", type=int, default=1, help="how many times the program is started, one after the other")
    ap.add_argument("--probe-z-le", type=float, default=None)
    ap.add_argument("--probe-x-le", type=float, default=None)
    ap.add_argument("--probe-always", type=int, default=None)
    ap.add_argument("--touch-cup", metavar="JSON", help="touch switch with a cup in the chuck, see hal/touch_cup_sim.py")
    ap.add_argument("--stock-diameter", type=float, help="bar in the chuck, mm: estimate the spindle load")
    ap.add_argument("--stock-length", type=float, default=100.0)
    ap.add_argument("--stock-front", type=float, default=0.0, help="Z of the bar's front in program coordinates")
    ap.add_argument("--stock-kc11", type=float, help="specific cutting force kc1.1 of the bar, N/mm2 (default: steel C45)")
    ap.add_argument("--stock-mc", type=float, help="Kienzle exponent mc of the bar, goes with --stock-kc11")
    ap.add_argument("--blades", type=blade_list, metavar="T:MM", help="grooving and parting tools with their widths, such as '3:2.0 12:3'")
    ap.add_argument("--result")
    ap.add_argument("--trace", help="record the run at the servo rate into this CSV file")
    return ap


def main() -> int:
    ap = build_arg_parser()
    args, unknown = ap.parse_known_args()

    if args.driver:
        # LinuxCNC starts its DISPLAY program with `-ini <file>` appended: ignore it here only.
        if not args.config:
            print("missing --config in --driver mode", file=sys.stderr)
            return 2
        return run_driver(args.config)

    if unknown:
        # A dropped offset, probe or trace flag would run a different setup and report ok (#31).
        ap.error(f"unrecognized arguments: {' '.join(unknown)}")
    if not args.ini or not args.ngc:
        ap.error("--ini and --ngc are required")
    if args.starts < 1:
        ap.error("--starts must be at least 1")
    if (args.stock_kc11 is None) != (args.stock_mc is None):
        ap.error("--stock-kc11 and --stock-mc go together")
    if args.stock_kc11 is not None and not (args.stock_kc11 > 0.0 and 0.0 <= args.stock_mc < 1.0):
        ap.error("--stock-kc11 must be > 0 and --stock-mc from 0 to below 1")
    if args.stock_diameter is None and (args.stock_kc11 is not None or args.blades is not None):
        ap.error("--stock-kc11, --stock-mc and --blades need --stock-diameter")
    return run_outer(args)


if __name__ == "__main__":
    raise SystemExit(main())
