#!/usr/bin/env python3
"""A LinuxCNC session of the Intui lathe that plays an operator at the lid, for test_lid.py.

Original test tooling (proprietary, see LICENSE). `run(lcnc, "name")` starts the headless configuration with the function
`name` below as its display program and returns what it wrote down. Expected values are in the tests.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, "runner")]


def run(lcnc_dir: str, scenario: str, ini_set: dict | None = None, timeout: float = 60.0,
        script: str = os.path.abspath(__file__), keep: str | None = None) -> dict:
    from lcnc_session import _replace_ini  # noqa: PLC0415
    from run_headless import launch_env, lcnc_python, stage_headless_ini  # noqa: PLC0415

    cfg = os.path.join(REPO, "configs", "intui_lathe")
    with tempfile.TemporaryDirectory(prefix="lid_session_") as tmp:
        python, out = lcnc_python(lcnc_dir), os.path.join(tmp, "result.json")
        display, ini, table = (os.path.join(tmp, n) for n in ("display.sh", "machine.ini", "tool.tbl"))
        with open(os.path.join(cfg, "tool.tbl"), encoding="utf-8") as a, open(table, "w", encoding="utf-8") as b:
            b.write(a.read())
        param = os.path.join(keep or tmp, "sim.var")  # `keep`: a folder that outlives this run, for the next one
        open(param, "a").close()
        stage_headless_ini(os.path.join(cfg, "intui_lathe_headless.ini"), ini, display_cmd=display,
                           param_file=param, tool_table=table, python=python)
        for (sec, key), value in (ini_set or {}).items():
            _replace_ini(ini, sec, key, value)
        with open(display, "w", encoding="utf-8") as fh:
            fh.write(f"#!/bin/sh\nexec {python} {script} {scenario} {out}\n")
        os.chmod(display, 0o755)
        env = os.path.join(lcnc_dir, "scripts", "rip-environment")
        p = subprocess.run(["bash", "-c", f'source "{env}" && exec "{lcnc_dir}/scripts/linuxcnc" -r "{ini}"'],
                           env=launch_env(ini), capture_output=True, text=True, timeout=timeout, check=False)
        assert os.path.exists(out), p.stderr[-2000:] + p.stdout[-2000:]
        with open(out, encoding="utf-8") as fh:
            result = json.load(fh)
        assert "crash" not in result, result["crash"]
        return result


class Desk:
    """The operator: buttons, lid and eyes."""

    def __init__(self):
        import hal  # noqa: PLC0415
        import linuxcnc  # noqa: PLC0415

        self.hal, self.l = hal, linuxcnc
        self.s, self.c, self.e = linuxcnc.stat(), linuxcnc.command(), linuxcnc.error_channel()
        self.log: list[str] = []
        self.t0 = time.monotonic()
        self.series: list[list[float]] = []
        self.path: list[tuple[float, float]] = []  # X and Z at every look, here and on the bench
        self.wait(self._answers, 10.0)

    def _answers(self) -> bool:
        try:
            self.s.poll()
            return True
        except self.l.error:
            return False

    def wait(self, true, timeout: float = 5.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if true():
                return True
            self.look()
            time.sleep(0.005)
        return False

    def look(self) -> None:
        try:
            self.s.poll()
        except self.l.error:
            return
        self.path.append((self.s.actual_position[0], self.s.actual_position[2]))
        self.series.append([time.monotonic() - self.t0, self.pin("spindle_ramp.out"), self.pin("lid-sim.angle"),
                            self.pin("lid.shut"), self.pin("lid.state"), self.s.actual_position[0],
                            self.s.actual_position[2]])
        while (m := self.e.poll()) is not None:
            self.log.append(m[1].strip())

    def pause(self, seconds: float) -> None:
        self.wait(lambda: False, seconds)

    def pin(self, name: str) -> float:
        return float(self.hal.get_value(name))

    def set(self, name: str, value) -> None:
        self.hal.set_p(name, str(value))

    def state(self) -> int:
        return int(self.pin("lid.state"))

    def on(self) -> bool:
        self.c.state(self.l.STATE_ESTOP_RESET)
        self.c.wait_complete(2.0)
        self.c.state(self.l.STATE_ON)
        self.c.wait_complete(2.0)
        self.look()
        return bool(self.s.enabled)

    def ready(self) -> bool:
        from run_headless import wait_for_turret  # noqa: PLC0415

        if not self.on():
            return False
        self.c.home(-1)
        self.wait(lambda: all(self.s.homed[:2]))
        wait_for_turret()
        self.c.mode(self.l.MODE_MDI)
        self.c.wait_complete(2.0)
        return True

    def mdi(self, line: str) -> None:
        self.c.mode(self.l.MODE_MDI)
        self.c.wait_complete(1.0)
        self.c.mdi(line)

    def ask(self) -> None:
        """Presses the button for the lid as an operator does: once the last line is done, as the lid refuses while one runs, and
        until the control has taken it."""
        self.c.wait_complete(2.0)
        said = len(self.log)
        self.set("lid.ask", 1)
        self.pause(0.05)
        self.wait(lambda: self.state() == 1 or self.pin("lid.unlock") or not self.pin("lid.shut") or len(self.log) > said, 1.0)
        self.set("lid.ask", 0)

    def rpm(self) -> float:
        return self.pin("spindle_ramp.out")

    def program(self, text: str) -> None:
        path = os.path.join(tempfile.gettempdir(), f"lid_{os.getpid()}.ngc")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text)
        self.c.mode(self.l.MODE_AUTO)
        self.c.wait_complete(2.0)
        self.c.program_open(path)
        self.c.wait_complete(2.0)
        self.c.auto(self.l.AUTO_RUN, 0)
        self.pause(0.1)
        os.unlink(path)


def working_day(d: Desk) -> dict:
    """Asks for the lid while the spindle turns, stops it, opens the lid, tries to start, shuts the lid, starts."""
    r = {"ready": d.ready()}
    d.mdi("G21 G8 M3 S3500")
    r["fast"] = d.wait(lambda: d.rpm() > 3490)
    d.ask()
    d.set("lid-sim.open", 1)  # pulling at the lid all the time
    d.pause(0.5)
    r["angle_while_turning"], r["state_while_turning"] = d.pin("lid-sim.angle"), d.state()
    d.mdi("M5")
    d.wait(lambda: d.pin("lid-sim.angle") > 0.0, 8.0)
    d.look()
    r["rpm_when_it_opened"] = d.rpm()
    d.wait(lambda: d.pin("lid-sim.angle") >= 78.0)
    r["state_open"], r["on_while_open"] = d.state(), bool(d.s.enabled)
    # starting with the lid open
    x = d.s.actual_position[0]
    d.mdi("M3 S500")
    d.pause(0.7)
    d.mdi("G0 X40")
    d.pause(0.7)
    d.program("G21 G8 G54\nM3 S800\nG0 X30\nM2\n")
    d.pause(0.5)
    d.c.mode(d.l.MODE_MANUAL)
    d.c.wait_complete(1.0)
    d.c.teleop_enable(1)
    d.c.wait_complete(1.0)
    d.c.jog(d.l.JOG_CONTINUOUS, False, 0, 5.0)
    d.pause(0.5)
    d.c.jog(d.l.JOG_STOP, False, 0)
    r["moved_while_open"] = abs(d.s.actual_position[0] - x)
    since = next(k for k, p in enumerate(d.series) if p[2] > 0.0)
    r["rpm_while_open"] = max(p[1] for p in d.series[since:])
    # shutting it starts nothing
    d.set("lid-sim.open", 0)
    r["locked_again"] = d.wait(lambda: d.pin("lid.shut") == 1.0 and not d.pin("lid.hold"))
    d.pause(1.0)
    r["moved_after_shutting"] = abs(d.s.actual_position[0] - x)
    r["rpm_after_shutting"] = d.rpm()
    d.mdi("G0 X40")
    d.wait(lambda: abs(d.s.actual_position[0] - 40.0) < 1e-3)
    r["x_after_new_start"] = d.s.actual_position[0]
    return r


def stop_at_m0(d: Desk) -> dict:
    """A program stops at M0 with the spindle off, the lid is opened and shut, the program goes on."""
    r = {"ready": d.ready()}
    d.program("G21 G8 G54\nM3 S800\nG4 P0.3\nM5\nM0\nM3 S900\nG0 X30\nG4 P0.5\nM5\nM2\n")
    d.wait(lambda: d.s.paused)
    d.ask()
    d.set("lid-sim.open", 1)
    r["opened"] = d.wait(lambda: d.pin("lid-sim.angle") > 70.0)
    d.set("lid-sim.open", 0)
    d.wait(lambda: not d.pin("lid.hold"))
    d.pause(0.5)
    r["still_paused"] = bool(d.s.paused)
    d.c.auto(d.l.AUTO_RESUME)
    r["went_on"] = d.wait(lambda: d.rpm() > 890)
    d.wait(lambda: d.s.interp_state == d.l.INTERP_IDLE)
    r["x"] = d.s.actual_position[0]
    return r


def bar_stop(d: Desk, pushes: tuple = (0.0,), program: str = "intui_lathe/bar_stop_demo.ngc", front: float = -51.0,
             to_the_end: bool = True) -> dict:
    """The bar is pulled out against the stop in the turret while the lid is open, then `program` is started a second time.
    `pushes`: mm by which the pull moves the Z slide, one opening of the lid each (bench only). `front`: Z of the stop at the
    bar. Without `to_the_end` the program is stopped once the first tool turns."""
    with open(os.path.join(REPO, "nc_files", program), encoding="utf-8") as fh:
        text = fh.read()
    idle = lambda: d.s.interp_state == d.l.INTERP_IDLE  # noqa: E731
    where = lambda: list(d.s.actual_position[:3:2])  # noqa: E731
    r = {"ready": d.ready(), "tries": []}
    d.program(text)
    r["asks_first"] = d.wait(lambda: d.s.paused)
    r["tool_at_the_check"] = d.s.tool_in_spindle
    d.c.auto(d.l.AUTO_RESUME)
    r["first_run_ended"] = d.wait(lambda: d.s.tool_in_spindle == 9 and idle(), 25.0)
    d.pause(0.3)
    r["stands"], r["rpm"] = where(), d.rpm()
    for push in pushes:
        q = {"messages_before": len(d.log)}
        d.ask()
        d.set("lid-sim.open", 1)
        q["opened"] = d.wait(lambda: d.pin("lid-sim.angle") > 70.0, 8.0)
        d.pause(0.5)
        q["on_open"] = bool(d.s.enabled)
        if push:
            d.set("bench.z-push", d.pin("bench.z-push") + push)
        d.set("lid-sim.open", 0)
        d.wait(lambda: d.pin("lid.shut") and not d.pin("lid.hold") and not d.pin("lid.unlock"))
        d.pause(1.0)
        q["on_again"] = bool(d.s.enabled) or d.switch_on()
        d.pause(0.3)
        q["stands_shut"], q["tool"] = where(), d.s.tool_in_spindle
        start = len(d.path)
        d.program(text)
        q["asks_again"] = bool(d.s.paused)
        q["goes_on"] = d.wait(lambda: d.s.actual_position[2] > front + 1.0, 2.0)
        # along Z first, the bar still in front of the stop: every look taken there, as a late one may find X on its way
        q["x_backing_off"] = max((x for x, z in d.path[start:] if z <= front + 1.0), key=abs, default=q["stands_shut"][0])
        q["faced"] = q["goes_on"] and d.wait(lambda: d.s.tool_in_spindle == 1 and d.rpm() > 100, 25.0)
        if q["faced"] and not to_the_end:
            d.c.abort()
        q["ended"] = d.wait(idle, 15.0)
        d.look()
        q["messages"] = d.log[q.pop("messages_before"):]
        r["tries"].append(q)
    return r


def forced(d: Desk) -> dict:
    """The lid is torn open while the spindle turns; then the stop button."""
    r = {"ready": d.ready()}
    d.mdi("M3 S3000")
    d.wait(lambda: d.rpm() > 2990)
    d.set("lid-sim.force", 1)
    r["off_after_force"] = d.wait(lambda: not d.s.enabled, 1.0)
    r["state"] = d.state()
    r["on_with_the_lid_open"] = d.on()
    d.set("lid-sim.force", 0)
    d.wait(lambda: d.pin("lid.shut"))
    d.wait(lambda: d.rpm() < 1.0)
    d.pause(0.2)
    r["on_again"] = d.on()
    d.pause(0.5)
    r["rpm_after"] = d.rpm()
    d.set("lid.stop", 1)
    r["off_after_stop"] = d.wait(lambda: not d.s.enabled, 1.0)
    r["on_while_pressed"] = d.on()
    d.set("lid.stop", 0)
    d.pause(0.2)
    r["on_after_release"] = d.on()
    return r


def bridged(d: Desk) -> dict:
    """TEST_AT_START = 1 and somebody has taped a magnet to the sensor; then it is taken off."""
    d.set("lid-sim.taped-magnet", 1)
    d.pause(0.3)
    r = {"state": d.state(), "on_before_the_test": d.on()}
    d.ask()
    d.set("lid-sim.open", 1)
    d.wait(lambda: d.state() == 5, 2.0)
    r["state_after_asking"] = d.state()
    d.set("lid-sim.open", 0)
    d.pause(1.5)
    r["on_after_the_fault"] = d.on()
    d.set("lid-sim.taped-magnet", 0)
    d.pause(0.1)
    r["on_without_a_new_try"] = d.on()
    d.ask()
    d.set("lid-sim.open", 1)
    d.wait(lambda: d.pin("lid-sim.angle") > 20.0)
    d.set("lid-sim.open", 0)
    d.wait(lambda: d.pin("lid.shut") and not d.pin("lid.hold"))
    r["on_after_a_good_try"] = d.on()
    return r


def tested(d: Desk) -> dict:
    """TEST_AT_START = 1 and good sensors, once with a magnet held to one while the lid is open."""
    d.pause(0.3)
    r = {"state": d.state(), "on_before_the_test": d.on()}
    d.ask()
    d.set("lid-sim.open", 1)
    d.wait(lambda: d.pin("lid-sim.angle") >= 78.0)
    d.set("lid-sim.taped-magnet", 1)
    d.pause(0.5)
    r["shut_with_a_magnet"], r["on_with_a_magnet"] = d.pin("lid.shut"), d.on()
    d.set("lid-sim.taped-magnet", 0)
    d.set("lid-sim.open", 0)
    d.wait(lambda: d.pin("lid.shut"))
    d.pause(0.2)
    r["on_after_the_test"] = d.on()
    return r


def dead_encoder(d: Desk) -> dict:
    """The encoder reports nothing while the spindle turns; the drive disagrees. Then the other way round."""
    r = {"ready": d.ready()}
    d.mdi("M3 S1000")
    d.wait(lambda: d.rpm() > 990)
    for pin in ("lid-sim.encoder-dead", "lid-sim.drive-lies"):
        d.set(pin, 1)
        d.mdi("M5")
        d.wait(lambda: d.rpm() < 900)
        d.ask()
        d.wait(lambda: d.pin("lid.unlock"), 2.0)
        r[pin] = d.rpm()
        d.set(pin, 0)
        d.set("lid-sim.open", 1)
        d.pause(0.7)
        d.set("lid-sim.open", 0)  # shut it again
        d.wait(lambda: not d.pin("lid.hold"))
        d.mdi("M3 S1000")
        d.wait(lambda: d.rpm() > 990)
    return r


def play(scenarios: dict, desk_of=Desk) -> None:
    """The display program: runs the scenario named on the command line and writes down what it gave."""
    name, out = sys.argv[1:]
    try:
        desk = desk_of()
        result = scenarios[name](desk)
        desk.look()
        result.update(messages=desk.log, series=desk.series)
        desk.c.state(desk.l.STATE_ESTOP)
    except Exception:  # noqa: BLE001
        import traceback  # noqa: PLC0415

        result = {"crash": traceback.format_exc()}
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(result, fh)


if __name__ == "__main__":
    play(globals())
