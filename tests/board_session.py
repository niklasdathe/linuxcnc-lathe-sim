#!/usr/bin/env python3
"""LinuxCNC sessions of the real Intui lathe's configuration against the stand-in for its Mesa 7C81, for test_board.py.

Original test tooling (proprietary, see LICENSE). `run(lcnc, "name")` starts `intui_lathe_7c81_bench.ini` with the function
`name` below as its display program and returns what it wrote down. Expected values are in the tests.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, "runner"), os.path.join(REPO, "hal")]

from lid_session import Desk, bar_stop  # noqa: E402

FOLDER = os.path.join(REPO, "configs", "intui_lathe_7c81")


def run(lcnc_dir: str, scenario: str, ini_set: dict | None = None, timeout: float = 120.0, halfile: str | None = None) -> dict:
    """`halfile`: HAL commands that are loaded last, before LinuxCNC's threads start."""
    from lcnc_session import _replace_ini  # noqa: PLC0415
    from run_headless import launch_env, lcnc_python, stage_headless_ini  # noqa: PLC0415

    with tempfile.TemporaryDirectory(prefix="board_session_") as tmp:
        os.chmod(tmp, 0o755)  # LinuxCNC's realtime part runs as another user when root starts it
        python, out = lcnc_python(lcnc_dir), os.path.join(tmp, "result.json")
        display, ini, table = (os.path.join(tmp, n) for n in ("display.sh", "machine.ini", "tool.tbl"))
        with open(os.path.join(FOLDER, "tool.tbl"), encoding="utf-8") as a, open(table, "w", encoding="utf-8") as b:
            b.write(a.read())
        open(os.path.join(tmp, "sim.var"), "w").close()
        last = os.path.join(tmp, "last.hal")
        with open(last, "w", encoding="utf-8") as fh:
            fh.write(halfile or "")
        stage_headless_ini(os.path.join(FOLDER, "intui_lathe_7c81_bench.ini"), ini, display_cmd=display,
                           param_file=os.path.join(tmp, "sim.var"), tool_table=table, python=python,
                           extra_halfiles=[last] if halfile else None)
        for (sec, key), value in (ini_set or {}).items():
            _replace_ini(ini, sec, key, value)
        with open(display, "w", encoding="utf-8") as fh:
            fh.write(f"#!/bin/sh\nexec {python} {os.path.abspath(__file__)} {scenario} {out}\n")
        os.chmod(display, 0o755)
        env = os.path.join(lcnc_dir, "scripts", "rip-environment")
        p = subprocess.run(["bash", "-c", f'source "{env}" && exec "{lcnc_dir}/scripts/linuxcnc" -r "{ini}"'],
                           env=launch_env(ini), capture_output=True, text=True, timeout=timeout, check=False)
        text = p.stderr[-6000:] + p.stdout[-6000:]
        assert os.path.exists(out), text
        with open(out, encoding="utf-8") as fh:
            result = json.load(fh)
        assert "crash" not in result, result["crash"] + text
        result["launcher"] = text
        return result


class Bench(Desk):
    def look(self) -> None:
        try:
            self.s.poll()
        except self.l.error:
            return
        self.path.append((self.s.actual_position[0], self.s.actual_position[2]))
        while (m := self.e.poll()) is not None:
            self.log.append(m[1].strip())

    def rpm(self) -> float:
        return self.pin("bench.rpm")

    def switch_on(self, timeout: float = 15.0) -> bool:
        """F1, wait for the drives, F2."""
        self.c.state(self.l.STATE_ESTOP_RESET)
        if not self.wait(lambda: self.pin("power.ok") and self.s.task_state == self.l.STATE_ESTOP_RESET, timeout):
            return False
        self.c.state(self.l.STATE_ON)
        return self.wait(lambda: self.s.enabled, 2.0)

    def on_at_once(self) -> bool:
        """F1 and F2 without waiting, as an impatient hand does; whether the machine is on at any moment of a second."""
        end, seen = time.monotonic() + 1.0, False
        self.c.state(self.l.STATE_ESTOP_RESET)
        self.c.state(self.l.STATE_ON)
        while time.monotonic() < end:
            seen = seen or bool(self.pin("motion.motion-enabled"))
            time.sleep(0.001)
        return seen

    def ready(self) -> bool:
        from run_headless import wait_for_turret  # noqa: PLC0415

        if not self.switch_on():
            return False
        self.c.home(-1)
        if not self.wait(lambda: all(self.s.homed[:2])):
            return False
        wait_for_turret()
        return True

    def at(self) -> list[float]:
        """Where LinuxCNC thinks the slides are and where they are."""
        self.look()
        return [self.s.joint_actual_position[0], self.s.joint_actual_position[1], self.pin("bench.x"), self.pin("bench.z")]

    def there(self, x: float, z: float, timeout: float = 10.0) -> bool:
        return self.wait(lambda: abs(self.pin("bench.x") - x) < 2e-3 and abs(self.pin("bench.z") - z) < 2e-3
                         and self.s.interp_state == self.l.INTERP_IDLE, timeout)


def day(d: Bench) -> dict:
    """Switch on, home, move, turn, change a tool, open the lid and push a slide, go on."""
    r = {"before": d.at(), "mains_before": d.pin("bench.mains")}
    t = time.monotonic()
    r["on"] = d.switch_on()
    r["took"] = time.monotonic() - t
    r["at_on"] = d.at()
    d.c.home(-1)
    r["homed"] = d.wait(lambda: all(d.s.homed[:2]))
    d.pause(0.3)
    r["at_homed"] = d.at()
    d.mdi("G21 G8 G90 G53 G0 X55 Z100")
    r["arrived"], r["at_end"] = d.there(55, 100), d.at()
    r["turret_ready"] = d.wait(lambda: d.pin("turret.state") == 1 and not d.pin("turret.moving"))
    d.mdi("T1 M6")
    r["changed"] = d.wait(lambda: d.pin("bench.station") == 3 and d.pin("turret.locked") and d.s.tool_in_spindle == 1, 15.0)
    r["rpm"] = {}
    for word, rpm in (("M3", 1000), ("M3", 3500), ("M4", 600)):
        d.mdi(f"{word} S{rpm}")
        d.pause(0.2)
        d.wait(lambda: d.pin("spindle.0.at-speed"))
        d.pause(1.0)
        r["rpm"][f"{word} S{rpm}"] = [d.rpm(), d.pin("bench.volts"), d.pin("hm2_7c81.0.encoder.00.velocity-rpm")]
    # the lid
    d.mdi("M5")
    d.ask()
    d.set("lid-sim.open", 1)
    r["opened"] = d.wait(lambda: d.pin("lid-sim.angle") > 70.0, 8.0)
    r["rpm_open"], r["mains_open"], r["on_open"] = d.rpm(), d.pin("bench.mains"), bool(d.s.enabled)
    d.set("bench.x-push", 3.2)
    d.set("bench.z-push", -1.5)
    r["on_with_lid_open"] = d.on_at_once()
    d.set("lid-sim.open", 0)
    d.wait(lambda: d.pin("lid.shut") and not d.pin("lid.unlock"))
    d.pause(1.0)
    r["mains_after_shutting"] = d.pin("bench.mains")
    r["on_again"], r["at_again"] = d.switch_on(), d.at()
    r["still_homed"] = all(d.s.homed[:2])
    d.pause(0.3)
    d.mdi("G53 G0 X40 Z90")
    r["arrived_again"], r["at_last"] = d.there(40, 90), d.at()
    r["frames"], r["io_error"] = d.pin("bench.frames"), d.pin("hm2_7c81.0.io_error")
    return r


def thread(d: Bench) -> dict:
    """G33 K1.5 at 400 rpm: way of the slide per turn of the spindle, and where a second pass starts."""
    r = {"ready": d.ready()}
    d.mdi("G21 G8 G90 G53 G0 X55 Z100")
    d.there(55, 100)
    d.mdi("M3 S400")
    d.wait(lambda: d.pin("spindle.0.at-speed"))
    d.pause(1.0)
    r["passes"] = []
    for _ in range(2):
        d.mdi("G53 G0 Z100")
        d.there(55, 100)
        d.mdi("G91 G33 Z-30 K1.5")
        seen = []
        end = time.monotonic() + 6.0
        while time.monotonic() < end and d.pin("bench.z") > 70.01:
            seen.append([d.pin("bench.revs"), d.pin("bench.z")])
            time.sleep(0.005)
        r["passes"].append(seen)
        d.mdi("G90")
    return r


def wheel(d: Bench) -> dict:
    """The hand wheel with its switch on X, on Z, off; first without manual machining, then without its safe mode."""
    r = {"ready": d.ready(), "at": []}
    d.c.mode(d.l.MODE_MANUAL)
    d.c.wait_complete(1.0)
    d.c.teleop_enable(1)
    d.c.wait_complete(1.0)
    clicks = 0
    d.set("wheel.step", 0.1)
    d.set("wheel.safe", 0)
    for on, switch, n in ((0, "x", 20), (1, "x", 50), (1, "z", -30), (1, None, 40)):
        d.set("wheel.on", on)
        for a in "xz":
            d.set(f"bench.wheel-on-{a}", int(a == switch))
        d.pause(0.1)
        r["at"].append([d.pin("bench.x"), d.pin("bench.z")])
        for _ in range(abs(n)):
            clicks += 1 if n > 0 else -1
            d.set("bench.wheel", clicks)
            time.sleep(0.01)
        d.pause(0.5)
    r["at"].append([d.pin("bench.x"), d.pin("bench.z")])
    return r


def stop_button(d: Bench) -> dict:
    """The button while everything moves; released; then with one of its contacts stuck."""
    r = {"ready": d.ready()}
    d.mdi("M3 S2000")
    d.wait(lambda: d.rpm() > 1900)
    d.set("bench.stop", 1)
    t = time.monotonic()
    d.wait(lambda: not d.pin("bench.mains"), 1.0)
    r["mains_off_after"] = time.monotonic() - t
    r["off"] = d.wait(lambda: not d.s.enabled, 1.0)
    d.set("bench.stop", 0)
    d.pause(1.0)
    r["mains_after_release"] = d.pin("bench.mains")
    d.wait(lambda: d.rpm() < 1.0, 10.0)
    r["on_again"] = d.switch_on()
    d.set("bench.stop-2-stuck", 1)
    d.set("bench.stop", 1)
    d.pause(1.0)
    d.set("bench.stop", 0)
    d.pause(0.3)
    r["state_stuck"], r["on_stuck"], r["mains_stuck"] = d.pin("power.state"), d.switch_on(1.0), d.pin("bench.mains")
    return r


def welded(d: Bench) -> dict:
    r = {"ready": d.ready()}
    d.set("bench.weld-1", 1)
    d.set("lid-sim.force", 1)
    r["off"] = d.wait(lambda: not d.s.enabled, 1.0)
    d.pause(0.5)
    r["mains"], r["state"] = d.pin("bench.mains"), d.pin("power.state")
    d.set("lid-sim.force", 0)
    d.wait(lambda: d.pin("lid.shut"))
    r["on"] = d.switch_on(1.0)
    return r


def own_stop(d: Bench) -> dict:
    """LinuxCNC's emergency stop on the screen while the spindle turns: braked first, then without mains."""
    r = {"ready": d.ready()}
    d.mdi("M3 S3000")
    d.wait(lambda: d.rpm() > 2990)
    d.c.state(d.l.STATE_ESTOP)
    t = time.monotonic()
    d.wait(lambda: not d.pin("bench.mains"), 5.0)
    r["rpm_when_cut"], r["after"] = d.rpm(), time.monotonic() - t
    return r


def crash(d: Bench) -> dict:
    """The slide is pushed off its place while the drive holds it; then a dead drive; then an empty battery."""
    r = {"ready": d.ready()}
    d.set("bench.x-push", 0.5)
    r["off_after_push"] = d.wait(lambda: not d.s.enabled, 2.0)
    r["on_again"] = d.switch_on()
    d.pause(0.2)
    r["at"] = d.at()
    d.set("bench.z-silent", 1)
    r["off_when_silent"] = d.wait(lambda: not d.s.enabled, 3.0)
    d.pause(0.5)
    r["on_while_silent"] = d.switch_on(12.0)
    d.set("bench.z-silent", 0)
    d.set("bench.x-battery-empty", 1)
    d.pause(0.5)
    r["on_without_battery"] = d.switch_on(12.0)
    return r


def process(name: str) -> int:
    """Number of the running HAL component `name`, a Python file."""
    for n in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{n}/cmdline", "rb") as fh:
                words = fh.read().split(b"\0")
        except OSError:  # ended meanwhile
            continue
        if any(os.path.basename(w) == name.encode() for w in words[1:2]):
            return int(n)
    raise LookupError(name)


def hold_up(number: int, seconds: float) -> None:
    """Stops a process for a moment, as a busy computer does."""
    os.kill(number, signal.SIGSTOP)
    time.sleep(seconds)
    os.kill(number, signal.SIGCONT)


def busy_computer(d: Bench) -> dict:
    """The stand-in for the board stops for 30 ms again and again during rapid moves, then the lid's control for 80 ms just as
    its button is pressed."""
    r = {"ready": d.ready(), "at": []}
    board, lid = process("mesa_7c81_sim.py"), process("lid_lock.py")
    for x, z in ((55, 150), (40, 60), (55, 150), (40, 60)):
        d.mdi(f"G21 G8 G90 G53 G0 X{x} Z{z}")
        for _ in range(4):
            time.sleep(0.1)
            hold_up(board, 0.03)
        r["at"].append([d.there(x, z), [x, z] * 2, d.at()])
    r["on"] = bool(d.s.enabled)
    d.mdi("M3 S600")
    d.wait(lambda: d.pin("spindle.0.at-speed"))
    d.mdi("M5")
    t = threading.Thread(target=hold_up, args=(lid, 0.08))
    t.start()
    d.ask()
    t.join()
    d.set("lid-sim.open", 1)
    r["opened"] = d.wait(lambda: d.pin("lid-sim.angle") > 70.0, 8.0)
    return r


def switched_on(d: Bench) -> dict:
    return {"on": d.switch_on(), "state": d.pin("power.state")}


def pulled_too_hard(d: Bench) -> dict:
    """The bar stop: the first pull moves the Z slide by 0.5 mm, then somebody brings it back to 0.02 mm."""
    return bar_stop(d, (0.5, -0.48))


def posted_bar_stop(d: Bench) -> dict:
    """The same pulls with a program of IntuiCAM, up to its first cut."""
    return bar_stop(d, (0.5, -0.48), "intuicam/collar_shaft_intui_bar_stop.ngc", 1.0, to_the_end=False)


if __name__ == "__main__":
    scenario, out = sys.argv[1:3]
    try:
        d = Bench()
        d.pause(0.5)
        result = globals()[scenario](d)
        d.pause(0.1)
        result["log"] = d.log
    except Exception:  # noqa: BLE001
        import traceback

        result = {"crash": traceback.format_exc()}
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(result, fh)
