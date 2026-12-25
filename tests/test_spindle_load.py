"""Load on the Intui lathe's spindle motor (`hal/spindle_load.py`).

References: Kienzle's law Fc = kc1.1 * A * h^-mc (O. Kienzle, VDI-Z 94, 1952) with M = Fc * r;
the cutting power formula Pc = vc * ap * f * kc / 60000 kW (Sandvik Coromant, turning
formulas); IntuiLATHE `mechanics/design/README.md` for the depths this motor holds in steel.
What the drive does above its rating (trip time, drop of speed) has no published values for this
motor: those are regression tests of the assumed model.
"""

from __future__ import annotations

import json
import math
import os
import statistics
import subprocess
import sys

import pytest

from conftest import REPO
from helpers import read_inc_values

sys.path.insert(0, os.path.join(REPO, "hal"))
import spindle_load as sl  # noqa: E402

INC = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))
CFG = sl.DriveConfig.from_ini(lambda s, k: INC.get((s, k)))
DT = 0.004


def kienzle_nm(ap: float, f: float, r: float) -> float:
    return 1500.0 * ap * f ** (1.0 - 0.22) * r * 1e-3


def cut(load, start, end, f, rpm, q=2, width=None, motion=sl.FEED, dt=DT):
    """Straight feed from start to end (z, r); returns the (torque, percent) of every cycle."""
    (z0, r0), (z1, r1) = start, end
    d, v = math.hypot(z1 - z0, r1 - r0), f * rpm / 60.0
    vz, vx = v * (z1 - z0) / d, v * (r1 - r0) / d
    out, n = [], int(d / v / dt)
    for i in range(n + 1):
        load.step(dt, r0 + vx * dt * i, z0 + vz * dt * i, vx, vz, rpm, motion, q, width)
        out.append((load.torque, load.percent))
    return out


def bar(d=40.0, length=60.0, bore=0.0):
    load = sl.SpindleLoad(CFG)
    load.new_stock(d, length, 0.0)
    load.inner = [bore / 2.0] * len(load.inner)
    return load


@pytest.mark.parametrize("ap, f, d, rpm", [(0.5, 0.25, 40.0, 1000.0), (0.9, 0.15, 40.0, 1000.0), (1.0, 0.1, 30.0, 1800.0)])
def test_turning_torque_is_kienzles(ap, f, d, rpm):
    # Reference: Kienzle; the power formula is the second way to the same number.
    load, r = bar(d), d / 2.0 - ap
    got = statistics.median(t for t, _ in cut(load, (1.0, r), (-10.0, r), f, rpm))
    assert got == pytest.approx(kienzle_nm(ap, f, r + ap / 2.0), rel=0.01)
    vc = math.pi * (d - ap) * rpm / 1000.0
    kw = vc * ap * f * 1500.0 * f**-0.22 / 60000.0
    assert got * rpm * 2.0 * math.pi / 60.0 / 1000.0 == pytest.approx(kw, rel=0.01)


def test_second_pass_and_air_carry_no_load():
    load = bar()
    cut(load, (1.0, 19.0), (-10.0, 19.0), 0.2, 1000.0)
    assert max(t for t, _ in cut(load, (1.0, 19.0), (-9.8, 19.0), 0.2, 1000.0)) == 0.0
    assert max(t for t, _ in cut(load, (5.0, 25.0), (-9.8, 25.0), 0.2, 1000.0)) == 0.0


def test_facing_torque_falls_with_the_radius():
    # Reference: Kienzle with the allowance as chip width; the lever is the radius under the edge.
    load, f, rpm = bar(), 0.1, 1000.0
    v = f * rpm / 60.0
    out = cut(load, (-0.5, 21.0), (-0.5, 0.5), f, rpm)
    for r in (18.0, 10.0, 4.0):
        i = round((21.0 - r) / v / DT)
        assert out[i][0] == pytest.approx(kienzle_nm(0.5, f, r), rel=0.02)
    assert load.outer[0] == pytest.approx(0.5, abs=0.01)


def test_boring_and_parting():
    load = bar(40.0, bore=20.0)
    out = cut(load, (1.0, 11.0), (-10.0, 11.0), 0.1, 1000.0, q=3)
    assert statistics.median(t for t, _ in out) == pytest.approx(kienzle_nm(1.0, 0.1, 10.5), rel=0.01)
    load = bar()
    out = cut(load, (-20.0, 21.0), (-20.0, 15.0), 0.05, 1000.0, width=3.0)
    i = round((21.0 - 17.0) / (0.05 * 1000.0 / 60.0) / DT)
    assert out[i][0] == pytest.approx(kienzle_nm(3.0, 0.05, 17.0), rel=0.02)
    assert load.outer[100] == 20.0, "the groove is as wide as the blade"


def test_a_blade_fed_into_the_face_cuts_over_its_width():
    # Reference: Kienzle; a 3 mm face grooving blade with its inner corner at r 12, then 2 mm further in.
    load = bar()
    first = cut(load, (1.0, 12.0), (-2.0, 12.0), 0.05, 1000.0, width=3.0)
    assert first[-20][0] == pytest.approx(kienzle_nm(3.0, 0.05, 13.5), rel=0.01)
    second = cut(load, (1.0, 10.0), (-2.0, 10.0), 0.05, 1000.0, width=3.0)
    assert second[-20][0] == pytest.approx(kienzle_nm(2.0, 0.05, 11.0), rel=0.01)


def test_volume_removed_is_pappus():
    # Reference: Pappus: work = kc * volume, with the volume of the ring turned off.
    load, ap, f, rpm = bar(), 1.0, 0.2, 1000.0
    out = cut(load, (1.0, 19.0), (-20.05, 19.0), f, rpm)
    work = sum(t for t, _ in out) * DT * rpm * 2.0 * math.pi / 60.0
    volume = math.pi * (20.0**2 - 19.0**2) * 20.0
    assert work == pytest.approx(1500.0 * f**-0.22 * volume * 1e-3, rel=0.01)


@pytest.mark.parametrize("d, ap", [(40.0, 0.9), (100.0, 0.35)])
def test_depths_the_motor_holds(d, ap):
    # Reference: IntuiLATHE mechanics/design/README.md: in steel the motor holds 0.9 mm depth at
    # 40 mm diameter and 0.35 mm at 100 mm, at 0.15 mm per turn.
    pct = statistics.median(p for _, p in cut(bar(d), (1.0, d / 2.0 - ap), (-5.0, d / 2.0 - ap), 0.15, 600.0))
    assert 90.0 <= pct <= 100.0


def test_rated_torque_curve():
    # Reference: IntuiCAM MachineProfile::intui_lathe: 6.13 Nm up to 2000 rpm, 1.28 kW from there on.
    assert CFG.rated(500.0) == CFG.rated(2000.0) == 6.13
    for rpm in (2000.0, 2700.0, 3500.0):
        assert CFG.rated(rpm) * rpm * 2.0 * math.pi / 60.0 == pytest.approx(1280.0, rel=0.005)


def test_drive_model():
    # Regression test of the assumed overload model.
    def run(torque, seconds):
        load, t = bar(0.0), 0.0
        while t < seconds and not load.tripped:
            load._drive(DT, torque, 1000.0 - load.slip, 1000.0)
            t += DT
        return load, t

    assert not run(6.13, 60.0)[0].tripped
    load, t = run(3 * 6.13, 10.0)
    assert load.tripped and t == pytest.approx(2.0, abs=0.02) and load.slip == pytest.approx(0.0, abs=1e-6)
    load, t = run(2 * 6.13, 10.0)
    assert load.tripped and t == pytest.approx(2.0 * 8.0 / 3.0, abs=0.02)
    load, t = run(4 * 6.13, 10.0)
    assert load.tripped and t < 2.0 and load.slip > 0.0


# ---- in LinuxCNC --------------------------------------------------------------------------------
SIGNALS = ("spindle-load.torque", "spindle-load.percent", "spindle-load.overload", "spindle-load.slip", "spindle-load.fault")
STOCK = {("STOCK", "DIAMETER"): "40", ("STOCK", "LENGTH"): "60"}
HEAD = "G21 G18 G90 G8 G95 G54\nG53 G0 X60\nT1 M6 G43\nG97 S1000 M3\n"


def test_live_torque_in_a_steady_pass(sim):
    # Reference: Kienzle. G54 shifted: the load counts from the program's axis and face.
    r = sim("intui-lathe", HEAD + "F0.2\nG0 X19.5 Z2\nG1 Z-10\nG0 X25\nM5\nM2\n", signals=SIGNALS, ini_set=STOCK, g54=(5.0, -20.0))
    assert r["ok"], r["errors"]
    s = r["series"]
    inside = [t for t, z in zip(s["sig"]["spindle-load.torque"], s["z"]) if -29.0 < z < -22.0 and t]
    assert len(inside) > 100
    assert statistics.median(inside) == pytest.approx(kienzle_nm(0.5, 0.2, 19.75), rel=0.02)
    assert max(s["sig"]["spindle-load.slip"]) == 0.0


def test_live_overload_trips_the_drive_and_stops_the_machine(sim):
    # Reference: LinuxCNC motion docs: spindle.N.amp-fault-in is the external drive fault.
    with open(os.path.join(REPO, "nc_files", "intui_lathe", "overload_demo.ngc"), encoding="utf-8") as fh:
        r = sim("intui-lathe", fh.read(), signals=SIGNALS, ini_set=STOCK)
    assert not r["ok"] and any("Spindle drive: overload" in e for e in r["errors"]), r["errors"]
    s = r["series"]
    assert s["sig"]["spindle-load.fault"][-1] == 1
    assert s["x"][-1] == pytest.approx(18.0, abs=0.01) and -28.0 < s["z"][-1] < 0.0, "the first pass ends, the second does not"


def test_live_cut_above_the_peak_torque_slows_the_spindle(sim):
    r = sim("intui-lathe", HEAD + "F0.25\nG0 X16.5 Z1\nG1 Z-30\nG0 X25\nM2\n", ini_set=STOCK,
            signals=(*SIGNALS, "spindle-fb-rps"))
    assert not r["ok"] and max(r["series"]["sig"]["spindle-load.slip"]) > 50.0
    assert max(r["series"]["sig"]["spindle-load.percent"]) > 300.0


def test_live_threads_and_no_stock_carry_no_load(sim):
    thread = "G0 X21 Z3\nG33 Z-10 K1.5\nG0 X25\nG0 Z3\nG0 X19.6\nG33 Z-10 K1.5\nG0 X25\nM5\nM2\n"
    r = sim("intui-lathe", HEAD + thread, signals=SIGNALS, ini_set=STOCK)
    assert r["ok"], r["errors"]
    assert max(r["series"]["sig"]["spindle-load.torque"]) == 0.0
    r = sim("intui-lathe", HEAD + "F0.25\nG0 X10 Z1\nG1 Z-10\nM5\nM2\n", signals=SIGNALS)
    assert r["ok"] and max(r["series"]["sig"]["spindle-load.torque"]) == 0.0, r["errors"]


def run_sim(lcnc, tmp_path, ngc, *options):
    prog = tmp_path / "p.ngc"
    prog.write_text(ngc, encoding="utf-8")
    out = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--linuxcnc-dir", lcnc,
                          "--ini", os.path.join(REPO, "configs", "intui_lathe", "intui_lathe_headless.ini"),
                          "--ngc", str(prog), "--tool-table", os.path.join(REPO, "configs", "intui_lathe", "tool.tbl"),
                          "--feed-override", "1", "--stock-diameter", "40", *options], capture_output=True, text=True, check=False)
    return json.loads(out.stdout)


def test_run_sim_reports_the_peak_load(lcnc, tmp_path):
    # Reference: Kienzle: 1 mm deep at 0.1 mm per turn from D40.
    res = run_sim(lcnc, tmp_path, HEAD + "F0.1\nG0 X19 Z1\nG1 Z-5\nG0 X25\nM5\nM2\n")
    assert res["ok"], res["errors"]
    assert res["spindle_load_peak_percent"] == pytest.approx(100.0 * kienzle_nm(1.0, 0.1, 19.5) / 6.13, rel=0.05)


def test_run_sim_takes_the_bars_material(lcnc, tmp_path):
    # Reference: Kienzle with brass, group 27 of VDI 3323: kc1.1 700 N/mm2, mc 0.27 (ISCAR catalogue, page 1112).
    # The same demo trips the drive in C45 (test_live_overload_trips_the_drive_and_stops_the_machine).
    with open(os.path.join(REPO, "nc_files", "intui_lathe", "overload_demo.ngc"), encoding="utf-8") as fh:
        res = run_sim(lcnc, tmp_path, fh.read(), "--stock-kc11", "700", "--stock-mc", "0.27")
    want = 700.0 * 1.5 * 0.25 ** (1.0 - 0.27) * 18.75 * 1e-3  # second pass: 1.5 mm deep from D39
    assert res["ok"], res["errors"]
    assert res["spindle_load_peak_percent"] == pytest.approx(100.0 * want / 6.13, rel=0.05)


@pytest.mark.parametrize("blades, width", [("1:3", 3.0), ("", CFG.edge_mm)])
def test_run_sim_takes_the_blades(lcnc, tmp_path, blades, width):
    # Reference: Kienzle: a plunge cuts over the width of the blade; a tool that is no blade over its longest edge.
    res = run_sim(lcnc, tmp_path, HEAD + "F0.03\nG0 X21 Z-20\nG1 X17\nG0 X25\nM5\nM2\n", "--blades", blades)
    assert res["ok"], res["errors"]
    assert res["spindle_load_peak_percent"] == pytest.approx(100.0 * kienzle_nm(width, 0.03, 20.0) / 6.13, rel=0.05)


@pytest.mark.parametrize("options", [("--stock-kc11", "700"), ("--stock-kc11", "0", "--stock-mc", "0.2"), ("--blades", "3")])
def test_run_sim_refuses_half_a_material(options):
    # No outside reference: regression test of the options.
    out = subprocess.run([sys.executable, os.path.join(REPO, "runner", "run_sim.py"), "--ini", "x", "--ngc", "x",
                          "--stock-diameter", "40", *options], capture_output=True, text=True, check=False)
    assert out.returncode == 2 and options[0] in out.stderr
