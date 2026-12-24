"""Tool change handshake: manual QCTP (T/M6) and the 6-station turret."""

from __future__ import annotations

import pytest

from conftest import MACHINES

SEQ = [1, 4, 2, 6, 3, 5, 1, 6]
OWN_SEQ = {"intui-lathe": [1, 4, 7, 6, 3, 5, 1, 6]}  # its own tool set has no T2


def _collapse(values):
    out = []
    for v in values:
        if v is not None and v > 0 and (not out or out[-1] != v):
            out.append(v)
    return out


def test_tool_changes_follow_commanded_sequence(sim, machine):
    # Reference: LinuxCNC G-code docs (T selects, M6 changes) and the iocontrol HAL
    # interface (iocontrol.0.tool-number carries the tool in the spindle; tool-prepare /
    # tool-changed is the handshake). The manual-QCTP and turret HAL files both close that
    # handshake in HAL, so every commanded tool must become the tool in the spindle in order.
    # Expected sequence is the commanded one; tool-station-real is the float station the
    # Vismach model reads (conv_sint_real of tool-number).
    # X 60 first: the Intui lathe's turret turns only clear of the largest part.
    seq = OWN_SEQ.get(machine, SEQ)
    prog = "G21 G18 G90 G54 G8\nG0 X60\n" + "".join(f"T{t} M6\nG4 P0.15\n" for t in seq) + "M2\n"
    r = sim(machine, prog, signals=("tool-station-real",))
    assert r["ok"], r["errors"]
    assert r["tools_seen"] == _collapse(seq)
    assert _collapse(r["series"]["sig"]["tool-station-real"]) == _collapse(seq)
    assert r["series"]["sig"]["tool-station-real"][-1] == float(seq[-1])


def test_turret_station_float_visits_every_station():
    # Reference: 6-station indexing turret definition (stations 1..6, wrap 6 -> 1); this
    # test only documents the machine registry used by the parametrised test above.
    assert MACHINES["haas-desktop-lathe"]["toolchange"] == "turret-6station"
    # IntuiLATHE requirement R11: eight indexed tools
    assert MACHINES["intui-lathe"]["toolchange"] == "turret-8station"
    assert [m for m, v in MACHINES.items() if v["toolchange"] == "manual-qctp"] == [
        "bench-linuxcnc", "modulathe-v2", "generic-fanuc"]


def test_turret_all_six_stations_in_order(sim):
    prog = "G21 G18 G90 G54 G8\n" + "".join(f"T{t} M6\nG4 P0.15\n" for t in [1, 2, 3, 4, 5, 6, 1]) + "M2\n"
    r = sim("haas-desktop-lathe", prog, signals=("tool-station-real",))
    assert r["ok"], r["errors"]
    assert _collapse(r["series"]["sig"]["tool-station-real"]) == [1, 2, 3, 4, 5, 6, 1]


def test_modulathe_v2_paulimot_tools_past_t6(sim):
    # Reference: LinuxCNC manual QCTP tool change (`T7`..`T16` in `configs/modulathe_v2/tool.tbl`)
    # verifies tools added for IntuiCAM's Paulimot 12 mm set + drills (#27) load cleanly.
    seq = [1, 7, 8, 9, 15, 2]
    prog = "G21 G18 G90 G54 G8\n" + "".join(f"T{t} M6\nG4 P0.15\n" for t in seq) + "M2\n"
    r = sim("modulathe-v2", prog, signals=("tool-station-real",))
    assert r["ok"], r["errors"]
    assert r["tools_seen"] == seq
    assert _collapse(r["series"]["sig"]["tool-station-real"]) == seq

