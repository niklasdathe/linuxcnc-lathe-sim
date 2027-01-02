"""The real Intui lathe's configuration (configs/intui_lathe_7c81): LinuxCNC's own SPI driver for the Mesa 7C81 runs against a
stand-in for the board, its interface board and the drives (`hal/spidev_bench.c`, `hal/mesa_7c81_sim.py`, `hal/a6_drive_sim.py`).

References: LinuxCNC's man pages hm2_spix(9) and hostmot2(9); Mesa's register map of HostMot2 and manual of the 7C81;
StepperOnline A6-RS manual; Modbus over serial line V1.02; IntuiLATHE `mechanics/docs/safety.md`. Waiting times in [DRIVES] are
our own choice: regression only. None of this shows how the real board and drives behave.
"""

from __future__ import annotations

import os
import pty
import re
import struct
import sys
import threading
import time
import tty
from types import SimpleNamespace

import pytest

from board_session import FOLDER, run
from conftest import REPO
from helpers import read_inc_values

sys.path.insert(0, os.path.join(REPO, "hal"))
import a6_drive_sim as a6  # noqa: E402
import drive_bus  # noqa: E402
import drive_power as dp  # noqa: E402
import mesa_7c81_sim as mesa  # noqa: E402

REAL = read_inc_values(os.path.join(FOLDER, "machine.inc"))
SIM = read_inc_values(os.path.join(REPO, "configs", "intui_lathe", "machine.inc"))


def num(sec: str, key: str) -> float:
    return float(REAL[(sec, key)])


# ---- configuration
def test_the_real_lathe_has_the_same_limits_as_the_simulated_one():
    # Reference: configs/intui_lathe/machine.inc, whose values come from IntuiLATHE
    own = {("TURRET", k) for k in ("MOTOR_STEPS", "PULSE_NS", "DIR_NS", "STEPGEN_MAXVEL", "STEPGEN_MAXACCEL")}
    for sec in ("AXIS_X", "AXIS_Z", "JOINT_0", "JOINT_1", "TURRET", "LID", "TRAJ", "SPINDLE_0"):
        for (s, k), v in SIM.items():
            if s == sec and k not in ("FERROR", "MIN_FERROR", "TEST_AT_START"):
                assert REAL[(s, k)] == v, (s, k)
        extra = {(s, k) for s, k in REAL if s == sec} - set(SIM) - own
        assert {k for _, k in extra} <= {"STEP_SCALE", "STEPGEN_MAXVEL", "STEPGEN_MAXACCEL", "HOME_ABSOLUTE_ENCODER"}
    # Reference: IntuiLATHE docs/safety.md, the real lathe tries both sensors after switching on
    assert num("LID", "TEST_AT_START") == 1


def test_scales():
    # Reference: closed form. 10000 pulses / 5 mm = 2000 per mm; 5 V of a 10 V scale at the motor, through the belt 1.5:1
    for k, a in enumerate("XZ"):
        assert num(f"JOINT_{k}", "STEP_SCALE") == num("DRIVES", f"{a}_SIGN") * num("DRIVES", "PULSES_PER_TURN") / num("DRIVES", "LEAD")
        assert num(f"JOINT_{k}", "HOME_ABSOLUTE_ENCODER") == 2  # ini-homing: position from the encoder, no move
        # Reference: hostmot2(9): the longest pulse and gap that still allow the highest speed
        assert num(f"JOINT_{k}", "STEPGEN_MAXVEL") * abs(num(f"JOINT_{k}", "STEP_SCALE")) <= 1e9 / (2 * num("DRIVES", "PULSE_NS"))
        assert num(f"JOINT_{k}", "STEPGEN_MAXVEL") > num(f"JOINT_{k}", "MAX_VELOCITY")
    assert num("SPINDLE_DRIVE", "RPM_AT_5V") == num("SPINDLE_DRIVE", "RPM_AT_10V") / 2 / num("SPINDLE_DRIVE", "BELT")
    assert num("SPINDLE_DRIVE", "RPM_AT_5V") > num("SPINDLE_0", "MAX_FORWARD_VELOCITY") + num("SPINDLE_DRIVE", "TRIM_MAX_RPM")
    turns = max(num("TURRET", "FAST_RPM"), num("TURRET", "SEARCH_RPM")) / 60
    assert turns < num("TURRET", "STEPGEN_MAXVEL") and turns * num("TURRET", "MOTOR_STEPS") < 1e9 / (2 * num("TURRET", "PULSE_NS"))


def test_bus_reads_what_the_drives_manual_lists():
    # Reference: A6-RS manual, chapter 9: address = group << 8 | offset; U40.18 absolute position in encoder units, I32, low word
    # first with C0A.06 = 0; U40.01 speed, U40.03 torque, both I16; 115200 baud as delivered
    assert [drive_bus.DEVICES[a][1:] for a in "xz"] == [(0x40 << 8 | 0x18, "<i")] * 2 and drive_bus.DEVICES["spindle"][1:] == (0x4001, "<hhh")
    # Reference: Modbus application protocol V1.1b3, 6.3: 03, byte count, high byte first; appendix B of the serial line guide for the CRC
    body = b"\x01\x03\x04" + struct.pack(">HH", -2 & 0xFFFF, 0xFFFF)
    good = body + a6.crc16(body)
    assert drive_bus.values(good, 1, "<i") == (-2,)
    assert drive_bus.values(good, 2, "<i") is None and drive_bus.values(good[:-1] + b"\0", 1, "<i") is None
    assert drive_bus.request(1, 0x4018, 2)[:6] == bytes.fromhex("010340180002")


def test_pins_are_wired_as_the_manual_numbers_them():
    # Reference: manual of the 7C81, tables of P1, P2 and P7: DB25 pin and I/O number, read 2026-12-26
    for name, io in {"P1-1": 0, "P1-14": 1, "P1-2": 2, "P1-16": 5, "P1-17": 7, "P1-9": 12, "P1-13": 16, "P2-1": 19, "P2-14": 20, "P2-16": 24, "P2-10": 32,
                     "P2-13": 35, "P2-2": 21, "P2-3": 23, "P2-4": 25, "P2-5": 27, "P2-6": 28, "P2-7": 29,
                     "P7-1": 38, "P7-14": 39, "P7-15": 41, "P7-16": 43, "P7-13": 54}.items():
        assert mesa.gpio(name) == io, name
    with open(os.path.join(REPO, "hal", "intui_7c81.hal"), encoding="utf-8") as fh:
        text = fh.read()
    # Reference: none, bookkeeping: every input of the stand-in is read inverted, every output is inverted, and no pin is used twice
    read = [int(n) for n in re.findall(r"gpio\.(\d+)\.in_not", text)]
    assert sorted(read) == sorted(mesa.INPUTS.values())
    out = {int(n) for n in re.findall(r"gpio\.(\d+)\.is_output true", text)}
    assert out == {mesa.SPINDLE_ON, mesa.AXES_ON, mesa.BACKWARDS, mesa.COOLANT, mesa.LATCH, mesa.CONTACTORS} and not out & set(read)
    assert {int(n) for n in re.findall(r"gpio\.(\d+)\.invert_output true", text)} == out | {mesa.PWM}


# ---- the stand-in itself
def test_crc_and_answers():
    # Reference: Modbus over serial line V1.02, appendix B: the CRC of 02 07 is 1241 hex, low byte first on the line
    assert a6.crc16(b"\x02\x07") == b"\x41\x12"
    # Reference: Modbus application protocol V1.1b3, 6.3: 03, byte count, registers with the high byte first
    d = a6.AxisDrive(1, 10000, -2.5)
    d.step(a6.BOOT_S, True, True, 0.0)
    ask = struct.pack(">BBHH", 1, 3, 0x4018, 2)
    got = d.answer(ask + a6.crc16(ask))
    low, high = struct.unpack(">HH", got[3:7])
    assert got[:3] == b"\x01\x03\x04" and struct.unpack("<i", struct.pack("<HH", low, high))[0] == -2.5 * 2**17
    assert d.answer(ask + b"\0\0") is None  # wrong CRC: no answer (2.5.1.2)
    d.step(0.1, False, False, 0.0)
    assert d.answer(ask + a6.crc16(ask)) is None  # no power


def test_spi_frames_and_pulses():
    b = mesa.Board()
    b.run(1.0, 0, 0)
    # Reference: manual of the 7C81, SPI: bits 31 to 16 address, 15 to 12 command (A read, B write), 11 step to the next register,
    # 10 to 4 number of words; the answer comes one word after the header. Register map: 0x100 holds 55AACAFE and "HOSTMOT2"
    got = b.message(struct.pack(">IIII", 0x0100A830, 0, 0, 0))
    assert struct.unpack(">4I", got)[1] == 0x55AACAFE and struct.pack("<2I", *struct.unpack(">4I", got)[2:]) == b"HOSTMOT2"
    # Reference: register map: pulses per second = rate / 2^32 x 100 MHz; 85899 is 2000 Hz; the counter has 16 bits of fraction
    b.message(struct.pack(">III", 0x2000B820, 0x100000000 - 85899, 85899))
    b.run(1.5, 0, 0)
    assert b.steps[1] == pytest.approx(1000, rel=1e-4) and b.steps[0] == pytest.approx(-1000, rel=1e-4)
    assert b.read(0x2104) >> 16 in (999, 1000)


def test_everything_is_off_without_linuxcnc():
    # Reference: manual of the 7C81: the pins are pulled up until the board is configured. Register map: 0x1100 makes a pin an output,
    # 0x1000 is its level; the watchdog bites after (timer + 1) / 100 MHz without 5A in the top byte of 0E00
    b = mesa.Board()
    b.run(1.0, 0, 0)
    assert not b.low(mesa.CONTACTORS) and b.analog == 0.0 and b.read(0x1004) == 2**19 - 1
    b.write(0x0C00, 499_999)  # 5 ms
    b.write(0x1104, 1 << 5), b.write(0x1004, 0), b.write(0x2000, 85899)  # P2-16 is the sixth pin of the second port
    b.write(0x0E00, 0x5A000000)
    b.run(1.004, 0, 0)
    assert b.low(mesa.CONTACTORS) and not b.bitten
    b.run(1.0051, 0, 0)
    pulses = b.steps[0]
    b.run(2.0, 0, 0)
    assert b.bitten and not b.low(mesa.CONTACTORS) and b.steps[0] == pulses


# ---- mains of the drives, logic alone
class Lathe:
    """DrivePower with its stop circuit and two drives, without LinuxCNC."""

    def __init__(self, x=20.0, **circuit):
        self.cfg = dp.PowerConfig.from_ini(lambda s, k: REAL.get((s, k)))
        self.p, self.c, self.now = dp.DrivePower(self.cfg), a6.StopCircuit(), 50.0
        self.latch = self.magnet = True
        self.stop = False
        self.at = {"x": x, "z": 90.0}
        self.s = SimpleNamespace(ask=False, wanted=True, no_alarm=True, steps={"x": 0.0, "z": 0.0}, still=True, spindle_still=True,
                                 encoder_rpm=0.0, drive_rpm=0.0, answers={"x": False, "z": False})
        vars(self.c).update(circuit)
        self.power_s, self.said = 0.0, []

    def go(self, seconds: float) -> None:
        for _ in range(round(seconds / 0.01)):
            self.now += 0.01
            self.c.step(self.latch, self.magnet, self.stop, self.p.close)
            self.power_s = self.power_s + 0.01 if self.c.mains else 0.0
            up = self.power_s > a6.BOOT_S
            self.s.answers = {a: up and self.p.talk for a in "xz"}
            self.s.counts = {a: round(v / self.cfg.lead * dp.ENCODER) if up else 0 for a, v in self.at.items()}
            self.s.safe = self.latch and self.magnet and not self.stop
            self.s.cut = not (self.latch and self.magnet) or self.stop
            self.s.released = self.c.released
            self.p.step(self.now, self.s)
            self.said += [t for _, t in self.p.messages]
            self.p.messages.clear()

    def ask(self, wait: float = 8.0) -> bool:
        self.s.ask = True
        self.go(0.05)
        self.s.ask = False
        self.go(wait)
        return self.p.ok


def test_nothing_closes_by_itself():
    # Reference: ISO 14118 / EN 1037, no unexpected start: the return of energy or the shutting of a guard starts nothing
    # (clause from memory, unverified)
    m = Lathe()
    m.go(5.0)
    assert not m.c.k1 and not m.c.k2
    assert m.ask() and m.p.valid
    m.latch = m.magnet = False
    m.go(1.0)
    assert not m.c.mains and not m.p.ok and m.p.state == dp.OFF
    m.s.ask = True  # asked while the lid is open, and still held when it shuts
    m.go(0.5)
    m.latch = m.magnet = True
    m.go(5.0)
    assert not m.c.mains and not m.p.close
    m.s.ask = False
    m.go(0.1)
    assert m.ask()


@pytest.mark.parametrize("fault", ["weld1", "weld2", "stop2_stuck"])
def test_one_fault_never_keeps_the_drives_on_and_is_found(fault):
    # Reference: ISO 13849-1, category 3: a single fault does not lose the function and is found at or before the next demand
    # (from memory, unverified)
    m = Lathe()
    assert m.ask()
    setattr(m.c, fault, True)
    m.stop = True
    m.go(1.0)
    assert not m.c.mains and m.p.state == dp.FAULT and "contactors" in m.said[-1]
    m.stop = False
    m.go(0.5)
    assert not m.ask() and not m.c.mains


def test_bridged_mirror_contacts_are_found():
    # Reference: as above; the check of the contactors must itself be checked
    m = Lathe(mirror_bridged=True)
    assert not m.ask() and not m.c.mains and m.p.state == dp.FAULT and "own contacts" in m.said[-1]


def test_position_outside_the_travel_locks_homing_only():
    # Reference: [JOINT_0] limits. Setting the zero needs jogging, so the drives stay on
    m = Lathe(x=num("JOINT_0", "MAX_LIMIT") + 1.5)
    assert m.ask() and not m.p.valid and "outside the travel" in m.said[-1]


def test_dead_encoder_stops_the_lathe():
    # No outside reference: our own rule, regression
    m = Lathe()
    assert m.ask()
    vars(m.s).update(drive_rpm=1500.0, encoder_rpm=0.0, spindle_still=False)
    m.go(1.0)
    assert not m.p.ok and "encoder" in m.said[-1]


def test_a_late_answer_is_one_miss_not_many():
    # Reference: Modbus over serial line V1.02, 2.4.1, state diagram of the master: an answer from an unexpected station is not
    # the answer, the waiting goes on (from memory, unverified). Here X answers after the timeout, while Z is being asked.
    near, far = pty.openpty()
    tty.setraw(far)
    bus = drive_bus.Bus(os.ttyname(far), timeout=0.2)
    x, z = a6.AxisDrive(1, 10000, 2.0), a6.AxisDrive(2, 10000, 3.0)
    for s in (x, z):
        s.step(10.0, True, True, 0.0)  # mains on, started
    late = x.answer(drive_bus.request(1, 0x4018, 2))
    try:
        for name, drive in (("z", z), ("x", x), ("z", z)):
            def line(drive=drive):
                frame = os.read(near, 64)
                os.write(near, late if drive is z else z.answer(drive_bus.request(2, 0x4018, 2)))
                time.sleep(0.02)
                os.write(near, drive.answer(frame))

            t = threading.Thread(target=line)
            t.start()
            got = bus.ask(name)
            t.join()
            assert got is not None and got[0] == struct.unpack("<i", struct.pack("<2H", *(drive.registers()[0x4018 + k] for k in (0, 1))))[0]
            assert bus.misses[name] == 0
    finally:
        bus.close(), os.close(near), os.close(far)


def test_the_lathes_time_stands_still_with_the_computer():
    # Reference: closed form: cycles x period; the real clock only while LinuxCNC is not there
    t = mesa.Time(0.001, 0.25, 100.0)
    assert t.look(100.1, 0) == 0.0 and t.look(100.3, 0) == pytest.approx(0.2)  # before LinuxCNC starts
    start = t.now
    for k in range(1, 11):
        t.look(100.3 + k / 1000, k)
    assert t.now - start == pytest.approx(0.010)
    assert t.look(100.4, 10) == 0.0  # the computer does something else for 90 ms
    assert t.look(100.4001, 100) == pytest.approx(0.090)  # LinuxCNC makes up for its cycles at once
    t.look(100.64, 100)
    assert t.now - start == pytest.approx(0.100)
    t.look(100.66, 100), t.look(101.66, 100)  # LinuxCNC is dead
    assert t.now - start == pytest.approx(0.100 + 1.02)


# ---- live, LinuxCNC with its own board driver
def test_a_slow_start_is_no_welded_contactor(lcnc):
    # Reference: LinuxCNC's start script `linuxcnc`: the task runs before the HAL files are loaded, `halcmd start` comes after the
    # last of them. Until then no input is read. Here the last file takes a second, longer than [DRIVES]CONTACTOR_S.
    r = run(lcnc, "switched_on", halfile="loadusr -w sleep 1\n")
    assert r["on"] and r["state"] == dp.READY and not any("contactor" in t for t in r["log"]), r["log"]


def test_a_busy_computer_is_no_fault_of_the_lathe(lcnc):
    # Reference: closed form: 30 ms at [JOINT_1]MAX_VELOCITY are 5 mm, five times FERROR, if the slide ran on without LinuxCNC; G53 G0
    # ends where it says
    assert 0.03 * num("JOINT_1", "MAX_VELOCITY") > 4 * num("JOINT_1", "FERROR")
    r = run(lcnc, "busy_computer")
    assert r["ready"] and r["on"] and r["opened"], r["log"]
    for arrived, want, at in r["at"]:
        assert arrived and at == pytest.approx(want, abs=2e-3), r["log"]


@pytest.fixture(scope="module")
def day(lcnc):
    return run(lcnc, "day")


def test_positions_come_from_the_drives(day):
    # Reference: closed form: the slides stand at [BENCH]X_START 31.0 and Z_START 84.5 before LinuxCNC knows it. One count of the
    # encoder is 5 mm / 131072 = 0.04 um
    assert day["mains_before"] == 0 and day["on"] and day["at_on"][:2] == pytest.approx([31.0, 84.5], abs=2e-4)
    # Reference: manual, 5 s until the encoder answers
    assert 5.0 < day["took"] < 9.0
    # Reference: ini-homing, HOME_ABSOLUTE_ENCODER = 2: no move
    assert day["homed"] and day["at_homed"] == pytest.approx([31.0, 84.5] * 2, abs=5e-4)
    # Reference: G53 G0 X55 Z100. 0.5 um per pulse
    assert day["arrived"] and day["at_end"] == pytest.approx([55, 100] * 2, abs=2e-3)


def test_spindle_and_turret(day):
    # Reference: the commanded speed; volts = rpm x 1.5 / 12000 x 10. Encoder and drive agree within one count per millisecond
    for word, (rpm, volts, seen) in day["rpm"].items():
        want = float(word.split("S")[1]) * (-1 if word.startswith("M4") else 1)
        assert rpm == pytest.approx(want, abs=2) and seen == pytest.approx(want, abs=25)
        assert volts == pytest.approx(abs(want) * 1.5 / 1200, rel=0.01)
    # Reference: tool.tbl, T1 sits in pocket 3
    assert day["turret_ready"] and day["changed"]


def test_position_after_the_lid_was_open(day):
    # Reference: IntuiLATHE docs/safety.md: open lid, no mains, no start; closed form: pushed by 3.2 and -1.5 mm meanwhile
    assert day["opened"] and abs(day["rpm_open"]) < 7 and day["mains_open"] == 0
    assert not day["on_with_lid_open"] and day["mains_after_shutting"] == 0
    assert day["on_again"] and day["still_homed"] and day["at_again"] == pytest.approx([58.2, 98.5] * 2, abs=2e-3)
    assert day["arrived_again"] and day["at_last"] == pytest.approx([40, 90] * 2, abs=2e-3)
    # Reference: hostmot2(9), io_error
    assert day["io_error"] == 0


def test_threads_keep_their_pitch_and_start(lcnc):
    # Reference: LinuxCNC G33: K = way per turn, 1.5 mm, and every pass starts at the same angle, from the encoder's index
    r = run(lcnc, "thread")
    phase = []
    for p in r["passes"]:
        q = [(a, b) for a, b in p if 75 < b < 95]
        n = len(q)
        assert n > 50
        ma, mb = sum(a for a, _ in q) / n, sum(b for _, b in q) / n
        k = sum((a - ma) * (b - mb) for a, b in q) / sum((a - ma) ** 2 for a, _ in q)
        assert k == pytest.approx(-1.5, rel=2e-3)
        phase.append((ma + (85 - mb) / k) % 1.0)
    assert abs((phase[1] - phase[0] + 0.5) % 1.0 - 0.5) < 0.01


@pytest.mark.parametrize("scenario,front", [("pulled_too_hard", -51.0), ("posted_bar_stop", 1.0)])
def test_bar_stop_goes_on_after_the_lid_and_refuses_a_pushed_slide(lcnc, scenario, front):
    # Reference: the programs (nc_files/intui_lathe/bar_stop_demo.ngc; nc_files/intuicam/SOURCE.md, posted by IntuiCAM): where they
    # bring the stop, 0.05 mm allowed (our choice); the pushes are given by hand. LinuxCNC docs, O codes, #5400, #5420 and
    # (abort,...). An open lid ends every program here.
    r = run(lcnc, scenario)
    assert r["ready"] and r["asks_first"] and r["first_run_ended"]
    hard, good = r["tries"]
    for q in (hard, good):
        assert q["opened"] and not q["on_open"] and q["on_again"] and q["tool"] == 9 and not q["asks_again"] and q["ended"]
    assert hard["stands_shut"][1] == pytest.approx(front + 0.5, abs=2e-3)
    assert not hard["goes_on"] and any("pushed 0.5" in m.lower() for m in hard["messages"]), hard["messages"]
    assert good["stands_shut"][1] == pytest.approx(front + 0.02, abs=2e-3)
    assert good["goes_on"] and good["faced"] and not any("pushed" in m.lower() for m in good["messages"]), good


def test_stop_button(lcnc):
    # Reference: IEC 60204-1 9.2.2, stop category 0: the power goes at once and stays off (from memory, unverified). A contactor's
    # own time is not in the model.
    r = run(lcnc, "stop_button")
    assert r["ready"] and r["mains_off_after"] < 0.1 and r["off"] and r["mains_after_release"] == 0 and r["on_again"]
    assert r["state_stuck"] == dp.FAULT and not r["on_stuck"] and r["mains_stuck"] == 0


def test_welded_contactor(lcnc):
    r = run(lcnc, "welded")
    # Reference: as test_one_fault_never_keeps_the_drives_on_and_is_found
    assert r["ready"] and r["off"] and r["mains"] == 0 and r["state"] == dp.FAULT and not r["on"]


def test_stop_on_the_screen_brakes_first(lcnc):
    # Reference: IEC 60204-1 9.2.2, stop category 1: the drive brakes, then the power goes (from memory, unverified); 3000 rpm at
    # [SPINDLE_DRIVE]RAMP_RPM_PER_S 2000 take 1.5 s
    r = run(lcnc, "own_stop")
    assert r["ready"] and abs(r["rpm_when_cut"]) < 7 and r["after"] == pytest.approx(1.5, abs=0.25)


def test_lost_steps_dead_drive_and_empty_battery(lcnc):
    r = run(lcnc, "crash")
    # Reference: closed form, the slide stood at 31.0 and was pushed by 0.5
    assert r["ready"] and r["off_after_push"] and r["on_again"] and r["at"] == pytest.approx([31.5, 84.5] * 2, abs=2e-3)
    assert any("X stands 0.50 mm away" in t for t in r["log"])
    assert r["off_when_silent"] and not r["on_while_silent"]
    # Reference: A6-RS manual, Er20.9 after the battery was empty: an alarm until somebody resets the encoder
    assert not r["on_without_battery"]


def test_hand_wheel(lcnc):
    # Reference: motion(9), axis.L.wheel jogging; way = clicks x step (X: of the diameter); the switch picks the axis
    r = run(lcnc, "wheel")
    x, z = 31.0 + 50 * 0.1 / 2.0, 84.5 - 30 * 0.1
    assert num("WHEEL", "COUNTS_PER_CLICK") == 4  # edges per click of a two channel wheel
    for got, want in zip(r["at"], ([31.0, 84.5], [31.0, 84.5], [x, 84.5], [x, z], [x, z])):
        assert got == pytest.approx(want, abs=1e-3)
