# The bench: LinuxCNC's own board driver talks to a program instead of the 7C81 (hal/mesa_7c81_sim.py).
# Before machine.inc, so that these values win. Original configuration (proprietary, see LICENSE).
[HAL]
HALFILE = ../../hal/bench_7c81.hal

[BOARD]
WATCHDOG_NS = 200000000

[BUS]
PORT = /tmp/intui-bench-rs485

[LID]
TEST_AT_START = 0

[BENCH]
# where the slides stand when the lathe is switched on, mm
X_START = 31.0
Z_START = 84.5
SPINDLE_RAMP = 9000

# How the simulated turret (hal/intui_turret_sim.py) is found at power-up. START_LIFTED = 1 is a power
# loss during a change; START_DEGREES turns the lifted disc past START_STATION.
[TURRET_SIM]
START_STATION = 1
START_LIFTED = 0
START_DEGREES = 0
# mm of the disc spring (SPRING_TRAVEL) that are relaxed: a power loss while the disc was being clamped
START_RELAXED = 0

