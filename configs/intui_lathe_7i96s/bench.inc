# The bench: LinuxCNC's own board driver talks to a program instead of the 7I96S (hal/mesa_7i96s_sim.py).
# Before machine.inc, so that these values win. Original configuration (proprietary, see LICENSE).
[HAL]
HALFILE = ../../hal/bench_7i96s.hal

[BOARD]
ADDRESS = 127.0.0.1
FIREWALL = none
WATCHDOG_NS = 200000000

[LID]
TEST_AT_START = 0

[BENCH]
# where the slides stand when the lathe is switched on, mm
X_START = 31.0
Z_START = 84.5
SPINDLE_RAMP = 9000
READ_TIMEOUT_NS = 20000000

# How the simulated turret (hal/intui_turret_sim.py) is found at power-up. START_LIFTED = 1 is a power
# loss during a change; START_DEGREES turns the lifted disc past START_STATION.
[TURRET_SIM]
START_STATION = 1
START_LIFTED = 0
START_DEGREES = 0
# mm of the disc spring (SPRING_TRAVEL) that are relaxed: a power loss while the disc was being clamped
START_RELAXED = 0

