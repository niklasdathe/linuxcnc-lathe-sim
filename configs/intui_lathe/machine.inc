# Machine limits & HAL bindings for the Intui lathe (niklasdathe/IntuiLATHE), 8-station turret.
# Values equal the IntuiCAM MachineProfile "intui-lathe". Machine zero = tool tip on the spindle
# axis 100 mm in front of the jaw face (front of the longest part held in the chuck alone, D100 x 100).
# The jaw face, 84 mm from the spindle nose, is at Z -100.
# Travel: IntuiLATHE layout of 2026-12-22 (X tip -27 .. 65, tool plane 82 .. 352 from the nose = Z -102 .. 168),
# provisional. Rapid 6 m/min and 500 mm/s^2: assumed, the axis motors are not sized yet.
# Spindle: StepperOnline A6 1.5 kW servo, belt 1.5:1; 3500 rpm is the chuck's limit (seller's figure).
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = Intui lathe (1.5 kW servo spindle)

[HAL]
HALUI = halui
HALFILE = ../../hal/core_xz_lathe.hal
HALFILE = ../../hal/sim_spindle_encoder.hal
HALFILE = ../../hal/intui_turret.hal
HALFILE = ../../hal/probe_sim.hal

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 50.000000
MAX_LINEAR_VELOCITY = 100.000000
DEFAULT_LINEAR_ACCELERATION = 500.000
MAX_LINEAR_ACCELERATION = 500.000

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 3500.000

[AXIS_X]
MIN_LIMIT = -27.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 100.000000
MAX_ACCELERATION = 500.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -27.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 100.000000
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -102.000000
MAX_LIMIT = 168.000000
MAX_VELOCITY = 100.000000
MAX_ACCELERATION = 500.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -102.000000
MAX_LIMIT = 168.000000
MAX_VELOCITY = 100.000000
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

# HAL components in Python: interpreter and folder, relative to this one. The headless runners put in
# the interpreter LinuxCNC was built against and the full path.
[PYTHON_HAL]
PYTHON = python3
DIR = ../../hal

# Turret sequence (hal/intui_turret.py). Values from IntuiLATHE mechanics/params/turret.yaml at 7d21d03,
# calculated or read there, nothing is measured. Lengths in mm.
[TURRET]
STATIONS = 8
LIFT = 2.8
# the disc spring (DIN 2093, 63 x 31 x 3.5) at the 8000 N clamp force: mechanics/turret/calc.py spring_travel()
SPRING_TRAVEL = 0.530
SCREW_LEAD = 5.0
# timing belt 45:15, worm 40:1
MOTOR_RATIO = 120.0
FAST_RPM = 2000.0
CLAMP_RPM = 300.0
CLAMP_SHARE = 0.6
# assumed: homing speed, and the motor's acceleration in turns/s^2 (2000 rpm in 0.07 s)
SEARCH_RPM = 1000.0
MOTOR_ACCEL = 500.0
# The disc turns only from this machine X (radius) outwards: the largest part's radius of 50 (requirement
# R10), 0.5 for T1's corner, which turns at 90.5 instead of 90, and 1.5 of clearance (chosen). Jaws that
# hold D100 from outside reach to 62 (assumed there); they are not covered.
SAFE_X = 52.0

# How the simulated turret (hal/intui_turret_sim.py) is found at power-up. START_LIFTED = 1 is a power
# loss during a change; START_DEGREES turns the lifted disc past START_STATION.
[TURRET_SIM]
START_STATION = 1
START_LIFTED = 0
START_DEGREES = 0

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Ramp: assumed 2500 rpm/s. The motor's continuous 6.13 Nm at the spindle would turn 0.0068 kg m2
# (chuck, shaft, pulley, rotor) plus a D100 x 100 steel bar (0.0077 kg m2) up at about 4000 rpm/s
# (calculated); the rest is reserve for friction and the drive's braking resistor.
[SPINDLE_SIM]
RAMP_RPM_PER_S = 2500.0
FILTER_GAIN = 0.15
