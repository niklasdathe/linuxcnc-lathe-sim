# Machine limits & HAL bindings for the Intui lathe (niklasdathe/IntuiLATHE), 8-station turret.
# Values equal the IntuiCAM MachineProfile "intui-lathe". Machine zero = tool tip on the spindle
# axis 100 mm in front of the jaw face (front of the longest part held in the chuck alone, D100 x 100).
# The jaw face, 74.5 mm from the spindle nose (chuck Paulimot 4031: body 55, jaws 19.5), is at Z -100.
# Travel, rapids, accelerations and spindle ramp: IntuiLATHE mechanics/design/motion.json, calculated there against the
# chosen motors and screws, nothing is measured. X tip -35 .. 65 (drills in the axial bores stand on the spindle axis at X -32),
# tool plane 77 .. 335 from the nose. Rapid 10 m/min, 2 m/s^2.
# Spindle: StepperOnline A6 1.5 kW servo, belt 1.5:1; 3500 rpm is the chuck's limit (seller's figure).
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = Intui lathe (1.5 kW servo spindle)

[HAL]
HALUI = halui
HALFILE = ../../hal/core_xz_lathe.hal
HALFILE = ../../hal/sim_spindle_encoder.hal
HALFILE = ../../hal/intui_turret.hal
HALFILE = ../../hal/spindle_load.hal
HALFILE = ../../hal/tailstock.hal
HALFILE = ../../hal/lid_lock.hal
HALFILE = ../../hal/hand_wheel.hal
HALFILE = ../../hal/probe_sim.hal

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 50.000000
MAX_LINEAR_VELOCITY = 166.666667
DEFAULT_LINEAR_ACCELERATION = 2000.000
MAX_LINEAR_ACCELERATION = 2000.000

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 3500.000

[AXIS_X]
MIN_LIMIT = -35.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -35.000000
MAX_LIMIT = 65.000000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -97.500000
MAX_LIMIT = 160.500000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -97.500000
MAX_LIMIT = 160.500000
MAX_VELOCITY = 166.666667
MAX_ACCELERATION = 2000.000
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

# Turret sequence (hal/intui_turret.py). Values from IntuiLATHE mechanics/params/turret.yaml 0.2.0,
# calculated or read there, nothing is measured. Lengths in mm.
[TURRET]
STATIONS = 8
LIFT = 2.8
# the disc spring (DIN 2093, 63 x 31 x 3.5) at the 8000 N clamp force: mechanics/turret/calc.py spring_travel()
SPRING_TRAVEL = 0.530
SCREW_LEAD = 5.0
# timing belt 48:15, worm 40:1
MOTOR_RATIO = 128.0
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

# Tailstock (hal/tailstock.py): slid by hand, no sensor. Readings count from the spindle nose to the front of
# its head. IntuiLATHE mechanics/params/tailstock.yaml 0.2.0 and components.yaml; a design, nothing is measured.
[TAILSTOCK]
JAW_FACE = 74.5
JAW_Z = -100.0
NEAR = 190.0
PARKED = 440.0
QUILL_BACK = 4.0
QUILL_WORK = 23.0
QUILL_D = 35.0
HEAD_D = 68.0
REAR_D = 78.0
REAR_FROM = 60.0
HEAD_L = 70.0
COLUMN = 36.0
# what rides on the X slide, from the tool plane (vismach/models/intui_lathe: turret_disc, x_lip)
INDEX_X = 90.0
DISC_D = 146.0
DISC_FRONT = 8.0
DISC_BACK = 38.0
# lugs behind the outside tools, flat towards the spindle axis (IntuiLATHE turret.yaml slot.lug_r, lug_z)
LUG_REACH = 80.0
# and hollowed for the quill: 92.5 - 37 / 2 in front of it (slot.quill_at, quill_d)
LUG_HOLLOW = 74.0
LUG_BACK = 32.0
SLIDE_FRONT = 40.0
SLIDE_BACK = 160.0
SLIDE_REACH = 65.0

# Manual machining with the hand wheel (hal/hand_wheel.py). Every value is chosen or, where it says so, assumed; none was tried on metal.
[WHEEL]
# 100 clicks per turn; the simulated wheel counts clicks
COUNTS_PER_CLICK = 1
# mm/s in the air
FAST = 40.0
# chuck Paulimot 4031; its inner jaws stand out 27.5 over the bar (IntuiLATHE design/spindle.py, jaw), inner and outer ones reach 62 at
# most (turret/reach.py). Both assumed until the chuck is measured (IntuiLATHE issue 215); the larger is taken for every bar
CHUCK_D = 100.0
JAW_STEP = 27.5
JAW_REACH = 62.0
LARGEST = 100.0
LONGEST = 200.0
CLEAR_Z = 1.0
CLEAR_X = 0.5
# circle of the turret's bores (IntuiLATHE turret.yaml, disc.bore_r)
BORE_R = 58.0
# mm that a tool's offset may differ from where its shape puts the tip. 0: not checked, the simulator's tools have no offsets
OFFSET_NEAR = 0
# live centre in front of the quill (IntuiLATHE tailstock.yaml, centre)
CENTRE_OUT = 20.0
CENTRE_D = 18.0
CENTRE_TIP = 4.0
# depth of a cut, mm: with the usual direction, away from the chuck, inside a bore
DEPTH = 1.0
DEPTH_BACK = 0.3
DEPTH_BORE = 0.4
# feed, mm per turn: turning, parting, drills per mm of their diameter; below the least a chip only rubs
FEED = 0.15
FEED_PART = 0.05
FEED_DRILL = 0.012
FEED_LEAST = 0.01
# what the spindle motor holds for ever, as in [SPINDLE_LOAD] of the simulator, and the share a cut by hand may take
RATED_NM = 6.13
BASE_RPM = 2000
TORQUE_SHARE = 0.7
# the bar: share of its yield strength, bend in mm, length over diameter without a centre (8: IntuiCAM, slender.rs)
STRESS_SHARE = 0.5
BEND = 0.1
SLENDER = 8.0
# measured load in percent that ends the cut after this long
LOAD_LIMIT = 110.0
LOAD_S = 0.2

# Lid with its latch and two sensors (hal/lid_lock.py), IntuiLATHE mechanics/docs/safety.md. All values chosen; the coil of
# the latch bears current for less than 5 s (maker).
[LID]
STILL_RPM = 3.0
STILL_S = 0.3
WAIT_S = 30.0
PULSE_S = 0.5
DROP_S = 1.0
# 1: after switching on, the lid must be unlocked and shut once before anything starts, which tries both sensors. The
# real lathe must have 1; the simulator starts without it, so that programs run unattended.
TEST_AT_START = 0

# How the simulated turret (hal/intui_turret_sim.py) is found at power-up. START_LIFTED = 1 is a power
# loss during a change; START_DEGREES turns the lifted disc past START_STATION.
[TURRET_SIM]
START_STATION = 1
START_LIFTED = 0
START_DEGREES = 0
# mm of the disc spring (SPRING_TRAVEL) that are relaxed: a power loss while the disc was being clamped
START_RELAXED = 0

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Ramp: IntuiLATHE mechanics/design/motion.json. The motor keeps it all day at every speed up to 3500 rpm with
# a D100 x 100 steel bar (0.0077 kg m2) and 15 % friction (assumed).
[SPINDLE_SIM]
RAMP_RPM_PER_S = 2000.0
FILTER_GAIN = 0.15

# Spindle motor and drive for the load estimate (hal/spindle_load.py), at the spindle.
[SPINDLE_LOAD]
# IntuiCAM MachineProfile::intui_lathe: 4.78 Nm less 10 % for the oil seal, belt 1.5:1, 5 % belt loss (assumed)
RATED_NM = 6.13
BASE_RPM = 2000
# maker's datasheet: 14.34 Nm peak against 4.78 Nm rated
PEAK_RATIO = 3.0
# assumed: seconds at peak torque until the drive trips. The drive's manual (10.5.2) allows peak torque
# for seconds only; its curve for this motor is not read here.
OVERLOAD_S = 2.0
# kg m2, chuck, shaft and rotor: calculated in IntuiLATHE (design/spindle_drive.json)
INERTIA = 0.0063
# assumed: longest edge of an insert in the cut
EDGE_MM = 6.0
# C45: group 2 of VDI 3323, as in IntuiCAM (ISCAR catalogue, page 1112). Other bars: run_sim.py --stock-kc11, --stock-mc
KC11 = 1500
MC = 0.22
# blades of tool.tbl: tool number:width in mm. Another tool table: run_sim.py --blades
GROOVE_TOOLS = 3:2.0

# Bar in the chuck, in program coordinates (Z 0 = finished face). DIAMETER = 0: no stock, no load.
[STOCK]
DIAMETER = 0
LENGTH = 100
FRONT = 0
