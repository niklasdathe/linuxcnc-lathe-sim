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
# the turret HAL only closes the handshake and passes the station number on: any station count
HALFILE = ../../hal/turret_6station.hal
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

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Ramp: assumed 2500 rpm/s. The motor's continuous 6.81 Nm at the spindle would turn 0.0068 kg m2
# (chuck, shaft, pulley, rotor) plus a D100 x 100 steel bar (0.0077 kg m2) up at about 4500 rpm/s
# (calculated); the rest is reserve for friction and the drive's braking resistor.
[SPINDLE_SIM]
RAMP_RPM_PER_S = 2500.0
FILTER_GAIN = 0.15
