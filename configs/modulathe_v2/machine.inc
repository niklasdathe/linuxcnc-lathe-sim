# Machine limits & HAL bindings for ModuLathe v2 (open-hardware bench CNC lathe).
# ModuLathe v2 envelope parameters follow Maxim Kachurovskiy's MIT-licensed spec.
# Original LinuxCNC config assembly (proprietary, see LICENSE).

[EMC]
MACHINE = ModuLathe v2

[HAL]
HALUI = halui
HALFILE = ../../hal/core_xz_lathe.hal
HALFILE = ../../hal/sim_spindle_encoder.hal
HALFILE = ../../hal/manual_toolchange.hal
HALFILE = ../../hal/probe_sim.hal

[TRAJ]
DEFAULT_LINEAR_VELOCITY = 25.000000
MAX_LINEAR_VELOCITY = 50.000000
DEFAULT_LINEAR_ACCELERATION = 500.000
MAX_LINEAR_ACCELERATION = 500.000

[SPINDLE_0]
MAX_FORWARD_VELOCITY = 2000.000

# Soft limits inside the mechanical travel of the ModuLathe v2 model, measured with
# IntuiCAM's machine twin on vismach/models/modulathe_v2 (issue #11): the X ball nut's
# flange (on the nut mount's +X face, now in the model) reaches the X screw support BF10
# at X +70 (the mount alone at +78); the Z nut reaches its fixed bearing block
# BK12C5 at Z -125 and RearStop at Z +307 (machine zero: tool tip on the axis at the
# stock face, jaw face at Z -40; the tip lies in the toolpost's chuck-side face, issue
# IntuiCAM#234). X -5 .. 67 and Z -120 .. 280 keep a margin.
[AXIS_X]
MIN_LIMIT = -5.000000
MAX_LIMIT = 67.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -5.000000
MAX_LIMIT = 67.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

[AXIS_Z]
MIN_LIMIT = -120.000000
MAX_LIMIT = 280.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -120.000000
MAX_LIMIT = 280.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000
FERROR = 50.0
MIN_FERROR = 10.0
HOME = 0.0
HOME_OFFSET = 0.0
HOME_SEARCH_VEL = 0.0
HOME_LATCH_VEL = 0.0
HOME_SEQUENCE = 0

# Simulated spindle dynamics (read by hal/sim_spindle_encoder.hal).
# Unverified: an assumed inertia ramp of 1500 rpm/s plus a first-order lag, not taken
# from a datasheet; it exists to exercise at-speed waits and G96 lag in the GUI sims.
[SPINDLE_SIM]
RAMP_RPM_PER_S = 1500.0
FILTER_GAIN = 0.15
