# Machine limits & HAL bindings for ModuLathe v2 (open-hardware bench CNC lathe).
# ModuLathe v2 envelope parameters follow Maxim Kachurovskiy's MIT-licensed spec.
# Original LinuxCNC config assembly (MIT OR Apache-2.0).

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

[AXIS_X]
MIN_LIMIT = -5.000000
MAX_LIMIT = 131.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000

[JOINT_0]
TYPE = LINEAR
MIN_LIMIT = -5.000000
MAX_LIMIT = 131.000000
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
MIN_LIMIT = -385.000000
MAX_LIMIT = 15.000000
MAX_VELOCITY = 50.000000
MAX_ACCELERATION = 500.000

[JOINT_1]
TYPE = LINEAR
MIN_LIMIT = -385.000000
MAX_LIMIT = 15.000000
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
